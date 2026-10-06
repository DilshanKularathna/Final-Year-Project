# """
# vslam_landmark_test.py
# =======================
# Standalone ESP32-CAM visual-SLAM landmark mapping test (no Smorphi robot
# control -- this is a handheld-camera bring-up test).

# Pipeline:
#     - UDP ingestion thread: reassembles JPEG frames sent by the ESP32-CAM
#       as START / <chunks> / END packets on 0.0.0.0:50005.
#     - Main thread: ORB feature extraction + frame-to-frame brute-force
#       matching, used for BOTH:
#         (a) Localization  -> average matched-feature displacement updates
#             a running (X, Y) camera position, plotted as a RED trail.
#         (b) Landmark mapping -> each matched feature's offset from the
#             image's optical center is projected into map-space relative
#             to the CURRENT camera position and plotted as a permanent
#             BLUE/CYAN point. Real-world structure (walls, furniture edges)
#             emerges as clusters of these points as the camera sweeps
#             past them from multiple angles.

# Classical CV only: ORB + BFMatcher. No deep learning, no ROS, no
# time-decay / probabilistic occupancy modelling -- landmark and trail
# canvases are drawn onto once and never faded or cleared.
# """

# import socket
# import threading
# import time

# import cv2
# import numpy as np

# # ----------------------------------------------------------------------
# # CONFIG
# # ----------------------------------------------------------------------
# UDP_IP = "0.0.0.0"
# UDP_PORT = 50005

# FRAME_W, FRAME_H = 640, 480
# OPTICAL_CENTER = np.array([FRAME_W / 2.0, FRAME_H / 2.0])   # (320, 240)

# MAP_SIZE = 700                                              # map canvas: MAP_SIZE x MAP_SIZE px
# MAP_ORIGIN = np.array([MAP_SIZE / 2.0, MAP_SIZE / 2.0])     # camera starts centered on the map

# ORB_FEATURES = 500
# MIN_MATCH_COUNT = 8               # below this, don't trust the frame's motion estimate
# GOOD_MATCH_RATIO = 0.75           # Lowe's-ratio test threshold for "high-confidence" matches
# TOP_N_MATCHES = 60                # cap matches used per frame (keeps math cheap + stable)

# # Calibration scale factors -- the two knobs to tune by eye while
# # watching the map fill in:
# #   ODOMETRY_SCALE : how far the camera's (X,Y) dot moves per pixel of
# #                    average matched-feature displacement.
# #   LANDMARK_SCALE : how far a feature's offset-from-center is projected
# #                    outward onto the map, relative to the camera's
# #                    current position. Bigger = landmarks plotted farther
# #                    from the path trail.
# ODOMETRY_SCALE = 0.05
# LANDMARK_SCALE = 0.15

# # Colors (BGR order, since OpenCV)
# COLOR_TRAIL = (0, 0, 255)          # RED   -- camera path history
# COLOR_LANDMARK = (255, 255, 0)     # CYAN  -- structural / obstacle points
# COLOR_CURRENT_POS = (0, 255, 0)    # GREEN -- current position head
# COLOR_TRACK_ANCHOR = (0, 255, 0)   # GREEN -- live ORB anchors on the video feed

# # --- NEW CONSTANTS ---
# STRICT_HAMMING_THRESHOLD = 32     # hard cutoff -- only matches this tight are trusted at all
# MIN_CONFIDENT_MATCHES = 10        # below this many strict matches, treat the frame as unreliable
#                                    # (fast turn / motion blur / low light) and freeze motion
# HOME_MATCH_THRESHOLD = 28           # strict absolute distance for the home-keyframe check
# HOME_LOOP_CLOSURE_MIN_MATCHES = 22  # matches vs home keyframe needed to trigger a snap

# # ----------------------------------------------------------------------
# # SHARED STATE (hand-off between the network thread and the main thread)
# # ----------------------------------------------------------------------
# class SharedState:
#     def __init__(self):
#         self.frame_lock = threading.Lock()
#         self.latest_frame = None
#         self.new_frame_event = threading.Event()
#         self.running = True


# state = SharedState()


# # ----------------------------------------------------------------------
# # UDP VIDEO INGESTION (background thread)
# # ----------------------------------------------------------------------
# class VideoReceiverThread(threading.Thread):
#     """
#     Reassembles JPEG frames from START / <raw chunks> / END UDP packets.

#     Robustness notes:
#       - UDP gives no delivery or ordering guarantee. If a chunk is lost
#         in transit, the reassembled buffer is missing bytes and
#         cv2.imdecode() returns None (or libjpeg prints a "Corrupt JPEG
#         data" warning to stderr). Either way we treat it as a dropped
#         frame: log a periodic summary rather than one line per bad
#         frame, and move on to the next START. This never crashes the
#         thread or the program.
#       - socket timeout lets the thread periodically check `running` so
#         it can exit cleanly instead of blocking forever on recvfrom().
#     """

#     def __init__(self, shared: SharedState):
#         super().__init__(daemon=True)
#         self.shared = shared
#         self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
#         self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
#         self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
#         self.sock.bind((UDP_IP, UDP_PORT))
#         self.sock.settimeout(1.0)

#         self._buffer = bytearray()
#         self._collecting = False

#         # Corrupt-frame bookkeeping so we print a summary instead of
#         # spamming one line per bad frame.
#         self._corrupt_count = 0
#         self._good_count = 0
#         self._last_report = time.time()

#     def run(self):
#         print(f"[Video] Listening for frames on UDP:{UDP_PORT}")
#         while self.shared.running:
#             try:
#                 data, _addr = self.sock.recvfrom(2048)
#             except socket.timeout:
#                 continue
#             except OSError:
#                 break

#             if data == b"START":
#                 self._buffer = bytearray()
#                 self._collecting = True
#             elif data == b"END":
#                 if self._collecting and len(self._buffer) > 0:
#                     self._decode_frame(bytes(self._buffer))
#                 self._collecting = False
#                 self._buffer = bytearray()
#             elif self._collecting:
#                 self._buffer.extend(data)

#             self._maybe_report()

#         self.sock.close()

#     def _decode_frame(self, jpeg_bytes: bytes):
#         arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
#         frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
#         if frame is None:
#             self._corrupt_count += 1
#             return  # a chunk was lost somewhere -- discard, wait for next START
#         self._good_count += 1
#         with self.shared.frame_lock:
#             self.shared.latest_frame = frame
#         self.shared.new_frame_event.set()

#     def _maybe_report(self):
#         now = time.time()
#         if now - self._last_report >= 2.0:
#             total = self._good_count + self._corrupt_count
#             if total > 0:
#                 loss_pct = 100.0 * self._corrupt_count / total
#                 print(f"[Video] {self._good_count} good / {self._corrupt_count} corrupt "
#                       f"frames in last window ({loss_pct:.0f}% loss)")
#             self._good_count = 0
#             self._corrupt_count = 0
#             self._last_report = now


# # ----------------------------------------------------------------------
# # VISUAL ODOMETRY + STRUCTURAL LANDMARK MAPPING
# # ----------------------------------------------------------------------
# class VSlamMapper:
#     def __init__(self):
#         self.orb = cv2.ORB_create(nfeatures=ORB_FEATURES)
#         self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)                     # frame-to-frame (ratio test)
#         self.home_matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)  # live-vs-home (direct threshold)

#         self.prev_kp = None
#         self.prev_des = None

#         # NEW: most recently processed frame's features, so main() can grab
#         # them the instant ENTER is pressed without recomputing anything.
#         self.last_kp = None
#         self.last_des = None

#         # NEW: home/loop-closure anchor state.
#         self.home_kp = None
#         self.home_des = None
#         self.home_pos = None      # (home_x, home_y) as a 2-element array, map-space
#         self.home_armed = False

#         self.camera_pos = MAP_ORIGIN.copy()   # (robot_x, robot_y) in map-space
#         self.trail_canvas = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)
#         self.landmark_canvas = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)

#     def process_frame(self, frame_bgr: np.ndarray):
#         gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
#         kp, des = self.orb.detectAndCompute(gray, None)

#         # Stash so arm_home_anchor() can use exactly this frame's features
#         # if ENTER gets pressed before the next frame arrives.
#         self.last_kp, self.last_des = kp, des

#         display_frame = frame_bgr.copy()
#         if kp is not None:
#             for k in kp:
#                 x, y = int(k.pt[0]), int(k.pt[1])
#                 cv2.circle(display_frame, (x, y), 3, COLOR_TRACK_ANCHOR, 1)

#         if self.prev_des is not None and des is not None and len(des) > 0 and kp:
#             self._update_localization_and_map(kp, des)

#         # Loop closure runs independently of frame-to-frame tracking health --
#         # it's checking the live frame against the home keyframe, not against
#         # the previous frame, so it should still run even on a frame where
#         # odometry itself was frozen.
#         self._check_loop_closure(kp, des)

#         self.prev_kp, self.prev_des = kp, des

#         composite = cv2.add(self.trail_canvas, self.landmark_canvas)
#         cv2.circle(composite, tuple(self.camera_pos.astype(int)), 8, COLOR_CURRENT_POS, -1)
#         return display_frame, composite

#     def arm_home_anchor(self):
#         """Called from main() when the user presses ENTER."""
#         if self.last_des is None or len(self.last_des) == 0:
#             print("[HOME] Cannot arm home anchor -- no descriptors in the current frame.")
#             return
#         self.home_kp = self.last_kp
#         self.home_des = self.last_des
#         # .copy() matters here: without it, home_pos would reference the
#         # SAME underlying array as camera_pos, so every later odometry
#         # update would silently drag the "fixed" home anchor along with it.
#         self.home_pos = self.camera_pos.copy()
#         self.home_armed = True
#         print(f"[HOME] Anchor armed at map position "
#               f"({self.home_pos[0]:.1f}, {self.home_pos[1]:.1f})")

#     def _update_localization_and_map(self, kp, des):
#         raw_matches = self.matcher.knnMatch(self.prev_des, des, k=2)

#         ratio_ok_matches = []
#         for pair in raw_matches:
#             if len(pair) < 2:
#                 continue
#             m, n = pair
#             if m.distance < GOOD_MATCH_RATIO * n.distance:
#                 ratio_ok_matches.append(m)

#         # Strict absolute-quality gate, updated threshold: 30 -> 32.
#         strict_matches = [m for m in ratio_ok_matches if m.distance < STRICT_HAMMING_THRESHOLD]

#         if len(strict_matches) < MIN_CONFIDENT_MATCHES:
#             # Motion-blur freeze: dx = dy = 0 (camera_pos left untouched),
#             # and landmark plotting skipped too, same as before -- this
#             # avoids re-introducing the low-confidence landmark noise we
#             # fixed previously.
#             return

#         prev_pts = np.array([self.prev_kp[m.queryIdx].pt for m in strict_matches])
#         curr_pts = np.array([kp[m.trainIdx].pt for m in strict_matches])

#         avg_delta = np.mean(curr_pts - prev_pts, axis=0)
#         self.camera_pos = self.camera_pos + (-avg_delta * ODOMETRY_SCALE)
#         self.camera_pos = np.clip(self.camera_pos, 0, MAP_SIZE - 1)

#         cv2.circle(self.trail_canvas, tuple(self.camera_pos.astype(int)), 1, COLOR_TRAIL, -1)

#         offsets = curr_pts - OPTICAL_CENTER
#         landmark_points = self.camera_pos + offsets * LANDMARK_SCALE
#         landmark_points = np.clip(landmark_points, 0, MAP_SIZE - 1).astype(int)

#         for lx, ly in landmark_points:
#             cv2.circle(self.landmark_canvas, (lx, ly), 1, COLOR_LANDMARK, -1)

#     def _check_loop_closure(self, kp, des):
#         if not self.home_armed or self.home_des is None or des is None or len(des) == 0:
#             return

#         # crossCheck=True + direct .match() gives one best mutual pair per
#         # descriptor, which is all a simple "is this the same place" check
#         # needs -- no ratio test required for this comparison.
#         matches = self.home_matcher.match(self.home_des, des)
#         strict_home_matches = [m for m in matches if m.distance < HOME_MATCH_THRESHOLD]

#         if len(strict_home_matches) > HOME_LOOP_CLOSURE_MIN_MATCHES:
#             print(f"[LOOP CLOSURE DETECTED] {len(strict_home_matches)} strong matches "
#                   f"vs home keyframe -- snapping position to erase drift.")
#             # .copy() again, for the same aliasing reason as in arm_home_anchor:
#             # camera_pos must end up as an independent array, not a shared
#             # reference to home_pos, or the next odometry update would move
#             # both points together.
#             self.camera_pos = self.home_pos.copy()
#             cv2.circle(self.trail_canvas, tuple(self.camera_pos.astype(int)), 2, COLOR_TRAIL, -1)

# # ----------------------------------------------------------------------
# # MAIN
# # ----------------------------------------------------------------------
# def main():
#     video_thread = VideoReceiverThread(state)
#     video_thread.start()

#     mapper = VSlamMapper()

#     cv2.namedWindow("ESP32-CAM Feed", cv2.WINDOW_NORMAL)
#     cv2.namedWindow("Landmark Map", cv2.WINDOW_NORMAL)

#     print("Move the camera by hand to build the map. Press ESC to quit.")

#     try:
#         while True:
#             with state.frame_lock:
#                 frame = state.latest_frame.copy() if state.latest_frame is not None else None

#             if frame is not None:
#                 try:
#                     display_frame, map_canvas = mapper.process_frame(frame)
#                     cv2.imshow("ESP32-CAM Feed", display_frame)
#                     cv2.imshow("Landmark Map", map_canvas)
#                 except cv2.error as e:
#                     # Defensive: never let a single malformed frame kill
#                     # the whole session -- skip it and keep going.
#                     print(f"[SLAM] Skipped a bad frame: {e}")

#             key = cv2.waitKey(1) & 0xFF
#             if key == 27:       # ESC
#                 break
#             elif key == 13:     # ENTER -- arm the home anchor
#                 mapper.arm_home_anchor()

#     finally:
#         state.running = False
#         video_thread.join(timeout=2)
#         cv2.destroyAllWindows()
#         print("Shutdown complete.")


# if __name__ == "__main__":
#     main()
    

# """
# vslam_landmark_test.py
# =======================
# Standalone ESP32-CAM visual-SLAM landmark mapping test (no Smorphi robot
# control -- this is a handheld-camera bring-up test).

# Pipeline:
#     - UDP Ingestion Thread: Reassembles JPEG frames sent by the ESP32-CAM.
#     - Main Thread: ORB feature extraction + RANSAC Matrix Decomposition.
#       Separates rotation from translation to eliminate motion scaling errors
#       during single-point camera turns.
# """

# import socket
# import threading
# import time
# import math
# import cv2
# import numpy as np

# # ----------------------------------------------------------------------
# # CONFIG
# # ----------------------------------------------------------------------
# UDP_IP = "0.0.0.0"
# UDP_PORT = 50005

# FRAME_W, FRAME_H = 640, 480
# OPTICAL_CENTER = np.array([FRAME_W / 2.0, FRAME_H / 2.0])   # (320, 240)

# MAP_SIZE = 700                                               # map canvas: MAP_SIZE x MAP_SIZE px
# MAP_ORIGIN = np.array([MAP_SIZE / 2.0, MAP_SIZE / 2.0])     # camera starts centered on the map

# ORB_FEATURES = 500
# MIN_MATCH_COUNT = 8               
# GOOD_MATCH_RATIO = 0.75           
# TOP_N_MATCHES = 60                

# # Calibration scale factors
# ODOMETRY_SCALE = 0.55
# LANDMARK_SCALE = 0.15

# # Colors (BGR order)
# COLOR_TRAIL = (0, 0, 255)          # RED   -- camera path history
# COLOR_LANDMARK = (255, 255, 0)     # CYAN  -- structural / obstacle points
# COLOR_CURRENT_POS = (0, 255, 0)    # GREEN -- current position head
# COLOR_TRACK_ANCHOR = (0, 255, 0)   # GREEN -- live ORB anchors on the video feed

# # --- CONSTANTS ---
# STRICT_HAMMING_THRESHOLD = 32     
# MIN_CONFIDENT_MATCHES = 10        
# HOME_MATCH_THRESHOLD = 28         
# HOME_LOOP_CLOSURE_MIN_MATCHES = 22  

# # ----------------------------------------------------------------------
# # SHARED STATE
# # ----------------------------------------------------------------------
# class SharedState:
#     def __init__(self):
#         self.frame_lock = threading.Lock()
#         self.latest_frame = None
#         self.new_frame_event = threading.Event()
#         self.running = True

# state = SharedState()

# # ----------------------------------------------------------------------
# # UDP VIDEO INGESTION (background thread)
# # ----------------------------------------------------------------------
# class VideoReceiverThread(threading.Thread):
#     def __init__(self, shared: SharedState):
#         super().__init__(daemon=True)
#         self.shared = shared
#         self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
#         self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
#         self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
#         self.sock.bind((UDP_IP, UDP_PORT))
#         self.sock.settimeout(1.0)

#         self._buffer = bytearray()
#         self._collecting = False
#         self._corrupt_count = 0
#         self._good_count = 0
#         self._last_report = time.time()

#     def run(self):
#         print(f"[Video] Listening for frames on UDP:{UDP_PORT}")
#         while self.shared.running:
#             try:
#                 data, _addr = self.sock.recvfrom(2048)
#             except socket.timeout:
#                 continue
#             except OSError:
#                 break

#             if data == b"START":
#                 self._buffer = bytearray()
#                 self._collecting = True
#             elif data == b"END":
#                 if self._collecting and len(self._buffer) > 0:
#                     self._decode_frame(bytes(self._buffer))
#                 self._collecting = False
#                 self._buffer = bytearray()
#             elif self._collecting:
#                 self._buffer.extend(data)

#             self._maybe_report()

#         self.sock.close()

#     def _decode_frame(self, jpeg_bytes: bytes):
#         arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
#         frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
#         if frame is None:
#             self._corrupt_count += 1
#             return  
#         self._good_count += 1
#         with self.shared.frame_lock:
#             self.shared.latest_frame = frame
#         self.shared.new_frame_event.set()

#     def _maybe_report(self):
#         now = time.time()
#         if now - self._last_report >= 2.0:
#             total = self._good_count + self._corrupt_count
#             if total > 0:
#                 loss_pct = 100.0 * self._corrupt_count / total
#                 print(f"[Video] {self._good_count} good / {self._corrupt_count} corrupt "
#                       f"frames in last window ({loss_pct:.0f}% loss)")
#             self._good_count = 0
#             self._corrupt_count = 0
#             self._last_report = now

# # ----------------------------------------------------------------------
# # VISUAL ODOMETRY + STRUCTURAL LANDMARK MAPPING
# # ----------------------------------------------------------------------
# class VSlamMapper:
#     def __init__(self):
#         self.orb = cv2.ORB_create(nfeatures=ORB_FEATURES)
#         self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)                     
#         self.home_matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)  

#         self.prev_kp = None
#         self.prev_des = None
#         self.last_kp = None
#         self.last_des = None

#         self.home_kp = None
#         self.home_des = None
#         self.home_pos = None      
#         self.home_heading = 0.0
#         self.home_armed = False

#         # Independent global pose tracking attributes
#         self.camera_pos = MAP_ORIGIN.copy()   # (robot_x, robot_y)
#         self.heading = 0.0                    # Orientation angle tracker in radians
        
#         self.trail_canvas = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)
#         self.landmark_canvas = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)
        
#         # Keyframe memory for automatic loop closure
#         self.keyframes = []  # List of dicts: [{'kp': kp, 'des': des, 'pos': pos, 'heading': heading}]
#         self.last_keyframe_time = 0.0

#     def process_frame(self, frame_bgr: np.ndarray):
#         gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
#         kp, des = self.orb.detectAndCompute(gray, None)

#         self.last_kp, self.last_des = kp, des

#         display_frame = frame_bgr.copy()
#         if kp is not None:
#             for k in kp:
#                 x, y = int(k.pt[0]), int(k.pt[1])
#                 cv2.circle(display_frame, (x, y), 3, COLOR_TRACK_ANCHOR, 1)

#         if self.prev_des is not None and des is not None and len(des) > 0 and kp:
#             self._update_localization_and_map(kp, des)

#         self._check_loop_closure(kp, des)

#         self.prev_kp, self.prev_des = kp, des

#         composite = cv2.add(self.trail_canvas, self.landmark_canvas)
#         cv2.circle(composite, tuple(self.camera_pos.astype(int)), 8, COLOR_CURRENT_POS, -1)
        
#         # Draw a clear directional pointer line highlighting the heading vector orientation
#         arrow_len = 18
#         arrow_end_x = int(self.camera_pos[0] + arrow_len * math.cos(self.heading))
#         arrow_end_y = int(self.camera_pos[1] - arrow_len * math.sin(self.heading))
#         cv2.line(composite, tuple(self.camera_pos.astype(int)), (arrow_end_x, arrow_end_y), (0, 0, 255), 2)
        
#         return display_frame, composite

#     def arm_home_anchor(self):
#         if self.last_des is None or len(self.last_des) == 0:
#             print("[HOME] Cannot arm home anchor -- no descriptors in the current frame.")
#             return
#         self.home_kp = self.last_kp
#         self.home_des = self.last_des
#         self.home_pos = self.camera_pos.copy()
#         self.home_heading = self.heading
#         self.home_armed = True
#         print(f"[HOME] Anchor armed at map position "
#               f"({self.home_pos[0]:.1f}, {self.home_pos[1]:.1f}) with heading {math.degrees(self.home_heading):.1f}°")

#     def _update_localization_and_map(self, kp, des):
#         # 1. Feature Matching & Strict Filtering
#         raw_matches = self.matcher.knnMatch(self.prev_des, des, k=2)

#         ratio_ok_matches = []
#         for pair in raw_matches:
#             if len(pair) < 2:
#                 continue
#             m, n = pair
#             if m.distance < GOOD_MATCH_RATIO * n.distance:
#                 ratio_ok_matches.append(m)

#         strict_matches = [m for m in ratio_ok_matches if m.distance < STRICT_HAMMING_THRESHOLD]

#         if len(strict_matches) < MIN_CONFIDENT_MATCHES:
#             return  # Freeze motion if feature count is too low

#         # Extract matched feature point coordinates
#         prev_pts = np.float32([self.prev_kp[m.queryIdx].pt for m in strict_matches])
#         curr_pts = np.float32([kp[m.trainIdx].pt for m in strict_matches])

#         # 2. Extract Mean Pixel Displacements
#         diffs = curr_pts - prev_pts
#         avg_dx = float(np.mean(diffs[:, 0]))
#         avg_dy = float(np.mean(diffs[:, 1]))

#         # 3. Always map horizontal optical flow (dx) to YAW ROTATION
#         # Panning left/right updates heading smoothly at any speed
#         rotation_sensitivity = 0.0035
#         self.heading += -avg_dx * rotation_sensitivity

#         # 4. Map vertical optical flow (dy) to FORWARD/BACKWARD TRANSLATION along current heading
#         # Moving camera forward pushes pixels down/outward (dy > 0)
#         forward_scale = 0.25
#         forward_step = -avg_dy * forward_scale

#         # Drive camera forward/backward along orientation vector
#         self.camera_pos[0] += forward_step * math.cos(self.heading)
#         self.camera_pos[1] -= forward_step * math.sin(self.heading)
#         self.camera_pos = np.clip(self.camera_pos, 0, MAP_SIZE - 1)

#         # Plot position trail (RED)
#         cv2.circle(self.trail_canvas, tuple(self.camera_pos.astype(int)), 1, COLOR_TRAIL, -1)

#         # 5. FOV Polar Mapping Layer (Cyan Landmarks)
#         optical_center_x = 320.0
#         fov_half_rad = math.radians(30.0)  # 60-degree Field of View
#         estimated_distance = 80.0

#         for pt in curr_pts:
#             pixel_offset_x = pt[0] - optical_center_x
#             angle_offset = -(pixel_offset_x / optical_center_x) * fov_half_rad
#             ray_angle = self.heading + angle_offset

#             # Trigonometric raycast out to fixed radius
#             lx = self.camera_pos[0] + estimated_distance * math.cos(ray_angle)
#             ly = self.camera_pos[1] - estimated_distance * math.sin(ray_angle)

#             lx = int(np.clip(lx, 0, MAP_SIZE - 1))
#             ly = int(np.clip(ly, 0, MAP_SIZE - 1))

#             cv2.circle(self.landmark_canvas, (lx, ly), 1, COLOR_LANDMARK, -1)
            
#     def _check_loop_closure(self, kp, des):
#         if not self.home_armed or self.home_des is None or des is None or len(des) == 0:
#             return
#         matches = self.home_matcher.match(self.home_des, des)
#         strict_home_matches = [m for m in matches if m.distance < HOME_MATCH_THRESHOLD]
#         if len(strict_home_matches) > HOME_LOOP_CLOSURE_MIN_MATCHES:
#             print(f"[LOOP CLOSURE DETECTED] {len(strict_home_matches)} strong matches "
#                   f"vs home keyframe -- snapping position & heading to erase drift.")
#             self.camera_pos = self.home_pos.copy()
#             self.heading = self.home_heading
#             cv2.circle(self.trail_canvas, tuple(self.camera_pos.astype(int)), 2, COLOR_TRAIL, -1)

#     def _manage_keyframes_and_relocalize(self, kp, des):
#         if des is None or len(des) < 15:
#             return

#         now = time.time()

#         # 1. Check current frame against stored keyframe memory (Loop Closure / Relocalization)
#         best_match_count = 0
#         best_keyframe = None

#         for kf in self.keyframes:
#             # Skip keyframes saved in the last 3 seconds to avoid self-matching immediate frames
#             if now - kf['time'] < 3.0:
#                 continue

#             matches = self.home_matcher.match(kf['des'], des)
#             strict_matches = [m for m in matches if m.distance < HOME_MATCH_THRESHOLD]

#             if len(strict_matches) > HOME_LOOP_CLOSURE_MIN_MATCHES and len(strict_matches) > best_match_count:
#                 best_match_count = len(strict_matches)
#                 best_keyframe = kf

#         # If a strong match is found with a previously visited location, snap pose to erase drift!
#         if best_keyframe is not None:
#             print(f"[RELOCALIZATION] Matched past keyframe ({best_match_count} features)! Correcting position drift.")
#             # Smoothly snap position and heading to the matched keyframe's location
#             self.camera_pos = best_keyframe['pos'].copy()
#             self.heading = best_keyframe['heading']
#             cv2.circle(self.trail_canvas, tuple(self.camera_pos.astype(int)), 3, (255, 0, 255), -1) # Magenta correction dot
#             return

#         # 2. Store a NEW keyframe every 2.5 seconds if we are moving through new areas
#         if now - self.last_keyframe_time > 2.5:
#             self.keyframes.append({
#                 'kp': kp,
#                 'des': des,
#                 'pos': self.camera_pos.copy(),
#                 'heading': self.heading,
#                 'time': now
#             })
#             self.last_keyframe_time = now
#             # Keep memory lean (store up to 100 keyframes max)
#             if len(self.keyframes) > 100:
#                 self.keyframes.pop(0)
                
# # ----------------------------------------------------------------------
# # MAIN
# # ----------------------------------------------------------------------
# def main():
#     video_thread = VideoReceiverThread(state)
#     video_thread.start()
#     mapper = VSlamMapper()
#     cv2.namedWindow("ESP32-CAM Feed", cv2.WINDOW_NORMAL)
#     cv2.namedWindow("Landmark Map", cv2.WINDOW_NORMAL)
#     print("Move the camera by hand to build the map. Press ESC to quit, ENTER to arm home anchor.")
#     try:
#         while state.running:
#             if state.new_frame_event.wait(timeout=0.05):
#                 state.new_frame_event.clear()
#                 with state.frame_lock:
#                     frame = state.latest_frame.copy() if state.latest_frame is not None else None
#                 if frame is not None:
#                     try:
#                         display_frame, map_canvas = mapper.process_frame(frame)
#                         cv2.imshow("ESP32-CAM Feed", display_frame)
#                         cv2.imshow("Landmark Map", map_canvas)
#                     except cv2.error as e:
#                         print(f"[SLAM] Skipped a bad frame: {e}")

#             key = cv2.waitKey(1) & 0xFF
#             if key == 27:       # ESC
#                 break
#             elif key == 13:     # ENTER -- arm the home anchor
#                 mapper.arm_home_anchor()
#     finally:
#         state.running = False
#         video_thread.join(timeout=2)
#         cv2.destroyAllWindows()
#         print("Shutdown complete.")

# if __name__ == "__main__":
#     main()

"""
vslam_landmark_test.py
=======================
Standalone ESP32-CAM visual-SLAM landmark mapping test with continuous 
relocalization and loop closure memory.
"""

import socket
import threading
import time
import math
import cv2
import numpy as np

# ----------------------------------------------------------------------
# CONFIG
# ----------------------------------------------------------------------
UDP_IP = "0.0.0.0"
UDP_PORT = 50005

FRAME_W, FRAME_H = 640, 480
OPTICAL_CENTER = np.array([FRAME_W / 2.0, FRAME_H / 2.0])   # (320, 240)

MAP_SIZE = 700                                               # Canvas size
MAP_ORIGIN = np.array([MAP_SIZE / 2.0, MAP_SIZE / 2.0])     # Center start

ORB_FEATURES = 600
GOOD_MATCH_RATIO = 0.78           

# Colors (BGR order)
COLOR_TRAIL = (0, 0, 255)          # RED   -- Camera trail
COLOR_LANDMARK = (255, 255, 0)     # CYAN  -- Structural points
COLOR_CURRENT_POS = (0, 255, 0)    # GREEN -- Current position head
COLOR_RELOC = (255, 0, 255)        # MAGENTA -- Relocalization flash
COLOR_TRACK_ANCHOR = (0, 255, 0)   # GREEN -- Tracked ORB keypoints

# --- TUNED RELOCALIZATION CONSTANTS FOR ESP32-CAM STREAMING ---
STRICT_HAMMING_THRESHOLD = 42     # Relaxed for JPEG compression noise
MIN_CONFIDENT_MATCHES = 8        
HOME_MATCH_THRESHOLD = 40         # Distance threshold for keyframe matching
HOME_LOOP_CLOSURE_MIN_MATCHES = 10 # Minimum matches to trigger pose correction

# ----------------------------------------------------------------------
# SHARED STATE
# ----------------------------------------------------------------------
class SharedState:
    def __init__(self):
        self.frame_lock = threading.Lock()
        self.latest_frame = None
        self.new_frame_event = threading.Event()
        self.running = True

state = SharedState()

# ----------------------------------------------------------------------
# UDP VIDEO INGESTION
# ----------------------------------------------------------------------
class VideoReceiverThread(threading.Thread):
    def __init__(self, shared: SharedState):
        super().__init__(daemon=True)
        self.shared = shared
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind((UDP_IP, UDP_PORT))
        self.sock.settimeout(1.0)

        self._buffer = bytearray()
        self._collecting = False

    def run(self):
        print(f"[Video] Listening on UDP:{UDP_PORT}")
        while self.shared.running:
            try:
                data, _addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break

            if data == b"START":
                self._buffer = bytearray()
                self._collecting = True
            elif data == b"END":
                if self._collecting and len(self._buffer) > 0:
                    self._decode_frame(bytes(self._buffer))
                self._collecting = False
                self._buffer = bytearray()
            elif self._collecting:
                self._buffer.extend(data)

        self.sock.close()

    def _decode_frame(self, jpeg_bytes: bytes):
        arr = np.frombuffer(jpeg_bytes, dtype=np.uint8)
        frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
        if frame is not None:
            with self.shared.frame_lock:
                self.shared.latest_frame = frame
            self.shared.new_frame_event.set()

# ----------------------------------------------------------------------
# VISUAL ODOMETRY & RELOCALIZATION MAPPER
# ----------------------------------------------------------------------
class VSlamMapper:
    def __init__(self):
        self.orb = cv2.ORB_create(nfeatures=ORB_FEATURES)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING)                     

        self.prev_kp = None
        self.prev_des = None

        self.camera_pos = MAP_ORIGIN.copy()   
        self.heading = 0.0                    
        
        self.trail_canvas = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)
        self.landmark_canvas = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)

        # Automatic Keyframe Memory for Relocalization
        self.keyframes = []
        self.last_keyframe_time = 0.0
        self.reloc_flash_counter = 0

    def process_frame(self, frame_bgr: np.ndarray):
        gray = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2GRAY)
        kp, des = self.orb.detectAndCompute(gray, None)

        display_frame = frame_bgr.copy()
        if kp is not None:
            for k in kp:
                x, y = int(k.pt[0]), int(k.pt[1])
                cv2.circle(display_frame, (x, y), 2, COLOR_TRACK_ANCHOR, -1)

        if self.prev_des is not None and des is not None and len(des) >= MIN_CONFIDENT_MATCHES:
            self._update_localization_and_map(kp, des)
            self._manage_keyframes_and_relocalize(kp, des)

        self.prev_kp, self.prev_des = kp, des

        # Composite rendering
        composite = cv2.add(self.trail_canvas, self.landmark_canvas)
        
        # Color head: Flash Magenta on active relocalization, else Green
        head_color = COLOR_RELOC if self.reloc_flash_counter > 0 else COLOR_CURRENT_POS
        if self.reloc_flash_counter > 0:
            self.reloc_flash_counter -= 1
            cv2.putText(display_frame, "RELOCALIZED!", (20, 40), 
                        cv2.FONT_HERSHEY_SIMPLEX, 1.0, COLOR_RELOC, 2)

        cv2.circle(composite, tuple(self.camera_pos.astype(int)), 7, head_color, -1)
        
        # Heading Direction Arrow
        arrow_len = 18
        arrow_end_x = int(self.camera_pos[0] + arrow_len * math.cos(self.heading))
        arrow_end_y = int(self.camera_pos[1] - arrow_len * math.sin(self.heading))
        cv2.line(composite, tuple(self.camera_pos.astype(int)), (arrow_end_x, arrow_end_y), (0, 0, 255), 2)
        
        return display_frame, composite

    def _update_localization_and_map(self, kp, des):
        raw_matches = self.matcher.knnMatch(self.prev_des, des, k=2)

        ratio_ok_matches = []
        for pair in raw_matches:
            if len(pair) < 2:
                continue
            m, n = pair
            if m.distance < GOOD_MATCH_RATIO * n.distance:
                ratio_ok_matches.append(m)

        strict_matches = [m for m in ratio_ok_matches if m.distance < STRICT_HAMMING_THRESHOLD]

        if len(strict_matches) < MIN_CONFIDENT_MATCHES:
            return

        prev_pts = np.float32([self.prev_kp[m.queryIdx].pt for m in strict_matches])
        curr_pts = np.float32([kp[m.trainIdx].pt for m in strict_matches])

        # 1. Rotation tracking via horizontal optical flow
        diffs = curr_pts - prev_pts
        avg_dx = float(np.mean(diffs[:, 0]))
        self.heading += -avg_dx * 0.0030

        # 2. Translation via radial optical expansion
        cx, cy = 320.0, 240.0
        r_prev = np.hypot(prev_pts[:, 0] - cx, prev_pts[:, 1] - cy)
        r_curr = np.hypot(curr_pts[:, 0] - cx, curr_pts[:, 1] - cy)
        
        radial_expansion = float(np.mean(r_curr - r_prev))
        avg_dy = float(np.mean(diffs[:, 1]))
        forward_step = (radial_expansion * 1.4) - (avg_dy * 0.20)

        # Update position
        self.camera_pos[0] += forward_step * math.cos(self.heading)
        self.camera_pos[1] -= forward_step * math.sin(self.heading)
        self.camera_pos = np.clip(self.camera_pos, 0, MAP_SIZE - 1)

        cv2.circle(self.trail_canvas, tuple(self.camera_pos.astype(int)), 1, COLOR_TRAIL, -1)

        # 3. Raycast Landmark Layer
        fov_half_rad = math.radians(30.0)
        estimated_distance = 75.0

        for pt in curr_pts:
            pixel_offset_x = pt[0] - cx
            angle_offset = -(pixel_offset_x / cx) * fov_half_rad
            ray_angle = self.heading + angle_offset

            lx = int(np.clip(self.camera_pos[0] + estimated_distance * math.cos(ray_angle), 0, MAP_SIZE - 1))
            ly = int(np.clip(self.camera_pos[1] - estimated_distance * math.sin(ray_angle), 0, MAP_SIZE - 1))

            cv2.circle(self.landmark_canvas, (lx, ly), 1, COLOR_LANDMARK, -1)

    def _manage_keyframes_and_relocalize(self, kp, des):
        now = time.time()

        # A. Relocalization Check: Compare current frame against stored keyframes
        best_match_count = 0
        best_keyframe = None

        for kf in self.keyframes:
            # Avoid matching keyframes created in the last 4 seconds
            if now - kf['time'] < 4.0:
                continue

            matches = self.matcher.knnMatch(kf['des'], des, k=2)
            good = [m[0] for m in matches if len(m) == 2 and m[0].distance < GOOD_MATCH_RATIO * m[1].distance]
            strict = [m for m in good if m.distance < HOME_MATCH_THRESHOLD]

            if len(strict) > HOME_LOOP_CLOSURE_MIN_MATCHES and len(strict) > best_match_count:
                best_match_count = len(strict)
                best_keyframe = kf

        # Relocalize position if a strong visual anchor match is found
        if best_keyframe is not None:
            print(f"[RELOCALIZED] Found {best_match_count} matches with past keyframe! Correcting pose.")
            self.camera_pos = best_keyframe['pos'].copy()
            self.heading = best_keyframe['heading']
            self.reloc_flash_counter = 15  # Show visual flash for 15 frames
            cv2.circle(self.trail_canvas, tuple(self.camera_pos.astype(int)), 5, COLOR_RELOC, -1)
            return

        # B. Keyframe Storage: Save a snapshot every 2.0s when features are distinct
        if now - self.last_keyframe_time > 2.0 and len(des) >= 20:
            self.keyframes.append({
                'kp': kp,
                'des': des,
                'pos': self.camera_pos.copy(),
                'heading': self.heading,
                'time': now
            })
            self.last_keyframe_time = now
            if len(self.keyframes) > 60:
                self.keyframes.pop(0)

# ----------------------------------------------------------------------
# MAIN EXECUTION LOOP
# ----------------------------------------------------------------------
def main():
    video_thread = VideoReceiverThread(state)
    video_thread.start()
    mapper = VSlamMapper()

    cv2.namedWindow("ESP32-CAM Feed", cv2.WINDOW_NORMAL)
    cv2.namedWindow("Landmark Map", cv2.WINDOW_NORMAL)
    print("Move camera slowly to map. System auto-relocalizes when returning to old spots.")

    try:
        while state.running:
            if state.new_frame_event.wait(timeout=0.05):
                state.new_frame_event.clear()
                with state.frame_lock:
                    frame = state.latest_frame.copy() if state.latest_frame is not None else None

                if frame is not None:
                    try:
                        display_frame, map_canvas = mapper.process_frame(frame)
                        cv2.imshow("ESP32-CAM Feed", display_frame)
                        cv2.imshow("Landmark Map", map_canvas)
                    except cv2.error as e:
                        print(f"[SLAM Error] Frame skipped: {e}")

            key = cv2.waitKey(1) & 0xFF
            if key == 27:  # ESC
                break
    finally:
        state.running = False
        video_thread.join(timeout=2)
        cv2.destroyAllWindows()
        print("Shutdown complete.")

if __name__ == "__main__":
    main()