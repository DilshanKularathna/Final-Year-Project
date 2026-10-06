"""
host_pipeline.py
=================
Windows laptop (MSI Bravo 15) host-side pipeline for the wireless
Smorphi Mecanum robot.

Responsibilities (each on its own thread):
    1. VideoReceiverThread   - ingest UDP JPEG chunks from the ESP32-CAM,
                                reassemble frames, decode with OpenCV.
    2. VisualOdometryThread  - ORB-based frame-to-frame feature tracking,
                                producing a rough relative 2D trajectory
                                which is plotted on a live path canvas.
    3. Main thread           - owns the OpenCV display windows and
                                keyboard polling. cv2.waitKey() both
                                captures keys AND drives OpenCV's GUI
                                event loop, which on Windows must run on
                                the thread that created the window — so
                                key capture + command dispatch lives here
                                rather than in a separate worker thread.

No deep-learning object detection/tracking or Map-of-Dynamics logic is
used anywhere in this pipeline, per spec — only classical CV (ORB +
brute-force feature matching).
"""

import socket
import threading
from collections import deque

import cv2
import numpy as np

# --------------------------------------------------------------------
# CONFIG
# --------------------------------------------------------------------
ESP32_IP = "192.168.17.3"          # CONFIRMED from ESP32 serial log
CMD_PORT = 4211                    # PC -> ESP32-CAM (steering commands)
VIDEO_LISTEN_IP = "0.0.0.0"        # bind all local interfaces
VIDEO_LISTEN_PORT = 4210           # ESP32-CAM -> PC (JPEG frame chunks)

MAP_SIZE = 600                      # 2D map canvas is MAP_SIZE x MAP_SIZE px
MAP_SCALE = 2.0                     # pixel-shift -> map-units scale factor
ORB_FEATURES = 500

KEY_COMMAND_MAP = {
    ord('w'): "FORWARD",
    ord('s'): "BACKWARD",
    ord('a'): "LEFT",
    ord('d'): "RIGHT",
    ord('q'): "TURN_LEFT",
    ord('e'): "TURN_RIGHT",
    ord(' '): "STOP",
}


# --------------------------------------------------------------------
# SHARED STATE (thread-safe hand-off between video/odometry/main threads)
# --------------------------------------------------------------------
class SharedState:
    def __init__(self):
        self.frame_lock = threading.Lock()
        self.latest_frame = None          # most recent decoded BGR frame
        self.new_frame_event = threading.Event()

        self.map_lock = threading.Lock()
        self.map_canvas = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)
        self.path = deque(maxlen=5000)    # accumulated (x, y) map-space points
        self.position = np.array([MAP_SIZE / 2.0, MAP_SIZE / 2.0])  # start centered
        self.path.append(tuple(self.position.astype(int)))

        self.running = True


state = SharedState()


# --------------------------------------------------------------------
# THREAD 1 — VIDEO INGESTION
# --------------------------------------------------------------------
class VideoReceiverThread(threading.Thread):
    """
    Binds a UDP socket on VIDEO_LISTEN_PORT and reassembles JPEG frames
    that the ESP32-CAM sends as: "START" marker packet, N raw binary
    chunk packets, "END" marker packet. Because UDP gives no ordering or
    delivery guarantees, any inconsistency (missing START/END, truncated
    data) simply discards that frame and resyncs on the next START —
    this keeps the pipeline live instead of stalling on a bad frame.
    """

    def __init__(self, shared: SharedState):
        super().__init__(daemon=True)
        self.shared = shared
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # Reuse the address quickly on restart, and give the OS a larger
        # receive buffer so short bursts at ~20fps don't get dropped
        # while the odometry thread is briefly busy.
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
        self.sock.bind((VIDEO_LISTEN_IP, VIDEO_LISTEN_PORT))
        self.sock.settimeout(1.0)   # periodic wake-up so we can check `running`

        self._buffer = bytearray()
        self._collecting = False

    def run(self):
        print(f"[Video] Listening for frames on UDP:{VIDEO_LISTEN_PORT}")
        while self.shared.running:
            try:
                data, _addr = self.sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break

            if data == b"START":
                # Begin a new frame; drop anything left over from a
                # previous, incomplete frame.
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
        if frame is None:
            return  # corrupt/partial JPEG — silently drop, wait for next frame
        with self.shared.frame_lock:
            self.shared.latest_frame = frame
        self.shared.new_frame_event.set()


# --------------------------------------------------------------------
# THREAD 2 — VISUAL ODOMETRY / 2D PATH MAPPING
# --------------------------------------------------------------------
class VisualOdometryThread(threading.Thread):
    """
    Classical (non-deep-learning) visual odometry:
      - ORB keypoints + descriptors per frame
      - Brute-force Hamming matching against the previous frame
      - The median 2D pixel displacement of matched keypoints is used as
        a lightweight proxy for the camera's (and therefore robot's)
        relative motion between frames.

    This is a coarse, uncalibrated estimate (no camera intrinsics /
    essential-matrix pose recovery) — good enough for a live "breadcrumb
    trail" visualization, not for metric localization.
    """

    def __init__(self, shared: SharedState):
        super().__init__(daemon=True)
        self.shared = shared
        self.orb = cv2.ORB_create(nfeatures=ORB_FEATURES)
        self.matcher = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True)
        self.prev_kp = None
        self.prev_des = None

    def run(self):
        print("[SLAM] Visual odometry thread started.")
        while self.shared.running:
            if not self.shared.new_frame_event.wait(timeout=1.0):
                continue
            self.shared.new_frame_event.clear()

            with self.shared.frame_lock:
                frame = self.shared.latest_frame.copy() if self.shared.latest_frame is not None else None
            if frame is None:
                continue

            gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)
            kp, des = self.orb.detectAndCompute(gray, None)

            if self.prev_des is not None and des is not None and len(des) > 0:
                self._update_odometry(kp, des)

            self.prev_kp, self.prev_des = kp, des

    def _update_odometry(self, kp, des):
        matches = self.matcher.match(self.prev_des, des)
        if len(matches) < 8:
            return  # too few matches to trust a displacement estimate

        matches = sorted(matches, key=lambda m: m.distance)[:60]
        deltas = []
        for m in matches:
            p_prev = np.array(self.prev_kp[m.queryIdx].pt)
            p_curr = np.array(kp[m.trainIdx].pt)
            deltas.append(p_curr - p_prev)

        median_delta = np.median(np.array(deltas), axis=0)   # (dx, dy) in pixels
        mag = np.linalg.norm(median_delta)
        if mag < 1e-6:
            return

        # A forward-moving camera makes tracked features drift *backwards*
        # across the image, so we invert the sign when projecting onto
        # the map, then compress/scale from pixel-space to map-space.
        map_delta = (-median_delta / mag) * min(mag, 25.0) * MAP_SCALE * 0.1

        with self.shared.map_lock:
            self.shared.position += map_delta
            self.shared.position = np.clip(self.shared.position, 0, MAP_SIZE - 1)
            point = tuple(self.shared.position.astype(int))
            self.shared.path.append(point)
            self._draw_path()

    def _draw_path(self):
        canvas = np.zeros((MAP_SIZE, MAP_SIZE, 3), dtype=np.uint8)
        pts = list(self.shared.path)
        for i in range(1, len(pts)):
            cv2.line(canvas, pts[i - 1], pts[i], (0, 220, 0), 2)
        if pts:
            cv2.circle(canvas, pts[-1], 5, (0, 0, 255), -1)  # current position marker
        self.shared.map_canvas = canvas


# --------------------------------------------------------------------
# COMMAND SENDER (used from the main thread's key-capture loop)
# --------------------------------------------------------------------
class CommandSender:
    def __init__(self, target_ip: str, target_port: int):
        self.target = (target_ip, target_port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

    def send(self, command: str):
        self.sock.sendto(command.encode("utf-8"), self.target)
        print(f"[CMD] -> {command}")


# --------------------------------------------------------------------
# MAIN — display windows + keyboard capture + command dispatch
# --------------------------------------------------------------------
def main():
    video_thread = VideoReceiverThread(state)
    odom_thread = VisualOdometryThread(state)
    video_thread.start()
    odom_thread.start()

    commander = CommandSender(ESP32_IP, CMD_PORT)

    cv2.namedWindow("ESP32-CAM Feed", cv2.WINDOW_NORMAL)
    cv2.namedWindow("2D Path Map", cv2.WINDOW_NORMAL)

    print("Controls: W/A/S/D = move, Q/E = turn, SPACE = stop, ESC = quit")

    try:
        while True:
            with state.frame_lock:
                frame = state.latest_frame.copy() if state.latest_frame is not None else None
            if frame is not None:
                cv2.imshow("ESP32-CAM Feed", frame)

            with state.map_lock:
                cv2.imshow("2D Path Map", state.map_canvas)

            # cv2.waitKey both drives the GUI event loop AND is the
            # keyboard-capture mechanism per spec.
            key = cv2.waitKey(1) & 0xFF
            if key == 27:  # ESC
                break
            elif key in KEY_COMMAND_MAP:
                commander.send(KEY_COMMAND_MAP[key])

    finally:
        state.running = False
        video_thread.join(timeout=2)
        odom_thread.join(timeout=2)
        cv2.destroyAllWindows()
        commander.send("STOP")   # fail-safe: stop the robot on exit
        print("Shutdown complete.")


if __name__ == "__main__":
    main()