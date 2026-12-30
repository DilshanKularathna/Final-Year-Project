# Three-day physical demo plan (Windows 10)

## Demo target

Use the existing `fleet-coord` stack to show two Smorphi Single robots being localized from their already-mounted fiducial tags by a phone camera and driven to safe targets from one Windows laptop. Identify the tag family and IDs rather than replacing the tags. Include a human-priority pause/request and a tested wireless firmware update. Keep the robot motion slow and use camera feedback; do not make the demo depend on wheel encoders, the IMU, IR sensors, WSL2, Gazebo, or model training.

The demo is a physical foundation for the project. It does not claim automatic worker pose/activity recognition yet.

## Ready-to-show acceptance checks

- Both robots have unique tag IDs and network addresses and appear in the live camera/map view.
- Each robot can be moved slowly to a clicked target using camera pose feedback.
- With both robots enabled, the existing separation guard blocks a command that would move a robot toward the other inside the configured safety radius.
- Pressing Space stops both; `e` latches the robot-side emergency stop and `r` releases it.
- If camera pose updates stop, the laptop sends zero velocity; if laptop commands stop, firmware watchdog stops the robot.
- At least one firmware change is uploaded over Wi-Fi after the initial USB flash; Day 3 repeats this for robot 2.
- The operator can invoke the human-priority pause with Space and explicitly resume by selecting a new target. Automatic person detection is a stretch goal only.

## Scope choices

**Use now:** `fleet-coord/firmware/smorphi_udp_bridge`, `hardware/smorphi_bridge`, `hardware/perception`, and `hardware/tools/go_to_point.py`. The existing path already has a UDP command protocol, a 300 ms firmware watchdog, camera tag tracking, target control, logging, and a robot-to-robot proximity guard.

**Do not spend the three days on:** ROS/WSL2, Gazebo, a custom activity classifier, retraining or transferring a model, encoder closed-loop control, IMU integration, or multi-robot path planning. The figure’s YOLO pose/activity, fuzzy readiness, and A* stages remain follow-on work.

**Human-aware behavior for this build:** use the existing human-operated Space stop as a priority pause while the robots are moving; resume by explicitly clicking a new target. This is human-in-the-loop priority, not camera-based worker detection. If the base demo is complete, a printed tag carried by the person can be explored as a simple visible trigger, but it must not be presented as robust worker tracking without calibration and tests.

## Day 1 — Windows bring-up, one robot, and OTA foundation

1. Stay on Windows 10. The isolated Python 3.13 environment is installed at `fleet-coord/.venv`; activate it with `fleet-coord/.venv/Scripts/Activate.ps1`. OpenCV contrib and `cv2.aruco` are present. Do not wait on WSL2.
2. Confirm the exact ESP32 model and a working USB/COM connection for each robot. Pick one shared 2.4 GHz network that allows laptop-to-robot traffic; record the laptop and robot IPs. Do not assume the example `192.168.50.x` subnet matches a phone hotspot.
3. Keep the two tags already mounted on the robots. Check they are flat, centered, and not glossy or damaged. Do not print replacements unless the detector cannot identify them or they are too small/blurred.
4. Build/flash the existing UDP bridge over USB to robot 1, with a unique robot ID and network config. Test ping/telemetry and then test forward, lateral, turn, and stop with wheels raised. Keep the first floor test at low speed and use a clear area.
5. ArduinoOTA servicing is now integrated in the same UDP bridge firmware. Set a private `OTA_PASSWORD` in each local `config.h`, flash over USB, and verify one Wi-Fi update. Keep a USB recovery path. The `multi_robot_platformio` OTA example is not itself the Smorphi bridge firmware, so do not treat its sample robot sketches as ready-to-flash Smorphi firmware.
6. Flash/configure robot 2 with its own robot ID and IP; verify both reply independently. The OTA upload can be deferred to Day 3, but remains a required acceptance item for both robots.

**Day 1 exit gate:** laptop can command and stop robot 1 over UDP, the watchdog stop is observed, robot 2 can be addressed without collision/confusion, and the OTA method is demonstrated on robot 1 or the precise compile/config blocker is recorded.

## Day 2 — Phone view, calibration, and one-robot closed loop

1. Start `hardware/tools/phone_camera_server.py` on Windows and open its HTTPS page on the phone. Grant camera permission, choose the rear camera, turn landscape, and confirm `hardware/tools/find_tags.py` previews the local `/video` endpoint.
2. Choose a stable view that sees the whole test area. Prefer a temporary overhead mount. If only an oblique view is possible, use the existing tag-plane calibration; do not use a floor-plane homography for robot tags.
3. Measure the usable arena dimensions and save the actual bounds, camera URL, robot IPs, and tag IDs in the local `fleet-coord/hardware/tools/arena.json`. Keep local credentials out of tracked files.
4. Run `find_tags.py`, press `d` to scan dictionaries, and record the family and both printed IDs. The photo suggests AprilTag-style markers, but do not hardcode a family from the angled photo. Assign the observed IDs to the physical robot numbers in local `arena.json`, save the dictionary with `s`, then run `calibrate_tag_plane.py` with at least four well-spread points (six if time permits). Verify a held-out position and redo calibration if the error is visibly large or above roughly 3 cm RMS.
5. Run `live_view.py`; verify position and tag heading. Calibrate heading for robot 1, then run `go_to_point.py --robots 1 --speed 0.08` (raise toward 0.10 only after motion is predictable). Check a target, stop, lost-tag stop, and e-stop.
6. Keep the camera fixed after calibration. If the phone mount moves, recalibrate.

**Day 2 exit gate:** robot 1 is visibly localized and can reach a few clicked targets slowly, with stop behavior verified. Camera view and floor dimensions are saved in `arena.json`.

## Day 3 — Second robot, coordination, human priority, and rehearsal

1. Add robot 2’s tag/IP to `arena.json`. Reuse the same camera calibration if both tags sit at the same height; calibrate robot 2’s heading offset individually.
2. Run both in the view at low speed. Test one robot at a time first, then run two non-crossing targets. Deliberately place them near the configured separation radius and verify the guard blocks motion toward the other robot. Do not demonstrate crossing-path autonomy; the current code has a proximity stop, not a path planner.
3. Demonstrate the human-priority pause while motion is active with Space, then resume by explicitly selecting and clicking a target. Explain that worker detection and intent recognition are later work.
4. Upload the final firmware to both robots over OTA (initial USB flash is expected). Reboot each, verify it returns on the network, then rerun ping, movement, watchdog, and stop checks.
5. Rehearse a short sequence: both tags visible → robot 1 delivers to target A → robot 2 goes to target B → human priority pause → resume/stop → show CSV log and OTA update proof. Charge both robots and the phone; keep USB cables available.

**Day 3 exit gate:** repeatable 2-robot demo, human-priority action, local watchdog/e-stop, and OTA demonstrated on each robot or a clearly recorded device-specific blocker.

## Physical setup decisions to make when the space is available

- Measure the floor area and choose bounds with a buffer around walls and furniture.
- Identify a camera position that sees all robot tags without the operator blocking them; note height, angle, stream URL, and whether the phone can stay fixed and charging.
- Mark a small test arena with tape and two non-crossing routes. Leave room for a person to reach the stop control.
- Check the robots’ top surface/tag height is similar. If not, each tag may need a separate plane calibration; the current config has one shared tag plane.
- Confirm whether the phone hotspot isolates clients. If it does, use a laptop hotspot or another router that permits laptop-to-robot UDP and phone-to-laptop video.

## Hardware/library findings from the supplied files

- The two existing tags are visible in the supplied photo, but their family and IDs are not reliable to read from that oblique image. `find_tags.py` will identify them from the live phone stream (or a straight-on image).
- The supplied `smorphi_single.h` declares `Move(..., RPS_M1..RPS_M4)` but has no usable IMU API beyond a comment. The library implementation sets its wheel feedback gain `kp` to zero, so the present `Move()` path is effectively open-loop.
- `smorphi_ROS_Encoder.ino` calls `encoder_begin()`, `evaluate_velocity_feedback()`, and `RPS_M1..RPS_M4`, but their definitions are absent from the supplied sketch/library files. Do not base the three-day demo on this sketch until those definitions and sensor pin/electrical details are found and validated.
- No IR sensors are available for this build. Leave `IR_MODE` disabled; do not count on IR telemetry or obstacle response.
- The UDP firmware now has an ArduinoOTA service; it remains disabled until `OTA_PASSWORD` is set in the local config and an initial USB flash is done. The separate `multi_robot_platformio` sample has placeholder/different motor code and is not the Smorphi OTA target.
- The supplied BLE demo is useful as evidence that the vendor library can issue directional commands, but it is not the fleet transport/control path.
- `.DS_Store` contains Finder metadata and is not a project instruction or implementation dependency.

## Tomorrow’s facts that will tighten the plan

1. Usable area width × length and floor surface.
2. Phone model/OS, so its one-time local certificate trust steps can be checked.
3. Mounting options and approximate camera height/angle.
4. Exact ESP32 board model for both robots and the current working USB/COM setup.
5. Router/hotspot topology and whether its clients can reach each other.
6. Available uninterrupted work hours over the three days.

