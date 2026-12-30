# Smorphi bring-up: Wi-Fi control from the laptop

## What's here
| File | Runs on | Purpose |
|---|---|---|
| `../firmware/smorphi_udp_bridge/smorphi_udp_bridge.ino` | robot ESP32 | Receives velocity commands over Wi-Fi UDP, drives the robot via the vendor `smorphi_single` library's `Move()`, and serves ArduinoOTA. Local safety: 300 ms command watchdog, speed limits, wheel desaturation, Wi-Fi-loss stop, latched e-stop. |
| `../firmware/smorphi_udp_bridge/config.example.h` | — | Copy to `config.h` per robot: robot ID, Wi-Fi, limits. |
| `smorphi_bridge/smorphi_link.py` | laptop | Python client: `send_velocity`, `stop`, `estop`, `ping`, telemetry, latency stats. |
| `smorphi_bridge/motion_test.py` | laptop | Bench tests: latency, square, rotate, speed calibration. |
| `smorphi_bridge/mock_robot.py` | laptop | Fake robot speaking the same protocol (for developing without hardware). |
| `../tests/test_bridge_mock.py` | laptop | `python -m pytest tests -v` (10 tests, no hardware). |

## Network
Use a **dedicated router or a laptop hotspot**, not campus Wi-Fi. Set the SSID and password in `config.h`. Robot N gets static IP `192.168.50.(100+N)`; change `NET_*` in `config.h` if your router uses another subnet (a phone hotspot usually does — check its address range first).

## First bring-up (one robot)
1. Install in Arduino IDE: ESP32 board support, plus the libraries the vendor code needs: **Adafruit Motor Shield V2**, **Adafruit MCP23017**, Adafruit BusIO, and the `smorphi_single` library itself.
2. In Arduino IDE, open `firmware/smorphi_udp_bridge/smorphi_udp_bridge.ino`. The matching `config.h` must stay next to this sketch in the same folder. This folder is already named to match the `.ino`, so Arduino IDE can compile it directly without PlatformIO.
3. The local `config.h` is already present on this machine. For another checkout, copy `config.example.h` to `config.h`, then set `ROBOT_ID`, Wi-Fi name/password, and a non-empty `OTA_PASSWORD` if OTA is wanted. Use a different `ROBOT_ID` and static IP for each robot. Keep `config.h` local; it is git-ignored.
4. Select the ESP32 board and USB port in Arduino IDE, then click **Upload**. Open Serial Monitor at 115200 and note the robot IP printed after `WiFi CONNECTED`. Use that address below; the IP depends on your router or hotspot.
5. **Robot on a stand, wheels off the ground.** On the laptop:
   ```
   cd hardware/smorphi_bridge
   python motion_test.py --host 192.168.32.20 latency --seconds 10
   python motion_test.py --host 192.168.32.20 square --speed 0.3 --seg 1
   ```
   Check each wheel turns the right way for forward, left, back, right. Replace `192.168.32.20` with the IP printed by your robot if it changes.
6. Watchdog check: start `square`, press Ctrl+C mid-run, confirm the wheels stop within about 0.3 s. Then switch the router off while it's running and confirm the robot stops.
7. On the floor: `calib --axis x` and `calib --axis y` at 0.10, 0.15, 0.20 m/s. Record the actual/commanded ratio per robot. The vendor library runs the motors open-loop (no encoder feedback), so expect each robot to differ; the overhead camera closes the loop later.

## OTA updates (after the first USB flash)

The UDP bridge starts ArduinoOTA after joining Wi-Fi and stops the motors before writing firmware. The robot advertises as `smorphi-<ROBOT_ID>.local` and reboots after a successful update.

1. Set `OTA_PASSWORD` in that robot's local `config.h`, then upload the firmware once by USB. OTA cannot be enabled until a firmware containing `ArduinoOTA` has booted.
2. Keep the laptop on the same network. In Arduino IDE, choose the robot's `smorphi-1` or `smorphi-2` network port under **Tools → Port**, then upload the updated sketch. If the name does not resolve, use the robot IP shown in Serial Monitor and check that Windows Firewall permits the IDE/ESP OTA traffic on the active network profile.
3. Wait for the robot to reboot. Confirm its Wi-Fi address in Serial Monitor and run a UDP ping before moving it.
4. If OTA fails, reconnect USB and upload the same sketch locally. Do not change the robot's `ROBOT_ID` during a routine OTA update.

The `multi_robot_platformio` directory contains a separate sample OTA module, but its sample robot main files are not this Smorphi UDP bridge. Use the ArduinoOTA service in this directory for the physical demo.

## Things found in the vendor library worth knowing
- **PWM overflow:** wheel speed maps to PWM as `v * 235 / 1.1 + 20` with no upper clamp, so any wheel above 1.1 m/s wraps around to a wrong low value. The firmware's desaturation prevents this. Don't call the library's `Move*()` functions directly with large values.
- **Use `Move()` only.** The `MoveTurn*` and `CenterPivot*` helpers use different PWM scalings; `Move()` is the one with consistent units (m/s, rad/s).
- **If the robot ignores all commands:** `sm_getShape()` only returns shape `'1'` when the solenoid feedback pin (MCP pin 14) reads HIGH. Otherwise the kinematics are skipped and the wheels never get new speeds. On a single unit with nothing on that pin it reads HIGH (pull-up), so it should work — but check this first if motors stay silent.
- **Open-loop speed:** `kp = 0` and the RPS feedback arguments are unused, so real speed depends on battery level and floor. Calibrate with a full battery and re-check when it's low.
- **Minimum speed / motor dead zone:** Some robots may not move at `0.1 m/s`. For the initial square test, use `--speed 0.3 --seg 1` with the robot on a stand and its wheels off the ground. The firmware caps linear speed at `0.35 m/s`; after confirming movement, calibrate on the floor at lower speeds and increase only as needed.
- **Built-in IR sensors:** module 1 has six digital sensors on MCP pins 0, 2, 4, 6, 8, 10. The firmware reports them in telemetry (`ir_bits`) but doesn't act on them by default (`IR_MODE 0`). First find out which pin faces which direction and their range (hold a hand in front of each one, watch `ir_bits`). If the range is useful, set `IR_MODE 1` (slow to 0.05 m/s while triggered). This may remove the need to buy ToF sensors.

## Protocol summary
Laptop → robot: `V <seq> <vx> <vy> <w>` (body frame: forward m/s, left m/s, CCW rad/s), `S` stop, `E` latched e-stop, `R` release, `P <n>` ping.
Robot → laptop: `T <id> <ack_seq> <ir_bits> <flags> <rssi> <uptime_ms> <vx> <vy> <w>` at 10 Hz; `A <id> <n>` ping reply.
Send `V` at 20 Hz. Missing a few packets is fine (the watchdog allows about 5 in a row).

## Next: camera localization
Once one robot passes the checks above, continue with `tools/README.md`: phone camera, tag calibration, and click-to-drive.
