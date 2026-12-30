# fleet-coord

Human-aware multi-robot coordination on Smorphi robots (FYP). Design docs live in the FYP2 project; this repo holds the code.

## Guides, in order
1. `hardware/README.md` — flash the robot firmware, bench-test the Wi-Fi link, calibrate speed.
2. `hardware/tools/README.md` — built-in phone camera web page, ArUco tags, calibration, click-to-drive.

## Layout
```
firmware/smorphi_udp_bridge/   ESP32 firmware (UDP velocity bridge, local safety)
hardware/smorphi_bridge/       laptop UDP client, mock robot, bench tests
hardware/perception/           camera reader, ArUco + calibration geometry, pose tracker
hardware/fleet_driver.py       drives robots to targets from camera poses (safety rules, logging)
hardware/tools/                command-line tools (find_tags, calibrate_*, live_view, calib_heading, go_to_point)
core/control/go_to_point.py    holonomic go-to-point controller (no hardware imports)
tests/                         run with: python -m pytest tests -v   (no hardware needed)
```
`core/` must never import from `hardware/`, so the same code can later run in the simulator.
