# Compile & Upload Commands

Run these from the project root (folder containing `platformio.ini`).

## Compile only (check for errors, no upload)
```
platformio run -e robot1
platformio run -e robot2
platformio run -e robot3
platformio run -e robot4
```

## Compile + Upload (USB)
```
platformio run -e robot1 --target upload
platformio run -e robot2 --target upload
platformio run -e robot3 --target upload
platformio run -e robot4 --target upload
```

## OTA Upload (Wi-Fi / ArduinoOTA)
1. Copy `include/ota_secrets.h.example` to `include/ota_secrets.h` (gitignored) and set `WIFI_SSID`, `WIFI_PASSWORD`, and `OTA_PASSWORD`.
2. Update `--auth=` in `platformio.ini` (`[env:robotN_ota]`) to match `OTA_PASSWORD`.
3. Flash once over USB so the robot boots with `RobotOTA` enabled:
   ```
   platformio run -e robot1 --target upload
   ```
4. Upload subsequent updates wirelessly:
   ```
   platformio run -e robot1_ota --target upload
   platformio run -e robot2_ota --target upload
   platformio run -e robot3_ota --target upload
   platformio run -e robot4_ota --target upload
   ```
   If `robotN.local` fails to resolve on Windows, replace `upload_port` with the robot's IP printed on Serial (`[OTA] Ready at ...`).

## Open Serial Monitor
```
platformio device monitor -e robot1
```
Press `Ctrl+C` to exit.

## List connected boards / COM ports
```
platformio device list
```
Use this to confirm which port a robot is on before setting `upload_port` in `platformio.ini`.

## Clean build files (if something seems stuck/cached)
```
platformio run -e robot1 --target clean
```

## Notes
- `-e robotN` picks which `[env:robotN]` from `platformio.ini` to use.
- Only plug in **one robot at a time** when uploading, unless each has a confirmed unique `upload_port`.
- If upload fails with a chip mismatch error, run `platformio device list` and re-check `board` / `upload_port` in `platformio.ini` for that robot.
