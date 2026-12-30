// Copy this file to config.h (same folder) and edit it for each robot.
// config.h is git-ignored so Wi-Fi passwords don't end up in the repo.
#pragma once

// ---- Identity -------------------------------------------------------------
// Unique per robot: 1, 2, 3, 4. Also sets the last digit of the static IP.
#define ROBOT_ID 1

// ---- Wi-Fi ------------------------------------------------------------------
// Use a dedicated router or laptop hotspot, not campus Wi-Fi
// (campus networks often block device-to-device UDP and add latency).
#define WIFI_SSID "fleet-net"
#define WIFI_PASS "change-me"

// Uncomment and set a private password to enable ArduinoOTA.
// OTA stays disabled until this is configured.
// #define OTA_PASSWORD "set-your-private-ota-password"

// Static IPs make robots easy to find: robot N = 192.168.50.(100 + N)
#define USE_STATIC_IP 1
#define NET_A 192
#define NET_B 168
#define NET_C 50
#define GATEWAY_D 1

#define UDP_PORT 4210

// ---- Safety / limits --------------------------------------------------------
// Stop if no velocity command arrives for this long (ms).
#define CMD_TIMEOUT_MS 300

// Operational limits for an arena shared with people. The library's own
// maxima (1.1 m/s, 2.12 rad/s) are far too fast for this.
#define MAX_LINEAR_SPEED  0.35f   // m/s, magnitude of (vx, vy)
#define MAX_ANGULAR_SPEED 1.50f   // rad/s

// Hard cap on any single wheel's linear speed. The library maps wheel speed
// to PWM as v * 235 / 1.1 + 20 without clamping, so anything above 1.1 m/s
// overflows the 8-bit PWM and wraps to a low, wrong value. Keep <= 1.1.
#define MAX_WHEEL_SPEED   1.10f   // m/s

// ---- Built-in IR sensors (module 1, MCP23017 pins 0,2,4,6,8,10) ----------
// 0 = report only (default until you have mapped which sensor faces where)
// 1 = slow down to IR_SLOW_SPEED while any sensor is triggered
#define IR_MODE 0
#define IR_ACTIVE_LOW 1           // pins are pulled up; a detection reads LOW
#define IR_SLOW_SPEED 0.05f       // m/s, used when IR_MODE == 1

// ---- Telemetry ----------------------------------------------------------
#define TELEMETRY_PERIOD_MS 100   // 10 Hz status packets back to the laptop
