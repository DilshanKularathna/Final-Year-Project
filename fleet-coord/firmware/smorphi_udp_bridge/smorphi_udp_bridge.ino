// Smorphi single — Wi-Fi UDP velocity bridge
//
// Receives body-frame velocity commands from the laptop over UDP and drives
// the robot through the vendor smorphi_single library's Move() function.
// The vendor library is used unmodified.
//
// Protocol (ASCII, one command per UDP packet, port UDP_PORT):
//   Laptop -> robot
//     V <seq> <vx> <vy> <w>   velocity, robot body frame
//                             vx forward (m/s), vy left (m/s), w CCW (rad/s)
//                             these sign conventions match the library:
//                             MoveLeft = +vy, CenterPivotLeft = +w
//     S                       stop now (next V command resumes motion)
//     E                       latched emergency stop (ignores V until R)
//     R                       release the latched emergency stop
//     P <n>                   ping; robot replies "A <id> <n>" immediately
//                             (for measuring network round-trip time)
//   Robot -> laptop (sent to whoever sent the last valid command)
//     T <id> <ack_seq> <ir_bits> <flags> <rssi> <uptime_ms> <vx> <vy> <w>
//       ack_seq : last accepted command sequence number (for round-trip time)
//       ir_bits : bit i set = IR sensor i triggered (pins 0,2,4,6,8,10)
//       flags   : bit0 watchdog stop, bit1 e-stop latched,
//                 bit2 last command was clamped, bit3 IR slow-down active
//       vx vy w : velocity actually applied after clamping
//
// Safety behaviour, all local to the robot (works even if the laptop crashes):
//   - stops if no command for CMD_TIMEOUT_MS
//   - stops if Wi-Fi drops, then reconnects
//   - clamps speed and desaturates wheels so PWM can never overflow
//
// First test with the robot on a stand, wheels off the ground.

#include <WiFi.h>
#include <WiFiUdp.h>
#include <ArduinoOTA.h>
#include <smorphi_single.h>

#include "config.h"

Smorphi_single robot;
WiFiUDP udp;

// Mecanum geometry from the library: wheel offsets l_x + l_y (metres).
// For mecanum wheels the fastest wheel turns at |vx| + |vy| + (lx+ly)|w|.
static const float L_SUM = 0.05925f + 0.035f;

static const int IR_PINS[6] = {0, 2, 4, 6, 8, 10};

// ---- State --------------------------------------------------------------
uint32_t lastCmdMs = 0;
uint32_t lastSeq = 0;
bool haveSeq = false;          // false until a command stream starts
bool motorsActive = false;
bool estopLatched = false;
bool watchdogStopped = true;
bool lastClamped = false;
bool irSlowActive = false;
uint8_t irBits = 0;

float appliedVx = 0, appliedVy = 0, appliedW = 0;
float requestedVx = 0, requestedVy = 0, requestedW = 0;

IPAddress pcIp;
uint16_t pcPort = 0;

uint32_t lastTelemMs = 0;
bool wasConnected = false;
bool otaStarted = false;
uint32_t lastStatusPrintMs = 0;
uint32_t lastIrMs = 0;
uint32_t lastWifiTryMs = 0;

char rxBuf[96];

void stopMotors();

// ---- OTA -----------------------------------------------------------------
void startOtaService() {
  if (otaStarted) return;

#ifndef OTA_PASSWORD
  Serial.println("OTA disabled: define OTA_PASSWORD in config.h and flash over USB");
  return;
#else
  char hostname[24];
  snprintf(hostname, sizeof(hostname), "smorphi-%d", ROBOT_ID);
  ArduinoOTA.setHostname(hostname);
  ArduinoOTA.setPassword(OTA_PASSWORD);

  ArduinoOTA.onStart([]() {
    // Keep the chassis stationary while flash is being written.
    stopMotors();
    requestedVx = requestedVy = requestedW = 0;
    watchdogStopped = true;
    Serial.println("OTA update started; motors stopped");
  });
  ArduinoOTA.onEnd([]() {
    Serial.println("OTA update complete; rebooting");
  });
  ArduinoOTA.onError([](ota_error_t error) {
    Serial.printf("OTA error: %u\n", static_cast<unsigned int>(error));
    stopMotors();
  });

  ArduinoOTA.begin();
  otaStarted = true;
  Serial.printf("OTA ready at %s.local\n", hostname);
#endif
}

void stopOtaService() {
  if (!otaStarted) return;
  ArduinoOTA.end();
  otaStarted = false;
}

// ---- Motion -------------------------------------------------------------
void stopMotors() {
  robot.stopSmorphi_single();
  motorsActive = false;
  appliedVx = appliedVy = appliedW = 0;
}

// Clamp, desaturate, then drive. Returns true if anything was clamped.
bool applyVelocity(float vx, float vy, float w) {
  bool clamped = false;

  // Tiny values -> exactly zero. The library only sets a wheel direction for
  // |v| > 0.001, so near-zero values can otherwise run a wheel the wrong way.
  if (fabsf(vx) < 0.002f) vx = 0;
  if (fabsf(vy) < 0.002f) vy = 0;
  if (fabsf(w) < 0.005f) w = 0;

  float limit = MAX_LINEAR_SPEED;
  if (IR_MODE == 1 && irBits != 0) {
    limit = IR_SLOW_SPEED;
    irSlowActive = true;
  } else {
    irSlowActive = false;
  }

  float lin = sqrtf(vx * vx + vy * vy);
  if (lin > limit) {
    float s = limit / lin;
    vx *= s;
    vy *= s;
    clamped = true;
  }
  if (w > MAX_ANGULAR_SPEED) { w = MAX_ANGULAR_SPEED; clamped = true; }
  if (w < -MAX_ANGULAR_SPEED) { w = -MAX_ANGULAR_SPEED; clamped = true; }

  // Wheel desaturation: scale everything together so direction is kept.
  float wheelMax = fabsf(vx) + fabsf(vy) + L_SUM * fabsf(w);
  if (wheelMax > MAX_WHEEL_SPEED) {
    float s = MAX_WHEEL_SPEED / wheelMax;
    vx *= s;
    vy *= s;
    w *= s;
    clamped = true;
  }

  if (vx == 0 && vy == 0 && w == 0) {
    stopMotors();
  } else {
    robot.Move(vx, vy, w, 0, 0, 0, 0, 0, 0, 0);
    motorsActive = true;
    appliedVx = vx;
    appliedVy = vy;
    appliedW = w;
  }
  return clamped;
}

// ---- Sensors --------------------------------------------------------------
void readIr() {
  uint8_t bits = 0;
  for (int i = 0; i < 6; i++) {
    int v = robot.module1_sensor_status(IR_PINS[i]);
    bool hit = IR_ACTIVE_LOW ? (v == LOW) : (v == HIGH);
    if (hit) bits |= (1 << i);
  }
  irBits = bits;
}

// ---- Networking -----------------------------------------------------------
void connectWifi() {
  WiFi.mode(WIFI_STA);
  // Modem sleep adds 100+ ms of latency on incoming packets. Turn it off.
  WiFi.setSleep(false);
#if USE_STATIC_IP
  IPAddress ip(NET_A, NET_B, NET_C, 100 + ROBOT_ID);
  IPAddress gw(NET_A, NET_B, NET_C, GATEWAY_D);
  IPAddress mask(255, 255, 255, 0);
  WiFi.config(ip, gw, mask);
#endif
  WiFi.begin(WIFI_SSID, WIFI_PASS);
}

const char *wifiStatusName(int st) {
  switch (st) {
    case WL_IDLE_STATUS:     return "idle (still trying)";
    case WL_NO_SSID_AVAIL:   return "network not found (check SSID; ESP32 only sees 2.4 GHz)";
    case WL_CONNECTED:       return "connected";
    case WL_CONNECT_FAILED:  return "connect failed (check password)";
    case WL_CONNECTION_LOST: return "connection lost";
    case WL_DISCONNECTED:    return "disconnected (still trying, or wrong password)";
    default:                 return "unknown";
  }
}

void printWifiConnected() {
  Serial.printf("WiFi CONNECTED to \"%s\". Robot IP %s, gateway %s, RSSI %d dBm\n",
                WiFi.SSID().c_str(), WiFi.localIP().toString().c_str(),
                WiFi.gatewayIP().toString().c_str(), (int)WiFi.RSSI());
  Serial.println("  The laptop's IPv4 address (ipconfig) must share the first three numbers.");
}

void sendTelemetry() {
  if (pcPort == 0) return;
  uint8_t flags = 0;
  if (watchdogStopped) flags |= 1;
  if (estopLatched) flags |= 2;
  if (lastClamped) flags |= 4;
  if (irSlowActive) flags |= 8;

  char out[128];
  int n = snprintf(out, sizeof(out), "T %d %lu %u %u %d %lu %.3f %.3f %.3f\n",
                   ROBOT_ID, (unsigned long)lastSeq, irBits, flags,
                   (int)WiFi.RSSI(), (unsigned long)millis(),
                   appliedVx, appliedVy, appliedW);
  udp.beginPacket(pcIp, pcPort);
  udp.write((const uint8_t *)out, n);
  udp.endPacket();
}

void handlePacket(int len) {
  if (len <= 0) return;
  int n = udp.read(rxBuf, sizeof(rxBuf) - 1);
  if (n <= 0) return;
  rxBuf[n] = '\0';

  if (!(udp.remoteIP() == pcIp) || udp.remotePort() != pcPort) {
    Serial.printf("Packets arriving from %s:%u (laptop reaches the robot)\n",
                  udp.remoteIP().toString().c_str(), udp.remotePort());
  }
  pcIp = udp.remoteIP();
  pcPort = udp.remotePort();

  switch (rxBuf[0]) {
    case 'V': {
      unsigned long seq;
      float vx, vy, w;
      if (sscanf(rxBuf, "V %lu %f %f %f", &seq, &vx, &vy, &w) != 4) return;
      // Drop old or duplicated packets (UDP can reorder). Wrap-safe compare.
      if (haveSeq && (int32_t)(seq - lastSeq) <= 0) return;
      lastSeq = seq;
      haveSeq = true;
      lastCmdMs = millis();
      watchdogStopped = false;
      requestedVx = vx;
      requestedVy = vy;
      requestedW = w;
      if (estopLatched) return;      // keep the link alive, but don't move
      lastClamped = applyVelocity(vx, vy, w);
      break;
    }
    case 'S':
      stopMotors();
      requestedVx = requestedVy = requestedW = 0;
      break;
    case 'E':
      estopLatched = true;
      stopMotors();
      break;
    case 'R':
      estopLatched = false;
      break;
    case 'P': {
      unsigned long n;
      if (sscanf(rxBuf, "P %lu", &n) != 1) return;
      char out[32];
      int m = snprintf(out, sizeof(out), "A %d %lu\n", ROBOT_ID, n);
      udp.beginPacket(pcIp, pcPort);
      udp.write((const uint8_t *)out, m);
      udp.endPacket();
      break;
    }
    default:
      break;
  }
}

// ---- Arduino entry points ---------------------------------------------------
void setup() {
  Serial.begin(115200);
  robot.BeginSmorphi_single();
  stopMotors();

  connectWifi();
  uint32_t t0 = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - t0 < 10000) {
    delay(200);
  }
  udp.begin(UDP_PORT);

  Serial.printf("Smorphi %d firmware running, UDP port %d\n", ROBOT_ID, UDP_PORT);
  if (WiFi.status() == WL_CONNECTED) {
    printWifiConnected();
    wasConnected = true;
    startOtaService();
  } else {
    Serial.printf("WiFi NOT connected to \"%s\": %s. Will keep retrying.\n",
                  WIFI_SSID, wifiStatusName(WiFi.status()));
  }
}

void loop() {
  uint32_t now = millis();

  // Wi-Fi lost: stop, report, retry every 10 s.
  if (WiFi.status() != WL_CONNECTED) {
    if (motorsActive) stopMotors();
    watchdogStopped = true;
    haveSeq = false;
    if (wasConnected) {
      stopOtaService();
      Serial.println("WiFi LOST: robot stopped, reconnecting");
      wasConnected = false;
    }
    if (now - lastStatusPrintMs > 5000) {
      lastStatusPrintMs = now;
      Serial.printf("WiFi not connected: %s\n", wifiStatusName(WiFi.status()));
    }
    // Joining a network can take several seconds; don't restart the
    // attempt too often or it never finishes.
    if (now - lastWifiTryMs > 10000) {
      lastWifiTryMs = now;
      WiFi.disconnect();
      connectWifi();
    }
    delay(5);
    return;
  }
  if (!wasConnected) {
    printWifiConnected();
    startOtaService();
    wasConnected = true;
  }

  ArduinoOTA.handle();

  // Drain all waiting packets so we always act on the newest command.
  int len;
  while ((len = udp.parsePacket()) > 0) {
    handlePacket(len);
  }

  // Command watchdog.
  if (!watchdogStopped && now - lastCmdMs > CMD_TIMEOUT_MS) {
    stopMotors();
    watchdogStopped = true;
    haveSeq = false;   // accept a fresh sequence if the laptop restarts
  }

  // IR sensors at 20 Hz. In slow-down mode, re-apply the last command when
  // the sensor state changes so the new limit takes effect immediately.
  if (now - lastIrMs >= 50) {
    lastIrMs = now;
    uint8_t before = irBits;
    readIr();
    if (IR_MODE == 1 && irBits != before && motorsActive && !estopLatched) {
      lastClamped = applyVelocity(requestedVx, requestedVy, requestedW);
    }
  }

  if (now - lastTelemMs >= TELEMETRY_PERIOD_MS) {
    lastTelemMs = now;
    sendTelemetry();
  }

  delay(1);
}
