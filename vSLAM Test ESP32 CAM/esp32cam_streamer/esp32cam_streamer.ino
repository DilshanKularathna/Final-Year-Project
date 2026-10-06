/*
 * ESP32-CAM (AI-Thinker) — Wireless Video Streamer + Serial Command Bridge
 * ---------------------------------------------------------------------
 * Role in the pipeline:
 *   1. Captures VGA JPEG frames and streams them over UDP to the host PC.
 *   2. Listens (non-blocking) on a second UDP port for steering command
 *      strings sent back by the PC.
 *   3. Forwards any received command immediately to the Smorphi master
 *      board over a hardware UART (Serial2) at 115200 baud.
 *
 * IMPORTANT WIRING NOTE (AI-Thinker ESP32-CAM GPIO scarcity):
 *   Most GPIOs on this module are already committed to the camera
 *   interface. Since this design does not use the microSD card slot,
 *   GPIO12/GPIO13 are free and used here for Serial2 (UART to Smorphi).
 *   GPIO12 is a strapping pin (must be LOW at boot to select 3.3V flash
 *   voltage) — it is safe as long as nothing pulls it HIGH during reset,
 *   but if you see boot issues, swap to GPIO14/GPIO15 instead and update
 *   RXD2_PIN / TXD2_PIN below.
 *
 * Board settings: AI-Thinker ESP32-CAM, Partition scheme: Huge APP (3MB),
 * PSRAM: Enabled.
 */

#include <WiFi.h>
#include <WiFiUdp.h>
#include "esp_camera.h"
#include "esp_wifi.h"

// ---------------- USER CONFIG ----------------
const char* WIFI_SSID     = "HONOR X7d 5G Dinindu";
const char* WIFI_PASSWORD = "20020730d";

// Host laptop (MSI Bravo 15) IP on the same LAN. CONFIRMED from your
// serial log that the ESP32 itself is on the 192.168.17.x subnet, so
// the laptop must be on that same subnet too — run `ipconfig` on the
// laptop and put its actual IPv4 address here.
IPAddress HOST_IP(192, 168, 17, 146);   // <-- REPLACE 100 with your laptop's real last octet
const uint16_t VIDEO_PORT = 50005;   // ESP32 -> PC   (JPEG frame chunks)
const uint16_t CMD_PORT   = 4211;   // PC   -> ESP32 (steering commands), bound on THIS device

// UART to Smorphi master board
#define RXD2_PIN 13
#define TXD2_PIN 12
#define SMORPHI_BAUD 115200

// UDP payload budget per chunk (stay comfortably under typical Wi-Fi/Ethernet
// MTU once IP/UDP headers are subtracted).
const size_t CHUNK_SIZE = 1400;

// How long to attempt a Wi-Fi reconnect before giving up for this pass
// and retrying again next loop iteration.
const unsigned long WIFI_RECONNECT_TIMEOUT_MS = 10000;

// ---------------- AI-Thinker CAMERA PIN MAP ----------------
#define PWDN_GPIO_NUM     32
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM      0
#define SIOD_GPIO_NUM     26
#define SIOC_GPIO_NUM     27
#define Y9_GPIO_NUM       35
#define Y8_GPIO_NUM       34
#define Y7_GPIO_NUM       39
#define Y6_GPIO_NUM       36
#define Y5_GPIO_NUM       21
#define Y4_GPIO_NUM       19
#define Y3_GPIO_NUM       18
#define Y2_GPIO_NUM        5
#define VSYNC_GPIO_NUM    25
#define HREF_GPIO_NUM     23
#define PCLK_GPIO_NUM     22

WiFiUDP videoUdp;   // outbound: JPEG frame chunks -> host
WiFiUDP cmdUdp;     // inbound: steering commands <- host

void setupWiFi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  Serial.print("Connecting to Wi-Fi");
  while (WiFi.status() != WL_CONNECTED) {
    delay(250);
    Serial.print(".");
  }
  Serial.println();
  Serial.print("Connected. ESP32-CAM IP: ");
  Serial.println(WiFi.localIP());

  // Disable Wi-Fi power-save (modem sleep) so the radio stays fully awake.
  // This is the single biggest lever against latency spikes/jitter on
  // ESP32 Wi-Fi — power-save mode can add tens to hundreds of ms of delay
  // while the radio wakes from its DTIM sleep cycle.
  esp_wifi_set_ps(WIFI_PS_NONE);
}

// FIX: previously, if Wi-Fi dropped mid-run, streamFrame()/pollCommands()
// would keep silently failing forever with no recovery path. This checks
// connection status every loop and re-associates if needed.
void ensureWiFiConnected() {
  if (WiFi.status() == WL_CONNECTED) return;

  Serial.println("Wi-Fi dropped — attempting reconnect...");
  WiFi.disconnect();
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long start = millis();
  while (WiFi.status() != WL_CONNECTED && millis() - start < WIFI_RECONNECT_TIMEOUT_MS) {
    delay(250);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("\nReconnected. IP: ");
    Serial.println(WiFi.localIP());
    esp_wifi_set_ps(WIFI_PS_NONE);   // re-apply after reassociation
  } else {
    Serial.println("\nReconnect attempt timed out — will retry next loop.");
  }
}

bool setupCamera() {
  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0 = Y2_GPIO_NUM;  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk  = XCLK_GPIO_NUM;
  config.pin_pclk  = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href  = HREF_GPIO_NUM;
  config.pin_sscb_sda = SIOD_GPIO_NUM;
  config.pin_sscb_scl = SIOC_GPIO_NUM;
  // NOTE: some newer esp32-camera driver versions renamed these fields to
  // pin_sccb_sda / pin_sccb_scl. If you get a compile error on these two
  // lines specifically, rename sscb -> sccb and it should build.
  config.pin_pwdn  = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  // VGA @ JPEG quality 12, per spec. Lower quality number = higher visual
  // quality / larger file; 12 is a good latency/quality tradeoff at 20fps.
  config.frame_size   = FRAMESIZE_VGA;   // 640x480
  config.jpeg_quality = 12;

  if (psramFound()) {
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.fb_count = 2;               // double-buffer smooths out jitter
    config.grab_mode = CAMERA_GRAB_LATEST;
  } else {
    config.fb_location = CAMERA_FB_IN_DRAM;
    config.fb_count = 1;
    config.grab_mode = CAMERA_GRAB_WHEN_EMPTY;
  }
  // NOTE: fb_location / grab_mode require a reasonably current
  // esp32-camera driver bundled with your ESP32 Arduino core. If your
  // installed core predates these fields, remove them and keep fb_count.

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("Camera init failed: 0x%x\n", err);
    return false;
  }
  return true;
}

// Send one JPEG frame as: "START" marker, N raw chunks, "END" marker.
// The PC side reassembles chunks between START/END; because this rides
// over UDP there is no delivery guarantee, so the receiver must be able
// to discard a partial frame and resync on the next START.
void streamFrame(camera_fb_t* fb) {
  videoUdp.beginPacket(HOST_IP, VIDEO_PORT);
  videoUdp.print("START");
  videoUdp.endPacket();

  size_t offset = 0;
  while (offset < fb->len) {
    size_t len = min(CHUNK_SIZE, fb->len - offset);
    videoUdp.beginPacket(HOST_IP, VIDEO_PORT);
    videoUdp.write(fb->buf + offset, len);
    if (videoUdp.endPacket() == 0) {
      // TX queue was full — this chunk was dropped; brief backoff
      // before retrying gives the Wi-Fi driver time to drain.
      delayMicroseconds(500);
      continue;   // retry this same chunk instead of silently losing it
    }
    offset += len;
    delayMicroseconds(300);  // small pacing gap between chunks
  }

  videoUdp.beginPacket(HOST_IP, VIDEO_PORT);
  videoUdp.print("END");
  videoUdp.endPacket();
}

// Non-blocking poll of the command socket. Any datagram received here is
// treated as a full command token (e.g. "FORWARD") and immediately
// relayed down the UART to the Smorphi board.
void pollCommands() {
  int packetSize = cmdUdp.parsePacket();
  if (packetSize <= 0) return;   // nothing waiting — return immediately

  char buf[64];
  int len = cmdUdp.read(buf, sizeof(buf) - 1);
  if (len <= 0) return;
  buf[len] = '\0';

  // Trim any stray CR/LF the sender may have included.
  while (len > 0 && (buf[len - 1] == '\n' || buf[len - 1] == '\r')) {
    buf[--len] = '\0';
  }
  if (len == 0) return;

  Serial.printf("Command RX: %s -> forwarding to Smorphi\n", buf);
  Serial2.println(buf);   // Smorphi controller reads this line-terminated token
}

void setup() {
  Serial.begin(115200);
  Serial2.begin(SMORPHI_BAUD, SERIAL_8N1, RXD2_PIN, TXD2_PIN);

  setupWiFi();
  if (!setupCamera()) {
    Serial.println("Halting: camera init failure.");
    while (true) delay(1000);
  }

  cmdUdp.begin(CMD_PORT);   // bind local port to receive commands from host
  Serial.printf("Listening for commands on UDP:%u\n", CMD_PORT);
  Serial.printf("Streaming video to %s:%u\n", HOST_IP.toString().c_str(), VIDEO_PORT);
}

void loop() {
  ensureWiFiConnected();

  if (WiFi.status() == WL_CONNECTED) {
    camera_fb_t* fb = esp_camera_fb_get();
    if (fb) {
      streamFrame(fb);
      esp_camera_fb_return(fb);
    }
    pollCommands();
  }

  // ~20 FPS target. Frame capture + UDP send already consumes most of
  // this budget; a small delay just prevents a runaway tight loop.
  delay(10);
}