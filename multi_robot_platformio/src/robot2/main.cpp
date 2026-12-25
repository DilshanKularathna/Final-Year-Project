#include <Arduino.h>
#include <RobotComms.h>    // reuse shared comms module
#include <RobotOTA.h>      // reuse shared OTA module
#include "ota_config.h"

RobotComms comms("robot2");
RobotOTA ota;

static constexpr unsigned long STATUS_INTERVAL_MS = 1000UL;
static unsigned long lastStatusMs = 0;

void stopAllMotors() {
  // TODO: stop robot2 motors before OTA flashing begins
}

void setup() {
  Serial.begin(115200);
  // e.g. TFT/display setup specific to this robot goes here
  ota.begin("robot2", WIFI_SSID, WIFI_PASSWORD, OTA_PASSWORD, stopAllMotors);
}

void loop() {
  ota.handle();

  if (ota.isUpdating()) {
    return;
  }

  const unsigned long now = millis();
  if (now - lastStatusMs >= STATUS_INTERVAL_MS) {
    lastStatusMs = now;
    String msg = comms.buildStatusMessage(9.87, 6.54);
    Serial.println(msg);
  }
}
