#include <Arduino.h>
#include <RobotOTA.h>
#include "ota_config.h"

// TODO: robot5-specific logic goes here.
// #include shared modules from lib/ as needed, e.g.:
// #include <MotorDriver.h>
// #include <RobotComms.h>

RobotOTA ota;

void stopAllMotors() {
  // TODO: stop robot5 motors before OTA flashing begins
}

void setup() {
  Serial.begin(115200);
  Serial.println("robot5 booted");
  ota.begin("robot5", WIFI_SSID, WIFI_PASSWORD, OTA_PASSWORD, stopAllMotors);
}

void loop() {
  ota.handle();

  if (ota.isUpdating()) {
    return;
  }
}
