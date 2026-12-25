#include <Arduino.h>
#include <MotorDriver.h>   // from lib/MotorDriver — shared across robots
#include <RobotComms.h>    // from lib/RobotComms — shared across robots
#include <RobotOTA.h>      // from lib/RobotOTA — shared across robots
#include "ota_config.h"

MotorDriver leftMotor(25, 26);
RobotComms comms("robot1");
RobotOTA ota;

static constexpr unsigned long STATUS_INTERVAL_MS = 1000UL;
static unsigned long lastStatusMs = 0;

void stopAllMotors() {
  leftMotor.setSpeed(0);
}

void setup() {
  Serial.begin(115200);
  leftMotor.begin();
  ota.begin("robot1", WIFI_SSID, WIFI_PASSWORD, OTA_PASSWORD, stopAllMotors);
}

void loop() {
  ota.handle();

  if (ota.isUpdating()) {
    return;
  }

  leftMotor.setSpeed(150);

  const unsigned long now = millis();
  if (now - lastStatusMs >= STATUS_INTERVAL_MS) {
    lastStatusMs = now;
    String msg = comms.buildStatusMessage(1.23, 4.56);
    Serial.println(msg);
  }
}
