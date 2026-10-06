/*
 * Smorphi Single — Master Board Motion Controller
 * ------------------------------------------------
 * Reads newline-terminated command tokens from the ESP32-CAM over a
 * hardware UART, and drives the 4-wheel Mecanum base (via the onboard
 * TB6612FNG driver, through the Smorphi_single library's kinematics)
 * accordingly.
 *
 * Wiring: ESP32-CAM TX2 (GPIO12) -> Smorphi board RX ;
 *         ESP32-CAM RX2 (GPIO13) -> Smorphi board TX ;
 *         Common GND between both boards.
 *
 * NOTE: This assumes the Smorphi board exposes a hardware Serial1 for
 * this link — adjust ESP_LINK to Serial2 / SoftwareSerial as appropriate
 * for your specific Smorphi board revision (check its pinout diagram).
 */

#include <smorphi_single.h>

Smorphi_single my_robot;

#define ESP_LINK_BAUD 115200
#define ESP_LINK Serial1     // change if your board wires the ESP32-CAM elsewhere

// Per smorphi_single.h, Move*() takes a raw PWM value, clamped internally
// to [sm_pwm_lower_limit, sm_pwm_upper_limit] = [20, 255] — NOT a 0-100
// percentage. 110 mirrors the DRIVE_SPEED used in your working MQTT sketch;
// tune within 20-255 for your robot's actual desired speed.
const int DRIVE_PWM = 110;

// FIX: previously there was no protection against a lost wireless link.
// If the ESP32-CAM stops forwarding commands (Wi-Fi drop, laptop crash,
// etc.) while the robot is mid-move, it would otherwise keep driving
// indefinitely. This auto-stops if no command arrives within the window.
const unsigned long COMMAND_TIMEOUT_MS = 2000;
unsigned long lastCommandMillis = 0;
bool isStopped = true;

String inputBuffer = "";     // accumulates one line at a time, non-blocking

void setup() {
  Serial.begin(115200);          // USB debug console
  ESP_LINK.begin(ESP_LINK_BAUD);

  my_robot.BeginSmorphi_single();
  my_robot.stopSmorphi_single();     // ensure motors are idle at boot

  inputBuffer.reserve(32);
  lastCommandMillis = millis();
  Serial.println("Smorphi controller ready, waiting for commands...");
}

void executeCommand(const String& cmd) {
  if (cmd == "FORWARD") {
    my_robot.MoveForward(DRIVE_PWM);
  } else if (cmd == "BACKWARD") {
    my_robot.MoveBackward(DRIVE_PWM);
  } else if (cmd == "LEFT") {
    my_robot.MoveLeft(DRIVE_PWM);            // omni-directional strafe left
  } else if (cmd == "RIGHT") {
    my_robot.MoveRight(DRIVE_PWM);           // omni-directional strafe right
  } else if (cmd == "TURN_LEFT") {
    my_robot.CenterPivotLeft(DRIVE_PWM);     // in-place rotate left
  } else if (cmd == "TURN_RIGHT") {
    my_robot.CenterPivotRight(DRIVE_PWM);    // in-place rotate right
  } else if (cmd == "STOP") {
    my_robot.stopSmorphi_single();
  } else {
    Serial.print("Unrecognized command: ");
    Serial.println(cmd);
    return;
  }

  // Track link health for the failsafe below.
  lastCommandMillis = millis();
  isStopped = (cmd == "STOP");

  Serial.print("Executed: ");
  Serial.println(cmd);
}

void loop() {
  // Non-blocking read: pull whatever bytes are waiting, one pass per loop,
  // and only act once a full line (terminated by '\n') has arrived.
  while (ESP_LINK.available() > 0) {
    char c = ESP_LINK.read();
    if (c == '\n') {
      inputBuffer.trim();          // drop any trailing '\r'
      if (inputBuffer.length() > 0) {
        executeCommand(inputBuffer);
      }
      inputBuffer = "";
    } else {
      inputBuffer += c;
      // Safety valve: never let a malformed/unterminated stream grow
      // the buffer unbounded.
      if (inputBuffer.length() > 32) {
        inputBuffer = "";
      }
    }
  }

  // Dead-man's switch: if we're mid-move and haven't heard anything for
  // COMMAND_TIMEOUT_MS, assume the link is lost and stop rather than
  // drive blind.
  if (!isStopped && (millis() - lastCommandMillis > COMMAND_TIMEOUT_MS)) {
    Serial.println("No command received recently — failsafe STOP");
    my_robot.stopSmorphi_single();
    isStopped = true;
  }
}