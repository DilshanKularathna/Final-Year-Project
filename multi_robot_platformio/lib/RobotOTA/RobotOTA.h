#pragma once

#include <Arduino.h>

class RobotOTA {
  public:
    using BeforeUpdateCallback = void (*)();

    RobotOTA() = default;

    // Non-blocking initialization. Call once from setup().
    // `onBeforeUpdate` is invoked inside ArduinoOTA.onStart() before flash
    // writes begin — use it to stop all motors immediately.
    void begin(const char* hostname,
               const char* ssid,
               const char* wifiPassword,
               const char* otaPassword,
               BeforeUpdateCallback onBeforeUpdate = nullptr,
               uint16_t port = 3232);

    // Call frequently from loop() without long delay() calls.
    void handle();

    bool isConnected() const;
    bool isUpdating() const;

  private:
    void startOtaService();

    const char* _hostname = nullptr;
    const char* _ssid = nullptr;
    const char* _wifiPassword = nullptr;
    const char* _otaPassword = nullptr;
    BeforeUpdateCallback _onBeforeUpdate = nullptr;
    uint16_t _port = 3232;

    bool _configured = false;
    bool _otaStarted = false;
    bool _wasConnected = false;
    volatile bool _updating = false;
    unsigned long _lastConnectAttemptMs = 0;

    static constexpr unsigned long RECONNECT_INTERVAL_MS = 10000UL;
};
