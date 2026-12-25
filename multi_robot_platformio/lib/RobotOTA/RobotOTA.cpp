#include "RobotOTA.h"

#include <ArduinoOTA.h>
#include <WiFi.h>

void RobotOTA::begin(const char* hostname,
                     const char* ssid,
                     const char* wifiPassword,
                     const char* otaPassword,
                     BeforeUpdateCallback onBeforeUpdate,
                     uint16_t port) {
  _hostname = hostname;
  _ssid = ssid;
  _wifiPassword = wifiPassword;
  _otaPassword = otaPassword;
  _onBeforeUpdate = onBeforeUpdate;
  _port = port;
  _otaStarted = false;
  _wasConnected = false;
  _updating = false;

  if (_hostname == nullptr || _hostname[0] == '\0' ||
      _ssid == nullptr || _ssid[0] == '\0') {
    _configured = false;
    Serial.println("[OTA] Disabled: copy include/ota_secrets.h.example to include/ota_secrets.h");
    return;
  }

  _configured = true;
  WiFi.mode(WIFI_STA);
  WiFi.setHostname(_hostname);
  WiFi.setAutoReconnect(true);
  WiFi.begin(_ssid, _wifiPassword != nullptr ? _wifiPassword : "");
  _lastConnectAttemptMs = millis();

  Serial.printf("[OTA] Connecting to Wi-Fi '%s' as '%s'...\n", _ssid, _hostname);
}

void RobotOTA::startOtaService() {
  ArduinoOTA.setHostname(_hostname);
  ArduinoOTA.setPort(_port);

  if (_otaPassword != nullptr && _otaPassword[0] != '\0') {
    ArduinoOTA.setPassword(_otaPassword);
  } else {
    Serial.println("[OTA] Warning: no OTA password configured");
  }

  ArduinoOTA.onStart([this]() {
    _updating = true;
    if (_onBeforeUpdate != nullptr) {
      _onBeforeUpdate();
    }
    const char* target = (ArduinoOTA.getCommand() == U_FLASH) ? "sketch" : "filesystem";
    Serial.printf("[OTA] Start updating %s\n", target);
  });

  ArduinoOTA.onEnd([this]() {
    _updating = false;
    Serial.println("\n[OTA] Update complete, rebooting...");
  });

  ArduinoOTA.onProgress([](unsigned int progress, unsigned int total) {
    if (total > 0) {
      Serial.printf("[OTA] Progress: %u%%\r", (progress * 100U) / total);
    }
  });

  ArduinoOTA.onError([this](ota_error_t error) {
    _updating = false;
    Serial.printf("\n[OTA] Error[%u]: ", static_cast<unsigned int>(error));
    switch (error) {
      case OTA_AUTH_ERROR:
        Serial.println("Auth Failed");
        break;
      case OTA_BEGIN_ERROR:
        Serial.println("Begin Failed");
        break;
      case OTA_CONNECT_ERROR:
        Serial.println("Connect Failed");
        break;
      case OTA_RECEIVE_ERROR:
        Serial.println("Receive Failed");
        break;
      case OTA_END_ERROR:
        Serial.println("End Failed");
        break;
      default:
        Serial.println("Unknown Error");
        break;
    }
  });

  ArduinoOTA.begin();
  _otaStarted = true;
  const IPAddress ip = WiFi.localIP();
  Serial.printf("[OTA] Ready at %s.local (%u.%u.%u.%u:%u)\n",
                _hostname,
                ip[0], ip[1], ip[2], ip[3],
                static_cast<unsigned int>(_port));
}

void RobotOTA::handle() {
  if (!_configured) {
    return;
  }

  const bool connected = (WiFi.status() == WL_CONNECTED);

  if (!connected) {
    if (_wasConnected) {
      _wasConnected = false;
      Serial.println("[OTA] Wi-Fi disconnected");
    }

    const unsigned long now = millis();
    if (now - _lastConnectAttemptMs >= RECONNECT_INTERVAL_MS) {
      _lastConnectAttemptMs = now;
      Serial.printf("[OTA] Retrying Wi-Fi '%s'...\n", _ssid);
      WiFi.disconnect();
      WiFi.begin(_ssid, _wifiPassword != nullptr ? _wifiPassword : "");
    }
    return;
  }

  if (!_wasConnected) {
    _wasConnected = true;
    const IPAddress ip = WiFi.localIP();
    Serial.printf("[OTA] Wi-Fi connected, IP: %u.%u.%u.%u\n",
                  ip[0], ip[1], ip[2], ip[3]);
  }

  if (!_otaStarted) {
    startOtaService();
  }

  ArduinoOTA.handle();
}

bool RobotOTA::isConnected() const {
  return _configured && (WiFi.status() == WL_CONNECTED);
}

bool RobotOTA::isUpdating() const {
  return _updating;
}
