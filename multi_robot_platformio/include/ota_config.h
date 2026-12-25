#pragma once

// Resolves Wi-Fi and OTA credentials from gitignored `include/ota_secrets.h`
// when present; otherwise defaults to empty strings so builds still succeed
// and RobotOTA disables itself at runtime.
#if __has_include("ota_secrets.h")
#include "ota_secrets.h"
#else
#define WIFI_SSID     ""
#define WIFI_PASSWORD ""
#define OTA_PASSWORD  ""
#endif
