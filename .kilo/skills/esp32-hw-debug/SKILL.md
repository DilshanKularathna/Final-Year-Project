---
name: esp32-hw-debug
description: ESP32 motor control firmware: FreeRTOS tasks, 200 ms watchdog failsafe, ROS 2 micro-ROS bridge, and hardware-in-the-loop safety checks.
---

# ESP32 Hardware Debug Skill

## Scope
ESP32-S3 firmware for differential-drive motor control (2× DC motors + encoders), running FreeRTOS with micro-ROS bridge to ROS 2. Enforces 200 ms watchdog failsafe and deterministic timing.

## Hardware Interface
| Peripheral | GPIO | Notes |
|------------|------|-------|
| Motor L PWM | 18 | Left motor direction/speed |
| Motor R PWM | 19 | Right motor direction/speed |
| Encoder L A | 34 | Quadrature, interrupt |
| Encoder L B | 35 | Quadrature, interrupt |
| Encoder R A | 36 | Quadrature, interrupt |
| Encoder R B | 39 | Quadrature, interrupt |
| I2C (IMU) | 21/22 | MPU-6050 / ICM-20948 |
| UART (micro-ROS) | 1/3 | 921600 baud to Pi |

## FreeRTOS Task Structure
| Task | Priority | Period | Core | Watchdog |
|------|----------|--------|------|----------|
| `motor_control` | 5 (high) | 5 ms | 0 | ✓ |
| `encoder_read` | 4 | 2 ms | 0 | ✓ |
| `imu_read` | 3 | 10 ms | 1 | ✓ |
| `microros_agent` | 2 | event-driven | 1 | ✓ |
| `watchdog` | 6 (highest) | 50 ms | 0 | N/A |

**Stack sizes**: 4 KB minimum, 8 KB for `microros_agent`.

## 200 ms Watchdog Failsafe (MANDATORY)
```c
// watchdog.c
#define WATCHDOG_TIMEOUT_MS 200
static uint32_t last_cmd_vel_ms = 0;
static bool motors_enabled = false;

void watchdog_task(void *pv) {
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(50));
        uint32_t now = xTaskGetTickCount() * portTICK_PERIOD_MS;
        if (motors_enabled && (now - last_cmd_vel_ms > WATCHDOG_TIMEOUT_MS)) {
            // FAILSAFE: stop both motors immediately
            motor_set_pwm(0, 0);
            motor_set_pwm(1, 0);
            motors_enabled = false;
            ESP_LOGE("WDT", "cmd_vel timeout - motors STOPPED");
        }
    }
}

void cmd_vel_callback(const geometry_msgs__msg__Twist *msg) {
    last_cmd_vel_ms = xTaskGetTickCount() * portTICK_PERIOD_MS;
    if (!motors_enabled) { motors_enabled = true; }
    // convert twist → left/right PWM
}
```

**Test**: Disconnect micro-ROS → motors must stop within 200 ms (measured on oscilloscope/logic analyzer).

## micro-ROS Transport
- **Transport**: UART (921600 baud) or WiFi (UDP, if enabled)
- **Middleware**: `micro_ros_arduino` or `micro-ROS` ESP-IDF component
- **QoS**: `RELIABLE` for `/cmd_vel`, `BEST_EFFORT` for `/odom`, `/imu`
- **Heartbeat**: Publish `/esp32/heartbeat` (std_msgs/Bool) at 1 Hz

## ROS 2 Interface
| Topic | Type | Direction | Rate |
|-------|------|-----------|------|
| `/cmd_vel` | `geometry_msgs/Twist` | Sub | ≤ 50 Hz |
| `/odom` | `nav_msgs/Odometry` | Pub | 50 Hz |
| `/imu/data` | `sensor_msgs/Imu` | Pub | 100 Hz |
| `/joint_states` | `sensor_msgs/JointState` | Pub | 50 Hz |
| `/esp32/heartbeat` | `std_msgs/Bool` | Pub | 1 Hz |

## Safety Checks (CI Gate)
1. **Watchdog test**: `pytest test_watchdog.py` — disconnect transport, verify motors stop < 200 ms
2. **Timing test**: `pytest test_timing.py` — `motor_control` jitter < 1 ms over 60 s
3. **Encoder test**: Rotate wheel 1 rev → `joint_states` position ≈ 2π rad
4. **Current limit**: Motor driver current < 2 A continuous (configurable)

## Forbidden
- Do NOT disable watchdog for "testing" (use test fixture that feeds heartbeat)
- Do NOT use `delay()` or blocking calls in `motor_control` task
- Do NOT publish `/odom` without valid TF (`odom` → `base_link`)
- Do NOT hardcode PWM limits (load from NVS/launch params)