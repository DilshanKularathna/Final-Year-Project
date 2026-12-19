---
name: embedded-firmware-rtos
description: Targets PlatformIO (multi_robot_platformio/): zero dynamic allocation in FreeRTOS loops/ISRs, volatile+critical sections for ISR-shared state, explicit stack sizes and core pinning, non-blocking state machines, mandatory pio run/pio test verification gate.
---

# Embedded Firmware RTOS Skill

## Scope
Applies to all ESP32 firmware under `multi_robot_platformio/src/`.

## FreeRTOS Rules (Mandatory)
| Rule | Requirement |
|------|-------------|
| Zero `malloc`/`new`/`String` | Inside FreeRTOS loops or ISRs; pre-allocate all buffers at init |
| `volatile` + critical sections | ISR-shared state must be `volatile` and protected by `portENTER_CRITICAL_ISR`/`portEXIT_CRITICAL_ISR` or `std::atomic` |
| Explicit task stack sizes | Every `xTaskCreate`/`xTaskCreatePinnedToCore` specifies stack size (min 4 KB, 8 KB for microros_agent) |
| Core pinning | `PRO_CPU` (core 0) vs `APP_CPU` (core 1) explicitly chosen per task |
| Non-blocking state machines | No `delay()`, `vTaskDelay()` in control loops; use timestamp-based state transitions |

## Verification Gate (MANDATORY)
Before completing any firmware change:
1. Run `pio run` — confirm 0 errors, 0 warnings
2. Run `pio test` (if present) — confirm all tests pass
3. Fix any warnings before proceeding

## Task Configuration Reference
| Task | Priority | Period | Core | Stack | Watchdog |
|------|----------|--------|------|-------|----------|
| motor_control | 5 (high) | 5 ms | PRO_CPU | 4 KB | ✓ |
| encoder_read | 4 | 2 ms | PRO_CPU | 4 KB | ✓ |
| imu_read | 3 | 10 ms | APP_CPU | 4 KB | ✓ |
| microros_agent | 2 | event | APP_CPU | 8 KB | ✓ |
| watchdog | 6 (highest) | 50 ms | PRO_CPU | 4 KB | N/A |

## Deliverables Checklist
- [ ] No `malloc`/`new`/`String` in FreeRTOS loops or ISRs
- [ ] All ISR-shared state is `volatile` + protected
- [ ] All tasks have explicit stack sizes
- [ ] All tasks have explicit core pinning
- [ ] All control loops use non-blocking state machines
- [ ] `pio run` completes with 0 errors/warnings
- [ ] `pio test` passes (if present)
- [ ] `@robotics-review` audit completed
