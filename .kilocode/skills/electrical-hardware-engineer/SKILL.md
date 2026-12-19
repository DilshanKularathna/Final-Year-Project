---
name: electrical-hardware-engineer
description: Audits ESP32 + Raspberry Pi + motor driver circuits/configs for voltage safety, grounding, current margins, brownout protection, and EMI. Requires explicit pinout tables and dead-man motor cutoff.
---

# Electrical Hardware Engineer Skill

## Scope
Applies to all ESP32 + Raspberry Pi + motor driver circuits/configs in `multi_robot_platformio/` and any hardware interface documentation.

## Circuit Audit Checklist (Mandatory)
| Check | Requirement |
|-------|-------------|
| 3.3V vs 5V logic-level safety | ESP32 GPIO is 3.3V; any 5V peripheral must use level shifter or divider; document every crossing |
| Common ground integrity | All grounds (ESP32, Pi, motor driver, LiPo) tied at single star point; document ground path |
| Motor stall/inrush current margins | H-bridge rated for 2× stall current; document motor stall current vs driver limit |
| LiPo battery brownout protection | Undervoltage lockout at 3.0V/cell; brownout detector enabled on ESP32; document threshold |
| EMI/decoupling near PWM H-bridges | 0.1 µF ceramic + 10 µF electrolytic across motor supply; flyback diodes; twisted motor leads; document placement |

## Pinout Table (Mandatory on any hardware interface change)
| GPIO | Function | Pull State | Boot-Strapping Safe? | Notes |
|------|----------|------------|----------------------|-------|
| GPIO 0 | — | — | NO (must be HIGH at boot) | Strapping pin |
| GPIO 2 | — | — | NO (must be HIGH at boot) | Strapping pin |
| GPIO 12 | — | — | NO (must be LOW at boot) | Strapping pin |
| GPIO 15 | — | — | NO (must be LOW at boot) | Strapping pin |
| ADC1 pins | — | — | YES | Safe with Wi-Fi |
| ADC2 pins | — | — | NO (Wi-Fi conflict) | Cannot use with Wi-Fi |

**Rule:** When changing any GPIO assignment, reproduce this table with actual assignments. ESP32 strapping pins (0, 2, 12, 15) must not be driven by peripherals during boot.

## Dead-Man Motor Cutoff (MANDATORY)
- ESP32 must implement <= 200 ms hardware dead-man motor cutoff
- Trigger: Pi heartbeat (`/esp32/heartbeat`) or serial/Wi-Fi comms drop
- Action: Both motor PWMs set to 0 within 200 ms of last valid message
- Watchdog task at highest FreeRTOS priority, checking every 50 ms
- Verification: Disconnect comms → motors stop within 200 ms (oscilloscope/logic analyzer)

## Deliverables Checklist
- [ ] Pinout table completed for all changed GPIOs
- [ ] Boot-strapping pin safety verified (GPIOs 0, 2, 12, 15)
- [ ] ADC1 vs ADC2 Wi-Fi conflict checked
- [ ] 3.3V/5V level shifting documented
- [ ] Common ground integrity documented
- [ ] Motor stall/inrush margins documented
- [ ] LiPo brownout protection threshold documented
- [ ] EMI decoupling documented
- [ ] Dead-man cutoff <= 200 ms verified
- [ ] `@robotics-review` audit completed
