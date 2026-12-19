---
name: adversarial-verification-gate
description: Used by @robotics-review before concluding any task: cross-domain contract alignment, edge-case race conditions, safety-stop latency verification.
---

# Adversarial Verification Gate Skill

## Scope
Applied by `@robotics-review` (read-only auditor) before any task concludes. Checks all modified files across `smorphi_sim/`, `multi_robot_platformio/`, `hamap/`, and `.kilo/`.

## Cross-Domain Contract Alignment (Mandatory)
| Contract | Check |
|----------|-------|
| Sim message fields ↔ Pi perception outputs | JSONL control step fields match perception output fields (human_position, human_velocity, human_intent, lidar) |
| Pi perception outputs ↔ ESP32 serial/Wi-Fi packet structs | `/cmd_vel`, `/odom`, `/imu/data` field names/types match firmware structs byte-for-byte |
| Sim planner output ↔ ESP32 motion commands | A* waypoint sequence maps to motor PWM commands without data loss |

## Edge-Case Race Conditions (Mandatory)
| Race | Check |
|------|-------|
| Help request during recovery | Robot in no-path recovery when HUMAN_HELP assigned — does preemption work? |
| Watchdog during comms recovery | Comm resume after dead-man cutoff — motors re-enabled safely? |
| Dual-robot same target | Two robots assigned same work spot — collision avoidance active? |
| Control loop overrun | 0.1 s control period exceeded — what degrades gracefully? |

## Safety-Stop Latency (MANDATORY)
| Path | Max Latency | Verification |
|------|-------------|--------------|
| `/cmd_vel` loss → motors stop | ≤ 200 ms | Watchdog task at 50 ms check interval |
| `/human/pose` loss → robot stop | ≤ 500 ms | Pi-side watchdog triggers stop |
| Obstacle detection → speed reduction | ≤ 1 control period (0.1 s) | Narrow aisle detection in planner |

## Deliverables Checklist
- [ ] Cross-domain contracts aligned byte-for-byte
- [ ] Edge-case race conditions identified and addressed
- [ ] Safety-stop latency within bounds (200 ms / 500 ms / 0.1 s)
- [ ] CRITICAL/MAJOR findings fixed before task conclusion
- [ ] All findings documented with severity and fix

## Output Format
```
AUDIT: <file>
- FINDING: <issue>
- SEVERITY: CRITICAL|MAJOR|MINOR
- FIX: <specific change>
```
