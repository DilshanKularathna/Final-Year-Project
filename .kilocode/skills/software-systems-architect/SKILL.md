---
name: software-systems-architect
description: Enforces clean subsystem boundaries, typed message schemas, unit test coverage, and anti-pattern bans across smorphi_sim/, hamap/, and multi_robot_platformio/.
---

# Software Systems Architect Skill

## Scope
Applies to all Python/C++/ firmware code spanning `smorphi_sim/`, `hamap/`, and `multi_robot_platformio/`.

## Subsystem Separation (Mandatory)
Each subsystem must expose a typed message schema for cross-boundary communication:
- `smorphi_sim/` — JSONL control logs + `allocator_results.csv` schema (fixed columns: allocator, scenario, seed, simulated_seconds, help_requests_made, help_requests_completed, help_requests_unanswered, mean_help_wait_seconds, deliveries_completed, robot_seconds_within_1_2m, max_robots_within_1_2m, log_file)
- `hamap/` — Python dataclass interfaces (PoseProvider, DetectionSource, MapClient, Controller in `hamap/core/interfaces.py`)
- `multi_robot_platformio/` — PlatformIO ESP32 firmware, serial/Wi-Fi micro-ROS transport; packet structs must match sim/Perception fields byte-for-byte where contracts exist

**Rule:** No subsystem may import implementation details of another. Communication crosses boundaries only through agreed schemas.

## Unit Test Requirements (Mandatory before finishing)
- `pytest` for all multi-robot coordination logic (scheduler dispatch, task preemption, help request handling)
- `pytest` for all path-planning logic (A* grid, clearance zones, recovery targets, no-path handling)
- `pytest` for all perception logic (noise models, intent labels, rangefinder reads, lidar narrow-aisle detection)
- Zero test skips allowed for changed code paths

## Anti-Pattern Bans (Zero Tolerance)
| Ban | Description |
|-----|-------------|
| Silent exception swallowing | No bare `except:` or `except Exception: pass` without logging |
| Hardcoded magic paths | No absolute paths like `C:/Users/...` in source; use `Path(__file__).resolve().parent` or env vars |
| Blocking I/O in control loops | No `time.sleep()`, serial blocking reads, or synchronous file writes inside the 0.1 s control loop |
| `eval()` / `exec()` | Prohibited in all Python code |

## Deliverables Checklist
- [ ] Typed schema documented for each cross-subsystem boundary
- [ ] Unit tests written and passing (`pytest` exit code 0)
- [ ] No banned anti-patterns in changed files
- [ ] `@robotics-review` audit completed
