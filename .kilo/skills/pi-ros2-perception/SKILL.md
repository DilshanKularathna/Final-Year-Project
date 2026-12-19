---
name: pi-ros2-perception
description: ROS 2 perception stack for Raspberry Pi: camera/LiDAR fusion, TF frames, QoS profiles, and sim-to-real handoff checks.
---

# Pi ROS 2 Perception Skill

## Scope
ROS 2 (Humble/Iron) perception nodes running on Raspberry Pi 4/5: camera detection, LiDAR filtering, TF management, and sim-to-real validation against MuJoCo `smorphi_sim/`.

## Frame Conventions (REP-103 / REP-105)
| Frame | Parent | Description |
|-------|--------|-------------|
| `map` | — | World origin (warehouse center, z-up) |
| `odom` | `map` | Fused odometry (wheel + IMU) |
| `base_link` | `odom` | Robot chassis center |
| `camera_link` | `base_link` | RGB-D camera optical frame (z-forward, x-right, y-down) |
| `lidar_link` | `base_link` | 2D LiDAR frame (z-up) |
| `human_worker` | `map` | Tracked human pose (from perception) |

**Transform rules:**
- All transforms published on `/tf` and `/tf_static`
- `map` → `odom` from SLAM/AMCL (or ground truth in sim)
- `odom` → `base_link` from robot odometry
- Static transforms (`camera_link`, `lidar_link`) in URDF/xacro + `robot_state_publisher`

## QoS Profiles (ROS 2)
| Topic | Profile | Rationale |
|-------|---------|-----------|
| `/tf`, `/tf_static` | `TRANSIENT_LOCAL` + `RELIABLE` | Late joiners need full transform tree |
| `/scan` (LiDAR) | `SENSOR_DATA` (`BEST_EFFORT`, `VOLATILE`, depth=5) | High rate, drop-tolerant |
| `/camera/image_raw` | `SENSOR_DATA` | Best-effort video stream |
| `/camera/depth` | `SENSOR_DATA` | Best-effort depth |
| `/human/pose` | `RELIABLE`, `VOLATILE`, depth=10 | Low rate, must not drop |
| `/cmd_vel` | `RELIABLE`, `VOLATILE`, depth=10 | Safety-critical commands |
| `/planner/path` | `RELIABLE`, `TRANSIENT_LOCAL`, depth=1 | Planner output for executor |

**Enforcement:** `ros2 topic info /topic --qos` must match above. Fail CI if mismatched.

## Sim-to-Real Validation Gates
Before deploying to Pi:
1. **Frame IDs match**: MuJoCo body names (`r1_single`, `human_worker`) ↔ ROS frame IDs
2. **Units**: MuJoCo metres → ROS metres (no scaling)
3. **Noise models**: `perception.py` `sigma=0.02` → camera/LiDAR noise params in launch
4. **Rate**: MuJoCo `CONTROL_PERIOD=0.1` → ROS control loop ≥ 10 Hz
5. **Planner parity**: `planner.py` A* output ↔ `nav2`/`smac` planner on Pi (same grid resolution 0.1 m)

## Key Launch Parameters
```yaml
# perception.launch.py
camera:
  noise_sigma: 0.02       # matches perception.py
  rate_hz: 30
lidar:
  range_min: 0.1
  range_max: 10.0
  noise_sigma: 0.01
  rate_hz: 20
tf_publish_rate: 50
```

## Safety Checks
- **Watchdog**: If `/human/pose` not received for > 500 ms → stop robot (`/cmd_vel` = 0)
- **Clearance**: Enforce 0.92 m human safety radius in local costmap
- **Fallback**: If camera fails, revert to LiDAR-only tracking with inflated radius (1.2 m)

## Forbidden
- Do NOT hardcode IP addresses or device paths (use launch args/env)
- Do NOT use `QoSProfile(depth=1)` for sensor data (drops under load)
- Do NOT skip `robot_state_publisher` (breaks TF tree)