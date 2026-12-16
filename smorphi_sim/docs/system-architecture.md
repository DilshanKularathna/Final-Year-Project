# System Architecture (simulation extract)

Shortened from the project's system-architecture.md, keeping the parts needed for simulation work. Hardware, camera and team-split sections are left out. The method is defined in `T1-T2-problem-statement.md`; use the same notation.

**Changes since the original:** the project is now done by one person, and the existing MuJoCo simulation replaces the planned custom 2D simulator.

## One core, two worlds

The coordination logic (human model, readiness, allocator, budget, planner, controller) is a plain Python package (`core/`) with no hardware or simulator imports. It talks to the world only through a `WorldAdapter`: `SimAdapter` (MuJoCo) or `HardwareAdapter` (camera + Smorphi robots, later).

## Data flow

1. The world adapter gives robot states and human observations.
2. The human tracker builds the human state.
3. Activity space `A_h` and readiness `r_h` are computed.
4. When `r_h > θ_r`, a service task is created.
5. The coordinator (1–2 Hz) picks the approach pose, computes `C(i,h)`, assigns the robot (T1), checks `occ_h` against `k_h` (T2) and plans paths.
6. Velocity commands go to the robots (20 Hz).

## Baselines and ablations are plug-ins

- Proposed: `SocialAllocator` + `SoftBudget(k, λ)`
- B0: `NearestAllocator` + `NoBudget`
- B1: `FCFSAllocator` + `NoBudget`
- B2: `MotionAwareAllocator` + `NoBudget`
- Ablations: `SocialAllocator` + `NoBudget`; `SocialAllocator` + `HardBudget(k)`; gesture-only readiness

## Core data types

```python
@dataclass
class HumanState:
    id: int
    pos: np.ndarray          # (x, y) metres, floor frame
    vel: np.ndarray
    heading: float
    activity: Activity       # IDLE | WORKING | WALKING | CARRYING
    dwell_s: float
    gesture: bool
    activity_space: Polygon  # A_h
    readiness: float         # r_h in [0, 1]

@dataclass
class RobotState:
    id: int
    pose: np.ndarray         # (x, y, theta), floor frame
    task_id: int | None
    status: RobotStatus
    link_ok: bool

@dataclass
class Task:
    id: int
    kind: TaskKind           # PICK | TRANSPORT | SERVE_HUMAN
    target: Pose
    priority: float
    human_id: int | None
    created_t: float
    state: TaskState

class WorldAdapter(Protocol):
    def observe(self) -> tuple[list[RobotState], list[HumanObs]]: ...
    def command(self, robot_id: int, vx: float, vy: float, w: float) -> None: ...  # body frame
    def now(self) -> float: ...
```

**Frames:** floor frame in metres, θ counter-clockwise from +x. Robot commands are in the body frame (vx forward, vy left, w counter-clockwise).
