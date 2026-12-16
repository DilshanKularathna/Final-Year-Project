"""Fixed-step headless simulation, map updates, task service and metrics."""

from dataclasses import dataclass
import json
import math
import time

import numpy as np

from hamap.core import CounterStore, RiskConfig, astar, fuse_detections, risk_layers
from hamap.core.keepout import keepout_mask
from hamap.core.risk import spread_risk
from hamap.core.slots import SlotConfig, bin_index, time_slot
from .humans import HumanPopulation
from .network import Network
from .robot import Robot, Task, assign_nearest_task
from .schedule import Schedule
from .sensor import Sensor, SensorConfig
from .world import Warehouse


@dataclass(frozen=True)
class SimConfig:
    duration_s: float = 600.0
    dt: float = 0.1
    robots: int = 2
    humans: int = 3
    seed: int = 1
    layout: str = "aisles"
    cell_size: float = 0.5
    map_bin_s: float = 1.0
    task_period_s: float = 30.0
    latency_s: float = 0.0
    packet_loss: float = 0.0
    sigma_loc_m: float = 0.0
    association_distance_m: float = 0.5
    association_time_s: float = 0.3
    association_k_sigma: float = 1.0
    clock_offsets_ms: tuple[int, ...] = (0,)
    behavior_change: bool = False
    pretrain_days: int = 0
    planner: str = "proposed_full"
    risk_weight: float = 4.0
    counter_half_life_days: float = 14.0
    replan_period_s: float = 5.0
    delta_risk: float = 0.1
    fast_rate_hz: float = 10.0       # fast layer (g, keep-out); spec: >= v_h / Delta
    slow_period_s: float = 30.0      # T_slow
    stale_s: float = 2.0             # T_stale
    keepout_time_s: float = 1.0      # tau_vis
    keepout_radius_m: float = 1.0    # r_keep
    sensor: SensorConfig = SensorConfig()
    risk: RiskConfig = RiskConfig()

    def __post_init__(self) -> None:
        if self.duration_s <= 0 or self.dt <= 0 or self.robots < 1 or self.humans < 0:
            raise ValueError("duration/dt must be positive, robots >= 1, humans >= 0")
        if min(self.fast_rate_hz, self.slow_period_s, self.stale_s,
               self.keepout_time_s, self.keepout_radius_m) <= 0:
            raise ValueError("map-sharing and keep-out parameters must be positive")
        if self.map_bin_s <= 0 or self.task_period_s <= 0 or not self.clock_offsets_ms:
            raise ValueError("map/task timing and clock offset list must be nonempty/positive")
        if (not 0 <= self.packet_loss <= 1 or self.latency_s < 0 or
                self.sigma_loc_m < 0 or self.association_distance_m < 0 or
                self.association_time_s < 0 or self.association_k_sigma < 0):
            raise ValueError("network latency/loss are invalid")


class Simulation:
    def __init__(self, config: SimConfig):
        self.cfg = config
        self.rng = np.random.default_rng(config.seed)
        self.world = Warehouse.from_layout(config.layout, config.cell_size)
        self.humans = HumanPopulation(self.world, self.rng,
                                      Schedule(), config.humans)
        self.sensor = Sensor(self.world, config.sensor)
        offsets = [config.clock_offsets_ms[i % len(config.clock_offsets_ms)] / 1000
                   for i in range(config.robots)]
        self.network = Network(config.robots, self.rng, config.latency_s,
                               config.packet_loss, offsets)
        self.robots = []
        for rid in range(config.robots):
            start = self.world.charging[rid % len(self.world.charging)]
            x, y = self.world.grid.cell_center(*start)
            self.robots.append(Robot(rid, x, y))
        self.slots = SlotConfig(24, 86400, config.map_bin_s)
        half_life_days = (1.0 if config.planner == "single_slot"
                          else config.counter_half_life_days)
        self.counters = CounterStore(self.world.grid.shape, 24, half_life_days * 86400)
        self.has_seen = np.zeros(self.world.grid.shape, bool)
        self.last_seen = np.full(self.world.grid.shape, np.nan)
        self.detected_memory: list[tuple[float, float, float]] = []
        self.latest_risk = np.full(self.world.grid.shape, config.risk.alpha * config.risk.p0)
        # Full-model risk used only to score exposure, so ablations are comparable.
        self.eval_risk = self.latest_risk.copy()
        self._static_cost_map = self._static_cost() if config.planner == "static" else None
        self.local_risk = [self.latest_risk.copy() for _ in self.robots]
        self.local_map_time = [0.0 for _ in self.robots]
        self.local_keepout = [np.zeros(self.world.grid.shape, bool) for _ in self.robots]
        self._pending_observed: dict[int, np.ndarray] = {}
        self._pending_detections: dict[int, list] = {}
        self._pending_detected: dict[int, np.ndarray] = {}
        self._pending_slot: dict[int, int] = {}
        self._last_sensor_time = [-math.inf for _ in self.robots]
        self._truth_det = np.zeros((24, *self.world.grid.shape), dtype=np.float64)
        self._truth_obs = np.zeros_like(self._truth_det)
        self._tasks_done = 0
        self._task_arrival = 0.0
        self._task_queue: list[Task] = []
        self._completed_distance_m = 0.0
        self._completed_shortest_m = 0.0
        self._last_slow = -math.inf
        self._last_fast = -math.inf
        self._last_replan_time = [0.0 for _ in self.robots]
        self._last_path_risk = [0.0 for _ in self.robots]
        self._min_distance = math.inf
        self._near_miss = 0
        self._collisions = 0
        self._risk_exposure = 0.0
        self._planning_total_s = 0.0
        self._planning_calls = 0
        # Truth human cells per bin, kept only until that bin is finalized.
        self._truth_cells_by_bin: dict[int, set[tuple[int, int]]] = {}
        self._truth_human_total = 0
        self._truth_human_observed = 0
        self.current_visible: list[tuple[float, float]] = []
        self._truth_last_bin: int | None = None
        self._near_pairs: set[tuple[int, int]] = set()
        self._collision_pairs: set[tuple[int, int]] = set()
        self._log: list[dict] = []
        self.last_frame: dict | None = None
        self._log_stream = None      # file-like sink; frames are streamed, not kept
        self._keep_log = True
        self._log_every_s: float | None = None
        self._next_log_time = 0.0
        if config.pretrain_days:
            self._pretrain(config.pretrain_days)

    def _pretrain(self, days: int) -> None:
        """Coarse schedule-based history generator for the map's prior evidence.

        History goes into the map counters only. The live ground-truth
        accumulators (``_truth_*``) stay independent, so map error compares the
        learned map against what actually happens during the episode.
        """
        zones = [self.world.packing, self.world.dock]
        hist_obs = np.zeros((*self.world.grid.shape, 24), dtype=np.float64)
        hist_det = np.zeros_like(hist_obs)
        for day in range(days):
            for slot in range(24):
                active = 4 if 8 <= slot < 16 else 1
                for sample in range(20):
                    for zone in zones:
                        if not zone:
                            continue
                        row, col = zone[int(self.rng.integers(len(zone)))]
                        hist_obs[row, col, slot] += active
                        if self.rng.random() < (0.4 if 8 <= slot < 16 else 0.06):
                            hist_det[row, col, slot] += active
        self.counters.nobs = hist_obs
        self.counters.ndet = hist_det
        # History is treated as current at t=0; later bins decay it lazily.
        self.counters.last_update = np.where(hist_obs > 0, 0.0, np.nan)

    def _risk_now(self, now: float) -> dict[str, np.ndarray]:
        det, obs = self.counters.effective(now)
        if self.cfg.planner == "single_slot":
            det, obs = det.sum(axis=2, keepdims=True), obs.sum(axis=2, keepdims=True)
            slot = 0
        else:
            slot = time_slot(now)
        return risk_layers(det, obs, slot, now, self.has_seen,
                           self.last_seen, self.cfg.risk, self.cfg.cell_size,
                           spread=True)

    def _planner_map(self, layers: dict[str, np.ndarray]) -> np.ndarray:
        """Map the server broadcasts for this planner (ablations share one path)."""
        planner = self.cfg.planner
        if planner == "proposed_no_spread":
            return layers["raw"]
        if planner == "proposed_f":
            return spread_risk(layers["f"], self.cfg.cell_size, self.cfg.risk.sigma)
        if planner == "proposed_g":
            return spread_risk(layers["g"], self.cfg.cell_size, self.cfg.risk.sigma)
        return layers["risk"]

    def _static_cost(self, inflation_m: float = 1.0) -> np.ndarray:
        """Obstacle-inflation costmap in [0, 1] for the static baseline."""
        centers = self.world.grid.centers()
        obstacles = centers[~self.world.free]
        if len(obstacles) == 0:
            return np.zeros(self.world.grid.shape)
        flat = centers.reshape(-1, 2)
        nearest = np.full(len(flat), np.inf)
        for chunk in range(0, len(obstacles), 256):
            block = obstacles[chunk:chunk + 256]
            d = np.sqrt(((flat[:, None, :] - block[None, :, :]) ** 2).sum(-1)).min(axis=1)
            np.minimum(nearest, d, out=nearest)
        # Distance to the obstacle cell's edge, not its centre.
        clearance = np.maximum(0.0, nearest - self.cfg.cell_size / 2)
        cost = np.clip(1.0 - clearance / inflation_m, 0.0, 1.0)
        return cost.reshape(self.world.grid.shape) * self.world.free

    def _plan(self, robot: Robot, target: tuple[int, int], risk: np.ndarray,
              keepout: np.ndarray) -> None:
        t0 = time.perf_counter()
        planner = self.cfg.planner
        if planner == "shortest":
            cost_risk, weight = np.zeros_like(risk), 0.0
        elif planner == "static":
            cost_risk, weight = self._static_cost_map, self.cfg.risk_weight
        elif planner == "visible_human":
            cost_risk = np.zeros_like(risk)
            centers = self.world.grid.centers()
            for hx, hy in self.current_visible:
                dist2 = np.sum((centers - (hx, hy)) ** 2, axis=-1)
                cost_risk = np.maximum(cost_risk, np.exp(-dist2 / 0.5))
            weight = 8.0
        else:
            cost_risk, weight = risk, self.cfg.risk_weight
        use_keepout = keepout if planner.startswith("proposed") else None
        start = self.world.grid.world_to_cell(robot.x, robot.y)
        path, _ = astar(self.world.free, cost_risk, start, target,
                        self.cfg.cell_size, weight, use_keepout)
        robot.path, robot.path_index = path, min(1, max(0, len(path) - 1))
        self._planning_total_s += time.perf_counter() - t0
        self._planning_calls += 1

    def step(self, now: float) -> None:
        dt = self.cfg.dt
        self._now = now
        self.humans.update(now, dt, self.cfg.behavior_change)
        slot = time_slot(now, self.slots)
        bin_id = bin_index(now, self.slots)
        if self._truth_last_bin != bin_id:
            self._truth_obs[slot] += self.world.free
            for hx, hy in self.humans.positions():
                try:
                    row, col = self.world.grid.world_to_cell(hx, hy)
                    self._truth_det[slot, row, col] += 1
                    cells = self._truth_cells_by_bin.setdefault(bin_id, set())
                    if (row, col) not in cells:
                        cells.add((row, col))
                        self._truth_human_total += 1
                except IndexError:
                    pass
            self._truth_last_bin = bin_id
        if now >= self._task_arrival:
            self._task_arrival = now + self.cfg.task_period_s
            self._task_queue.append(Task(
                self.world.packing[int(self.rng.integers(len(self.world.packing)))],
                self.world.dock[int(self.rng.integers(len(self.world.dock)))]))
        if self._task_queue:
            task = self._task_queue[0]
            robot = assign_nearest_task(self.robots, self.world, task)
            if robot is not None:
                self._task_queue.pop(0)
                start = self.world.grid.world_to_cell(robot.x, robot.y)
                zero = np.zeros(self.world.grid.shape)
                _, to_pickup = astar(self.world.free, zero, start, task.pickup,
                                     self.cfg.cell_size, 0.0)
                _, delivery = astar(self.world.free, zero, task.pickup, task.goal,
                                    self.cfg.cell_size, 0.0)
                task.shortest_distance_m = to_pickup + delivery
                task.start_distance_m = robot.distance_m
                self._plan(robot, task.pickup, self.local_risk[robot.robot_id],
                           self.local_keepout[robot.robot_id])
        self.current_visible = []
        sensor_reports = []
        for robot in self.robots:
            if now - self._last_sensor_time[robot.robot_id] + 1e-9 >= 1.0 / self.cfg.sensor.frame_rate:
                pose_noise = self.rng.normal(0.0, self.cfg.sigma_loc_m, size=2)
                sensor_x, sensor_y = robot.x + float(pose_noise[0]), robot.y + float(pose_noise[1])
                visible, detections = self.sensor.sense(
                    robot.robot_id, sensor_x, sensor_y, robot.heading, self.humans,
                    now + self.network.offsets[robot.robot_id], self.rng)
                self.current_visible.extend((d.x, d.y) for d in detections)
                self.network.send(robot.robot_id, now, (bin_id, slot, visible, detections))
                sensor_reports.append({
                    "robot_id": robot.robot_id,
                    "capture_time_s": now + self.network.offsets[robot.robot_id],
                    "receive_time_s": now + self.cfg.latency_s,
                    "clock_offset_s": self.network.offsets[robot.robot_id],
                    "pose": {"x_m": sensor_x, "y_m": sensor_y,
                             "yaw_rad": robot.heading, "pose_time_s": now},
                    "observed_cells": np.argwhere(visible).tolist(),
                    "detections": [{"x_map_m": d.x, "y_map_m": d.y,
                                    "confidence": d.confidence, "heading_rad": d.heading,
                                    "speed_m_s": d.speed, "local_track_id": d.local_track_id}
                                   for d in detections],
                })
                self._last_sensor_time[robot.robot_id] = now
        arrived = []
        for packet in self.network.receive_ready(now):
            if isinstance(packet.payload, dict):
                update = packet.payload
                if update["layer"] == "fast":
                    self.local_keepout[packet.robot_id] = update["keepout"]
                else:
                    self.local_risk[packet.robot_id] = update["risk"]
                    self.local_keepout[packet.robot_id] = update["keepout"]
                self.local_map_time[packet.robot_id] = update["timestamp"]
                continue
            p_bin, p_slot, visible, detections = packet.payload
            self._pending_observed.setdefault(p_bin, np.zeros(self.world.grid.shape, bool))
            self._pending_detected.setdefault(p_bin, np.zeros(self.world.grid.shape, bool))
            self._pending_slot.setdefault(p_bin, p_slot)
            np.logical_or(self._pending_observed[p_bin], visible, out=self._pending_observed[p_bin])
            # Detections keep the robot's own capture-clock stamp (spec A2): the
            # server cannot know a robot's clock error, so offsets reach fusion and g.
            self._pending_detections.setdefault(p_bin, []).extend(detections)
            arrived.extend(detections)
        # Fast layer: fuse detections as they arrive (event-driven), so g and the
        # keep-out set do not wait for the 1 s counter bin to close.
        if arrived:
            for item in fuse_detections(arrived, confidence_min=self.cfg.sensor.confidence_min,
                                        tau_g=self.cfg.association_time_s,
                                        d0=self.cfg.association_distance_m,
                                        sigma_loc=self.cfg.sigma_loc_m,
                                        k_sigma=self.cfg.association_k_sigma):
                try:
                    cell = self.world.grid.world_to_cell(item.x, item.y)
                except IndexError:
                    continue
                self.has_seen[cell] = True
                prev = self.last_seen[cell]
                self.last_seen[cell] = item.timestamp if not np.isfinite(prev) else max(prev, item.timestamp)
                self.detected_memory.append((item.x, item.y, item.timestamp))
        # Hold bin indicators until the configured uplink latency has elapsed,
        # so delayed reports from that bin still participate in its OR merge.
        due_bins = [b for b in self._pending_observed
                    if (b + 1) * self.cfg.map_bin_s + self.cfg.latency_s <= now]
        for p_bin in sorted(due_bins):
            reports = self._pending_detections.pop(p_bin, [])
            fused = fuse_detections(reports, confidence_min=self.cfg.sensor.confidence_min,
                                    tau_g=self.cfg.association_time_s,
                                    d0=self.cfg.association_distance_m,
                                    sigma_loc=self.cfg.sigma_loc_m,
                                    k_sigma=self.cfg.association_k_sigma)
            detected = self._pending_detected.pop(p_bin)
            for item in fused:
                try:
                    cell = self.world.grid.world_to_cell(item.x, item.y)
                    detected[cell] = True
                    self.has_seen[cell] = True
                    self.last_seen[cell] = max(item.timestamp, self.last_seen[cell]) if np.isfinite(self.last_seen[cell]) else item.timestamp
                except IndexError:
                    continue
            stamp = (p_bin + 1) * self.cfg.map_bin_s
            self.counters.add_reports(p_bin, stamp, self._pending_slot.pop(p_bin),
                                      self._pending_observed.pop(p_bin), detected)
            self.counters.finalize_bin(p_bin)
            truth_cells = self._truth_cells_by_bin.pop(p_bin, set())
            self._truth_human_observed += sum(1 for cell in truth_cells if detected[cell])
        # Bins with no robot report can never be finalized; drop their truth sets
        # once no delayed packet could still arrive for them.
        horizon = bin_id - int(math.ceil(self.cfg.latency_s / self.cfg.map_bin_s)) - 3
        for old_bin in [b for b in self._truth_cells_by_bin if b < horizon]:
            del self._truth_cells_by_bin[old_bin]
        self.detected_memory = [h for h in self.detected_memory if now - h[2] <= 5.0]
        layers = self._risk_now(now)
        self.eval_risk = layers["risk"]
        self.latest_risk = self._planner_map(layers)
        centers = self.world.grid.centers()
        keepout = keepout_mask(centers, self.detected_memory, now,
                               self.cfg.keepout_time_s, self.cfg.keepout_radius_m)
        if now - self._last_slow >= self.cfg.slow_period_s - 1e-9:
            for robot in self.robots:
                self.network.send(robot.robot_id, now, {
                    "layer": "slow", "risk": self.latest_risk.copy(),
                    "keepout": keepout.copy(), "timestamp": now})
            self._last_slow = now
        if now - self._last_fast >= 1.0 / self.cfg.fast_rate_hz - 1e-9:
            for robot in self.robots:
                self.network.send(robot.robot_id, now, {
                    "layer": "fast", "keepout": keepout.copy(), "timestamp": now})
            self._last_fast = now
        humans = self.humans.positions()
        self._near_pairs.clear()
        self._collision_pairs.clear()
        for robot in self.robots:
            if robot.task:
                target = robot.task.pickup if robot.task.phase == "pickup" else robot.task.goal
                path_cells = robot.path[robot.path_index:]
                max_path_risk = max((float(self.local_risk[robot.robot_id][cell])
                                     for cell in path_cells), default=0.0)
                changed = abs(max_path_risk - self._last_path_risk[robot.robot_id]) > self.cfg.delta_risk
                robot_keepout = self.local_keepout[robot.robot_id]
                intersects = any(robot_keepout[cell] for cell in path_cells)
                timed = now - self._last_replan_time[robot.robot_id] >= self.cfg.replan_period_s
                if not robot.path or robot.path_index >= len(robot.path) or changed or intersects or timed:
                    self._plan(robot, target, self.local_risk[robot.robot_id], robot_keepout)
                    self._last_replan_time[robot.robot_id] = now
                    self._last_path_risk[robot.robot_id] = max_path_risk
                speed_factor = 0.5 if now - self.local_map_time[robot.robot_id] > self.cfg.stale_s else 1.0
                old_x, old_y = robot.x, robot.y
                robot.update(self.world, dt, humans, speed_factor)
                # J_risk = sum of mean edge risk times distance actually travelled.
                moved = math.hypot(robot.x - old_x, robot.y - old_y)
                if moved > 0:
                    try:
                        r0 = self.eval_risk[self.world.grid.world_to_cell(old_x, old_y)]
                        r1 = self.eval_risk[self.world.grid.world_to_cell(robot.x, robot.y)]
                        self._risk_exposure += 0.5 * float(r0 + r1) * moved
                    except IndexError:
                        pass
                if math.hypot(robot.x - self.world.grid.cell_center(*target)[0],
                              robot.y - self.world.grid.cell_center(*target)[1]) < 0.15:
                    if robot.task.phase == "pickup":
                        robot.task.phase = "deliver"
                        self._plan(robot, robot.task.goal, self.local_risk[robot.robot_id], robot_keepout)
                    else:
                        self._tasks_done += 1
                        self._completed_distance_m += robot.distance_m - robot.task.start_distance_m
                        self._completed_shortest_m += robot.task.shortest_distance_m
                        robot.task = None
                        robot.path = []
            for hidx, (hx, hy) in enumerate(humans):
                distance = math.hypot(robot.x - hx, robot.y - hy)
                self._min_distance = min(self._min_distance, distance)
                if distance < 1.0:
                    self._near_pairs.add((robot.robot_id, hidx))
                if distance < 0.3:
                    self._collision_pairs.add((robot.robot_id, hidx))
        self._near_miss += len(self._near_pairs - getattr(self, "_previous_near_pairs", set()))
        self._collisions += len(self._collision_pairs - getattr(self, "_previous_collision_pairs", set()))
        self._previous_near_pairs = self._near_pairs.copy()
        self._previous_collision_pairs = self._collision_pairs.copy()
        frame = {"t": now, "robots": [[r.x, r.y] for r in self.robots],
                 "humans": humans, "risk": self.latest_risk.round(5).tolist(),
                 "sensor_reports": sensor_reports,
                 "paths": [[list(cell) for cell in r.path[r.path_index:]] for r in self.robots],
                 "keepout": keepout.astype(int).tolist()}
        self.last_frame = frame
        if self._log_every_s is None or now >= self._next_log_time - 1e-9:
            if self._log_every_s is not None:
                self._next_log_time += self._log_every_s
            if self._log_stream is not None:
                self._log_stream.write(json.dumps(frame, sort_keys=True, separators=(",", ":")) + "\n")
            elif self._keep_log:
                self._log.append(frame)

    def run(self, log_stream=None, log_every_s: float | None = None,
            keep_log: bool = True) -> tuple[dict[str, float], list[dict]]:
        """Run the episode and return ``(metrics, log)``.

        ``log_stream``: write frames to this text stream as JSON lines instead of
        keeping them in memory (the returned log is then empty).
        ``log_every_s``: record one frame per this many simulated seconds
        (default: every step). ``keep_log=False`` records nothing.
        """
        if log_every_s is not None and log_every_s <= 0:
            raise ValueError("log_every_s must be positive")
        self._log_stream, self._log_every_s, self._keep_log = log_stream, log_every_s, keep_log
        self._next_log_time = 0.0
        steps = int(round(self.cfg.duration_s / self.cfg.dt))
        for i in range(steps):
            self.step(i * self.cfg.dt)
        truth_by_slot = self._truth_det / np.maximum(1, self._truth_obs)
        current_slot = time_slot(self.cfg.duration_s, self.slots)
        truth = truth_by_slot[current_slot]
        layers = self._risk_now(self.cfg.duration_s)
        observed_human_fraction = self._truth_human_observed / max(1, self._truth_human_total)
        metrics = {
            "minimum_human_distance_m": self._min_distance if math.isfinite(self._min_distance) else 0.0,
            "near_miss_count": float(self._near_miss), "collision_count": float(self._collisions),
            "path_length_m": sum(r.distance_m for r in self.robots),
            "path_length_overhead_vs_shortest": (
                self._completed_distance_m / self._completed_shortest_m - 1.0
                if self._completed_shortest_m > 0 else math.nan),
            "risk_exposure": self._risk_exposure, "throughput_tasks": float(self._tasks_done),
            "throughput_tasks_per_hour": float(self._tasks_done * 3600 / max(self.cfg.duration_s, 1e-9)),
            "planning_time_mean_s": self._planning_total_s / self._planning_calls if self._planning_calls else 0.0,
            "map_error": float(np.mean(np.abs(layers["probability"] - truth))),
            "map_staleness_mean_s": float(np.mean([self.cfg.duration_s - t for t in self.local_map_time])),
            "human_occupied_observed_fraction": observed_human_fraction,
        }
        return metrics, self._log

