"""Robot pose tracker: camera frame -> floor pose (x, y, theta) per robot."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .arena_config import ArenaConfig
from .localization import TagDetector, tag_floor_pose, wrap_angle


@dataclass
class RobotPose:
    robot_id: int
    x: float
    y: float
    theta: float          # robot forward direction (tag heading + offset), rad
    t: float              # capture time of the frame it came from
    corners_px: np.ndarray | None = None

    def age(self, now: float) -> float:
        return now - self.t


class RobotTracker:
    """Detects tags, maps them through the tag-plane calibration, applies each
    robot's heading offset. Keeps the last pose per robot with its timestamp
    so callers can treat old poses as lost (see `fresh`)."""

    def __init__(self, cfg: ArenaConfig, smoothing: float = 0.0):
        if cfg.tag_plane is None:
            raise ValueError("tag plane not calibrated: run calibrate_tag_plane.py first")
        self.cfg = cfg
        self.detector = TagDetector(cfg.dictionary)
        self.alpha = smoothing  # 0 = no smoothing; 0.3-0.5 = light smoothing
        self.poses: dict[int, RobotPose] = {}
        self.last_tags: dict[int, np.ndarray] = {}

    def update(self, frame: np.ndarray, t: float) -> dict[int, RobotPose]:
        tags = self.detector.detect(frame)
        self.last_tags = tags
        for tag_id, corners in tags.items():
            r = self.cfg.robot_for_tag(tag_id)
            if r is None:
                continue
            x, y, th_tag = tag_floor_pose(self.cfg.tag_plane, corners)
            th = wrap_angle(th_tag + r.heading_offset_rad)
            prev = self.poses.get(r.robot_id)
            if self.alpha > 0 and prev is not None and t - prev.t < 0.5:
                a = self.alpha
                x = a * prev.x + (1 - a) * x
                y = a * prev.y + (1 - a) * y
                th = wrap_angle(prev.theta + (1 - a) * wrap_angle(th - prev.theta))
            self.poses[r.robot_id] = RobotPose(r.robot_id, x, y, th, t, corners)
        return self.poses

    def fresh(self, robot_id: int, now: float, max_age_s: float = 0.4) -> RobotPose | None:
        p = self.poses.get(robot_id)
        return p if p is not None and p.age(now) <= max_age_s else None


def in_bounds(cfg: ArenaConfig, x: float, y: float, margin: float = 0.0) -> bool:
    x0, x1, y0, y1 = cfg.bounds
    return x0 + margin <= x <= x1 - margin and y0 + margin <= y <= y1 - margin
