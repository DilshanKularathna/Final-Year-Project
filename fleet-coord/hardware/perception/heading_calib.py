"""Heading offset: angle from the tag's 'up' direction to the robot's forward
direction. Tags are never stuck on perfectly straight, so we measure it:
drive the robot straight forward (then back), see which way it actually
moved on the floor, and compare with the tag heading."""

from __future__ import annotations

import math

from .localization import circular_mean, wrap_angle


def offset_from_motion(start_xy, end_xy, tag_heading: float, backward: bool = False,
                       min_dist: float = 0.08) -> float | None:
    """Offset such that robot_heading = tag_heading + offset.
    Returns None if the robot moved less than min_dist (no usable direction)."""
    dx, dy = end_xy[0] - start_xy[0], end_xy[1] - start_xy[1]
    if math.hypot(dx, dy) < min_dist:
        return None
    motion = math.atan2(dy, dx)
    if backward:
        motion = wrap_angle(motion + math.pi)
    return wrap_angle(motion - tag_heading)


def combine_offsets(offsets) -> float:
    vals = [o for o in offsets if o is not None]
    if not vals:
        raise ValueError("no valid offset measurements")
    return circular_mean(vals)
