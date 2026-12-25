"""Localization tests on synthetic oblique camera images (no hardware).

Uses the real detection, calibration and pose code on images rendered by a
pinhole camera mounted high at the arena edge, with tags 12 cm above the
floor (on top of the robots).
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from hardware.perception.heading_calib import combine_offsets, offset_from_motion  # noqa: E402
from hardware.perception.localization import (  # noqa: E402
    TagDetector, find_dictionary, fit_plane, tag_center_px, tag_floor_pose, wrap_angle)
from synthetic_camera import PinholeCamera, render_tags  # noqa: E402

TAG_H = 0.12          # tag height above floor (top of robot)
TAG_SIZE = 0.12       # black square side
CAM = PinholeCamera(position=(1.5, -1.0, 2.0), look_at=(1.5, 1.0, 0.0))
CALIB_POINTS = [(0.3, 0.3), (1.5, 0.3), (2.7, 0.3), (0.3, 1.0), (1.5, 1.0),
                (2.7, 1.0), (0.3, 1.7), (1.5, 1.7), (2.7, 1.7)]


def calibrate_tag_plane_like_the_tool():
    """Place the robot (tag 0) on each calibration point, detect, record the
    tag centre pixel: exactly what calibrate_tag_plane.py does."""
    det = TagDetector("DICT_4X4_50")
    img_pts, flr_pts = [], []
    for i, (x, y) in enumerate(CALIB_POINTS):
        img = render_tags(CAM, [(0, x, y, 0.3 * i)], size_m=TAG_SIZE, height_m=TAG_H, seed=i)
        tags = det.detect(img)
        assert 0 in tags, f"tag not detected at calibration point {(x, y)}"
        img_pts.append(tag_center_px(tags[0]))
        flr_pts.append((x, y))
    return fit_plane(img_pts, flr_pts)


def test_arena_fully_in_view():
    corners = CAM.project([(0, 0, 0), (3, 0, 0), (3, 2, 0), (0, 2, 0)])
    assert np.all(corners[:, 0] > 0) and np.all(corners[:, 0] < CAM.w)
    assert np.all(corners[:, 1] > 0) and np.all(corners[:, 1] < CAM.h)


def test_find_dictionary_identifies_tags():
    img = render_tags(CAM, [(3, 1.0, 1.0, 0.0), (7, 2.0, 0.8, 1.0)], size_m=TAG_SIZE, height_m=TAG_H)
    found = find_dictionary(img)
    assert found and found[0][0] == "DICT_4X4_50"
    assert found[0][1] == [3, 7]


def test_tag_plane_calibration_fit_is_small():
    plane = calibrate_tag_plane_like_the_tool()
    assert plane.rms_m < 0.01, f"rms {plane.rms_m:.4f} m"


def test_robot_pose_accuracy_across_arena():
    plane = calibrate_tag_plane_like_the_tool()
    det = TagDetector("DICT_4X4_50")
    rng = np.random.default_rng(1)
    pos_err, ang_err = [], []
    for k in range(25):
        x, y = rng.uniform(0.25, 2.75), rng.uniform(0.25, 1.75)
        th = rng.uniform(-math.pi, math.pi)
        img = render_tags(CAM, [(1, x, y, th)], size_m=TAG_SIZE, height_m=TAG_H, seed=100 + k)
        tags = det.detect(img)
        assert 1 in tags, f"missed tag at {(x, y)}"
        ex, ey, eth = tag_floor_pose(plane, tags[1])
        pos_err.append(math.hypot(ex - x, ey - y))
        ang_err.append(abs(wrap_angle(eth - th)))
    print(f"\n  position error: mean {np.mean(pos_err) * 100:.2f} cm, max {np.max(pos_err) * 100:.2f} cm;"
          f" heading error: mean {math.degrees(np.mean(ang_err)):.2f} deg,"
          f" max {math.degrees(np.max(ang_err)):.2f} deg")
    assert np.max(pos_err) < 0.02
    assert math.degrees(np.max(ang_err)) < 3.0


def test_floor_calibration_would_be_wrong_for_tags():
    """Why we calibrate the tag plane: mapping tags through a FLOOR
    calibration shifts robots by the parallax of the tag height."""
    floor = fit_plane(CAM.project([(x, y, 0.0) for x, y in CALIB_POINTS]), CALIB_POINTS)
    det = TagDetector("DICT_4X4_50")
    errs = []
    for k, (x, y) in enumerate([(0.3, 0.3), (1.5, 1.0), (2.7, 1.8), (0.3, 1.8)]):
        img = render_tags(CAM, [(1, x, y, 0.0)], size_m=TAG_SIZE, height_m=TAG_H, seed=k)
        ex, ey, _ = tag_floor_pose(floor, det.detect(img)[1])
        errs.append(math.hypot(ex - x, ey - y))
    print(f"\n  floor-plane error on tags {TAG_H * 100:.0f} cm high: "
          + ", ".join(f"{e * 100:.1f}" for e in errs) + " cm")
    assert max(errs) > 0.10   # large, as expected


def test_small_tags_fail_at_the_far_side():
    """5 cm tags are too small at the far edge of this view; 12 cm work."""
    det = TagDetector("DICT_4X4_50")
    far = [(0.4, 1.85, 0.0), (1.5, 1.85, 0.5), (2.6, 1.85, 1.0)]
    seen = {}
    for size in (0.05, 0.12):
        hits = sum(1 in det.detect(render_tags(CAM, [(1, x, y, th)], size_m=size,
                                               height_m=TAG_H, seed=7))
                   for x, y, th in far)
        seen[size] = hits
    print(f"\n  far-edge detections: 5 cm tags {seen[0.05]}/3, 12 cm tags {seen[0.12]}/3")
    assert seen[0.12] == 3


def test_heading_offset_recovered_from_motion():
    tag_heading = math.radians(40)
    true_offset = math.radians(-12)          # tag stuck 12 deg off
    robot_heading = tag_heading + true_offset
    d = 0.18
    start = (1.0, 1.0)
    end_f = (start[0] + d * math.cos(robot_heading), start[1] + d * math.sin(robot_heading))
    o1 = offset_from_motion(start, end_f, tag_heading)
    o2 = offset_from_motion(end_f, start, tag_heading, backward=True)
    est = combine_offsets([o1, o2])
    assert abs(math.degrees(wrap_angle(est - true_offset))) < 0.01
    assert offset_from_motion(start, (1.02, 1.0), tag_heading) is None  # too short


if __name__ == "__main__":
    tests = [v for k, v in dict(globals()).items() if k.startswith("test_")]
    failed = 0
    for t in tests:
        try:
            t(); print(f"PASS {t.__name__}")
        except AssertionError as e:
            failed += 1; print(f"FAIL {t.__name__}: {e}")
    sys.exit(1 if failed else 0)
