"""Step 4: measure each robot's heading offset (tag 'up' vs robot forward).

The robot drives forward ~18 cm, then back, while the camera watches.
Needs ~30 cm of clear floor in front of the robot.

  python calib_heading.py --robot 1
"""

from __future__ import annotations

import argparse
import math
import time

import numpy as np

import _paths  # noqa: F401
from _paths import DEFAULT_CONFIG
from hardware.perception.arena_config import ArenaConfig
from hardware.perception.camera import LatestFrameCamera
from hardware.perception.heading_calib import combine_offsets, offset_from_motion
from hardware.perception.localization import TagDetector, circular_mean, tag_floor_pose
from hardware.smorphi_bridge.smorphi_link import SmorphiLink


def observe(cam, det, plane, tag_id, seconds=0.6):
    """Median position and mean tag heading over a short window."""
    xs, ys, ths = [], [], []
    t_end = time.monotonic() + seconds
    last = -1
    while time.monotonic() < t_end:
        frame, _, fid = cam.read()
        if fid == last:
            time.sleep(0.005)
            continue
        last = fid
        tags = det.detect(frame)
        if tag_id in tags:
            x, y, th = tag_floor_pose(plane, tags[tag_id])
            xs.append(x); ys.append(y); ths.append(th)
    if len(xs) < 3:
        return None
    return float(np.median(xs)), float(np.median(ys)), circular_mean(ths)


def drive(link, vx, seconds, hz=20.0):
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        link.send_velocity(vx, 0.0, 0.0)
        time.sleep(1.0 / hz)
    link.stop()


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    ap.add_argument("--robot", type=int, required=True)
    ap.add_argument("--speed", type=float, default=0.12)
    ap.add_argument("--seconds", type=float, default=1.5)
    ap.add_argument("--no-save", action="store_true")
    args = ap.parse_args()

    cfg = ArenaConfig.load(args.config)
    if cfg.tag_plane is None:
        raise SystemExit("Calibrate the tag plane first (calibrate_tag_plane.py).")
    r = cfg.robots[args.robot]
    det = TagDetector(cfg.dictionary)
    cam = LatestFrameCamera(cfg.camera_source)
    if not cam.wait_first_frame(10):
        raise SystemExit("No camera frames.")
    link = SmorphiLink(r.robot_id, r.host, r.port)

    try:
        offsets = []
        for backward in (False, True):
            a = observe(cam, det, cfg.tag_plane, r.tag_id)
            if a is None:
                raise SystemExit(f"Tag {r.tag_id} not visible.")
            drive(link, -args.speed if backward else args.speed, args.seconds)
            time.sleep(0.5)
            b = observe(cam, det, cfg.tag_plane, r.tag_id)
            if b is None:
                raise SystemExit(f"Lost tag {r.tag_id} after moving.")
            tag_heading = circular_mean([a[2], b[2]])
            off = offset_from_motion(a[:2], b[:2], tag_heading, backward)
            moved = math.hypot(b[0] - a[0], b[1] - a[1])
            name = "backward" if backward else "forward"
            if off is None:
                print(f"{name}: moved only {moved * 100:.1f} cm (no usable direction). "
                      "Check the robot actually drives; try --speed 0.15.")
            else:
                print(f"{name}: moved {moved * 100:.1f} cm, offset {math.degrees(off):+.1f} deg")
            offsets.append(off)

        offset = combine_offsets(offsets)
        print(f"Heading offset for robot {r.robot_id}: {math.degrees(offset):+.1f} deg")
        valid = [o for o in offsets if o is not None]
        if len(valid) == 2:
            spread = abs(math.degrees(math.atan2(math.sin(valid[0] - valid[1]),
                                                 math.cos(valid[0] - valid[1]))))
            if spread > 8:
                print(f"  forward/backward disagree by {spread:.0f} deg: the robot may be "
                      "drifting sideways (wheel slip). Run it again.")
        if not args.no_save:
            r.heading_offset_rad = offset
            cfg.save()
            print(f"Saved to {args.config}")
    finally:
        link.close()
        cam.close()


if __name__ == "__main__":
    main()
