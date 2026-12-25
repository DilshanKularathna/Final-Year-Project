"""Step 3: watch robot poses live, to check calibration before driving.

  python live_view.py

Shows the camera with detected tags and a top-down map with each robot's
position and heading arrow. Click on the map to print floor coordinates
(handy for checking: put the robot on a measured point and compare).
Keys: q = quit, p = print current poses.
"""

from __future__ import annotations

import argparse
import math
import time

import cv2

import _paths  # noqa: F401
from _paths import DEFAULT_CONFIG
from hardware.perception.arena_config import ArenaConfig
from hardware.perception.camera import LatestFrameCamera
from hardware.perception.tracker import RobotTracker
from hardware.perception.viz import TopView, draw_tags, draw_text_lines


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    ap.add_argument("--scale", type=float, default=0.6, help="camera window scale")
    args = ap.parse_args()

    cfg = ArenaConfig.load(args.config)
    tracker = RobotTracker(cfg)
    cam = LatestFrameCamera(cfg.camera_source)
    if not cam.wait_first_frame(10):
        raise SystemExit("No camera frames (check arena.json camera.source).")
    top = TopView(cfg.bounds)

    def on_click(event, u, v, *_):
        if event == cv2.EVENT_LBUTTONDOWN:
            x, y = top.to_floor(u, v)
            print(f"map click: x={x:.3f} y={y:.3f}")

    cv2.namedWindow("map")
    cv2.setMouseCallback("map", on_click)
    labels = {r.tag_id: f"robot {r.robot_id}" for r in cfg.robots.values()}
    last = -1
    while True:
        frame, t, fid = cam.read()
        if fid == last:
            time.sleep(0.005)
            continue
        last = fid
        poses = tracker.update(frame, t)
        now = time.monotonic()

        draw_tags(frame, tracker.last_tags, labels)
        draw_text_lines(frame, [f"{cam.fps:.1f} fps"])
        small = cv2.resize(frame, None, fx=args.scale, fy=args.scale)
        cv2.imshow("camera", small)

        m = top.blank()
        lines = []
        for rid in sorted(cfg.robots):
            p = poses.get(rid)
            if p is None:
                lines.append(f"robot {rid}: not seen")
                continue
            stale = p.age(now) > 0.4
            top.draw_robot(m, rid, p.x, p.y, p.theta, stale)
            lines.append(f"robot {rid}: x={p.x:.3f} y={p.y:.3f} th={math.degrees(p.theta):6.1f}"
                         f"{'  (LOST)' if stale else ''}")
        draw_text_lines(m, lines, origin=(10, 20))
        cv2.imshow("map", m)

        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("p"):
            print(" | ".join(lines))
    cam.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
