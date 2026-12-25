"""Step 5: click on the map, the selected robot drives there using the camera.

  python go_to_point.py                 # all robots in arena.json
  python go_to_point.py --robots 1      # just one
  python go_to_point.py --speed 0.10    # slower for first runs

Map window:
  left click   = send the selected robot there, keeping its current heading
  right click  = turn the selected robot to face the clicked point
  1-4          = select robot
  SPACE        = stop all robots (clears targets)
  e / r        = latched emergency stop all / release
  q            = quit (robots stop)

Every run is logged to logs/go_to_point_<time>.csv (pose, target, command,
status at ~20 Hz) for plotting step responses and errors later.
"""

from __future__ import annotations

import argparse
import math
import time

import cv2

import _paths  # noqa: F401
from _paths import DEFAULT_CONFIG, ROOT
from core.control.go_to_point import GoToPointParams
from hardware.fleet_driver import FleetDriver, default_log_path
from hardware.perception.arena_config import ArenaConfig
from hardware.perception.camera import LatestFrameCamera
from hardware.perception.tracker import RobotTracker
from hardware.perception.viz import TopView, draw_tags, draw_text_lines
from hardware.smorphi_bridge.smorphi_link import SmorphiLink


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    ap.add_argument("--robots", type=int, nargs="*", help="robot ids (default: all)")
    ap.add_argument("--speed", type=float, default=0.15, help="max speed m/s")
    ap.add_argument("--scale", type=float, default=0.5, help="camera window scale")
    ap.add_argument("--rate", type=float, default=20.0, help="control rate Hz")
    args = ap.parse_args()

    cfg = ArenaConfig.load(args.config)
    ids = args.robots or sorted(cfg.robots)
    tracker = RobotTracker(cfg)
    cam = LatestFrameCamera(cfg.camera_source)
    if not cam.wait_first_frame(10):
        raise SystemExit("No camera frames (check arena.json camera.source).")

    links = {rid: SmorphiLink(rid, cfg.robots[rid].host, cfg.robots[rid].port) for rid in ids}
    log_path = default_log_path(ROOT)
    driver = FleetDriver(links, cfg.bounds, GoToPointParams(v_max=args.speed), log_path=log_path)
    print(f"Logging to {log_path}")

    top = TopView(cfg.bounds)
    selected = [ids[0]]
    clicks = []

    def on_mouse(event, u, v, *_):
        if event in (cv2.EVENT_LBUTTONDOWN, cv2.EVENT_RBUTTONDOWN):
            clicks.append((event, *top.to_floor(u, v)))

    cv2.namedWindow("map")
    cv2.setMouseCallback("map", on_mouse)
    labels = {cfg.robots[r].tag_id: f"robot {r}" for r in ids}
    period = 1.0 / args.rate
    next_t = time.monotonic()
    last_fid = -1
    estopped = False

    try:
        while True:
            frame, t_frame, fid = cam.read()
            if fid != last_fid:
                last_fid = fid
                tracker.update(frame, t_frame)
            now = time.monotonic()
            poses = {rid: tracker.poses.get(rid) for rid in ids}

            # Clicks -> targets.
            while clicks:
                ev, x, y = clicks.pop(0)
                rid = selected[0]
                p = poses.get(rid)
                x0, x1, y0, y1 = cfg.bounds
                if not (x0 + 0.08 <= x <= x1 - 0.08 and y0 + 0.08 <= y <= y1 - 0.08):
                    print("Target outside the arena (keep 8 cm from the edges).")
                    continue
                if p is None:
                    print(f"Robot {rid} not seen yet.")
                    continue
                if ev == cv2.EVENT_LBUTTONDOWN:
                    driver.set_target(rid, x, y, p.theta)
                    print(f"robot {rid} -> ({x:.2f}, {y:.2f})")
                else:
                    face = math.atan2(y - p.y, x - p.x)
                    driver.set_target(rid, p.x, p.y, face)
                    print(f"robot {rid} turn to {math.degrees(face):.0f} deg")

            if now >= next_t:
                next_t += period
                if next_t < now:
                    next_t = now + period
                if not estopped:
                    driver.step(poses, now)

            # Drawing (camera frame drawn only when new).
            m = top.blank()
            lines = [f"selected: robot {selected[0]}   camera {cam.fps:.0f} fps"
                     f"{'   E-STOP' if estopped else ''}"]
            for rid in ids:
                s = driver.slots[rid]
                p = poses.get(rid)
                if p is not None:
                    top.draw_robot(m, rid, p.x, p.y, p.theta, now - p.t > 0.4)
                if s.target is not None:
                    top.draw_target(m, s.target.x, s.target.y)
                age = "" if p is None else f" age {1000 * (now - p.t):.0f} ms"
                link_txt = f" link {links[rid].link_age_s():.1f}s" if links[rid].telemetry else " no link"
                st = f"blocked by {s.blocked_by} (click it aside)" if s.status == "blocked" else s.status
                lines.append(f"robot {rid}: {st}{age}{link_txt}")
            draw_text_lines(m, lines, origin=(10, 20))
            cv2.imshow("map", m)
            if frame is not None:
                draw_tags(frame, tracker.last_tags, labels)
                small = cv2.resize(frame, None, fx=args.scale, fy=args.scale)
                cv2.imshow("camera", small)

            k = cv2.waitKey(1) & 0xFF
            if k == ord("q"):
                break
            if ord("1") <= k <= ord("9") and (k - ord("0")) in ids:
                selected[0] = k - ord("0")
            if k == ord(" "):
                driver.stop_all()
                print("stop all")
            if k == ord("e"):
                estopped = True
                for l in links.values():
                    l.estop()
                driver.stop_all()
                print("E-STOP (press r to release)")
            if k == ord("r") and estopped:
                estopped = False
                for l in links.values():
                    l.release_estop()
                print("released")
            time.sleep(0.002)
    finally:
        driver.close()
        for l in links.values():
            l.close()
        cam.close()
        cv2.destroyAllWindows()
        print(f"Log saved: {log_path}")


if __name__ == "__main__":
    main()
