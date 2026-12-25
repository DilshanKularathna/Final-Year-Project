"""Step 2: calibrate the plane of the robot tags (needed for robot poses).

Place a robot (tag stuck in the CENTRE of its top) on measured floor points,
one at a time, and let the camera record where its tag appears. 6-9 points
spread over the whole arena, including the corners, works well.

  python calibrate_tag_plane.py --tag 0

Keys: SPACE = record the robot at this point (then type "x y" in the
terminal), u = undo last, f = fit and show the error, s = save, q = quit.

Tip: tape a robot-sized square outline (about 17 x 17 cm) around each
measured point so you can place the robot centred on it quickly.
"""

from __future__ import annotations

import argparse
import time

import cv2
import numpy as np

import _paths  # noqa: F401
from _paths import DEFAULT_CONFIG
from hardware.perception.arena_config import ArenaConfig
from hardware.perception.camera import LatestFrameCamera
from hardware.perception.localization import TagDetector, fit_plane, tag_center_px
from hardware.perception.viz import draw_tags, draw_text_lines


def ask_xy(prompt: str):
    while True:
        s = input(prompt).strip()
        if not s:
            return None
        try:
            x, y = (float(v) for v in s.replace(",", " ").split())
            return x, y
        except ValueError:
            print("  type two numbers, e.g.  0.5 1.0")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    ap.add_argument("--tag", type=int, help="tag id to use (default: robot 1's tag)")
    ap.add_argument("--frames", type=int, default=15, help="frames averaged per point")
    args = ap.parse_args()

    cfg = ArenaConfig.load(args.config)
    tag_id = args.tag if args.tag is not None else cfg.robots[min(cfg.robots)].tag_id
    det = TagDetector(cfg.dictionary)
    cam = LatestFrameCamera(cfg.camera_source)
    if not cam.wait_first_frame(10):
        raise SystemExit("No camera frames (check arena.json camera.source).")

    img_pts, flr_pts = [], []
    if cfg.tag_plane:
        img_pts = list(cfg.tag_plane.image_points)
        flr_pts = list(cfg.tag_plane.floor_points)
        print(f"Loaded {len(img_pts)} existing points (u to remove, or keep adding).")
    plane = None
    last = -1
    print(f"Using tag {tag_id} ({cfg.dictionary}).")

    while True:
        frame, _, fid = cam.read()
        if fid == last:
            time.sleep(0.005)
            continue
        last = fid
        tags = det.detect(frame)
        draw_tags(frame, {k: v for k, v in tags.items() if k == tag_id})
        for p in img_pts:
            cv2.circle(frame, tuple(int(v) for v in p), 6, (255, 0, 255), 2)
        if plane is not None:  # show where the fitted plane puts each measured point
            for q in plane.to_image(np.array(flr_pts)):
                cv2.drawMarker(frame, tuple(int(v) for v in q), (0, 200, 255), cv2.MARKER_CROSS, 12, 2)
        lines = [f"points: {len(img_pts)}   tag {tag_id}: {'visible' if tag_id in tags else 'NOT visible'}",
                 "SPACE record  u undo  f fit  s save  q quit"]
        if plane is not None:
            lines.append(f"fit error (rms): {plane.rms_m * 100:.1f} cm")
        draw_text_lines(frame, lines)
        cv2.imshow("calibrate_tag_plane", frame)
        k = cv2.waitKey(1) & 0xFF

        if k == ord("q"):
            break
        elif k == ord(" "):
            centers = []
            t_end = time.monotonic() + 3.0
            seen = -1
            while len(centers) < args.frames and time.monotonic() < t_end:
                f2, _, i2 = cam.read()
                if i2 == seen:
                    time.sleep(0.005)
                    continue
                seen = i2
                t2 = det.detect(f2)
                if tag_id in t2:
                    centers.append(tag_center_px(t2[tag_id]))
            if len(centers) < 5:
                print("Tag not seen reliably. Check the robot is in view and the tag is flat.")
                continue
            c = np.median(np.array(centers), axis=0)
            spread = np.max(np.linalg.norm(np.array(centers) - c, axis=1))
            print(f"Recorded tag centre at pixel ({c[0]:.1f}, {c[1]:.1f}), "
                  f"jitter {spread:.1f} px over {len(centers)} frames")
            xy = ask_xy("  Floor position of the robot centre, 'x y' in metres (blank = cancel): ")
            if xy is None:
                continue
            img_pts.append([float(c[0]), float(c[1])])
            flr_pts.append([xy[0], xy[1]])
            plane = None
        elif k == ord("u") and img_pts:
            img_pts.pop(); flr_pts.pop(); plane = None
            print(f"Removed last point; {len(img_pts)} left.")
        elif k in (ord("f"), ord("s")):
            if len(img_pts) < 4:
                print("Need at least 4 points (6-9 recommended).")
                continue
            plane = fit_plane(img_pts, flr_pts)
            res = plane.to_floor(np.array(img_pts)) - np.array(flr_pts)
            print(f"Fit error (rms) {plane.rms_m * 100:.1f} cm. Per point:")
            for (fx, fy), r in zip(flr_pts, res):
                print(f"  ({fx:.2f}, {fy:.2f}) off by {np.linalg.norm(r) * 100:.1f} cm")
            if plane.rms_m > 0.03:
                print("  Above 3 cm: re-check the worst points (placement or typo).")
            if k == ord("s"):
                cfg.tag_plane = plane
                cfg.save()
                print(f"Saved tag plane to {args.config}")
    cam.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
