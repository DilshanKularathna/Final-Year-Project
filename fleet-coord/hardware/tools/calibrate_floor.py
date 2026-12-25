"""Calibrate the floor plane (needed later for people; not for robots).

Mark 6-9 measured points on the floor with tape (crosses), spread over the
whole arena. Click each cross in the camera window, then type its floor
coordinates in the terminal.

  python calibrate_floor.py

Keys: click = add point, u = undo, f = fit, s = save, q = quit.
"""

from __future__ import annotations

import argparse
import time

import cv2
import numpy as np

import _paths  # noqa: F401
from _paths import DEFAULT_CONFIG
from calibrate_tag_plane import ask_xy
from hardware.perception.arena_config import ArenaConfig
from hardware.perception.camera import LatestFrameCamera
from hardware.perception.localization import fit_plane
from hardware.perception.viz import draw_text_lines


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    args = ap.parse_args()

    cfg = ArenaConfig.load(args.config)
    cam = LatestFrameCamera(cfg.camera_source)
    if not cam.wait_first_frame(10):
        raise SystemExit("No camera frames (check arena.json camera.source).")

    img_pts, flr_pts = [], []
    clicked = []
    plane = None

    def on_mouse(event, u, v, *_):
        if event == cv2.EVENT_LBUTTONDOWN:
            clicked.append((u, v))

    cv2.namedWindow("calibrate_floor")
    cv2.setMouseCallback("calibrate_floor", on_mouse)
    last = -1
    while True:
        frame, _, fid = cam.read()
        if fid == last and not clicked:
            time.sleep(0.005)
            continue
        last = fid
        if clicked:
            u, v = clicked.pop()
            clicked.clear()
            xy = ask_xy(f"  Pixel ({u}, {v}): floor 'x y' in metres (blank = cancel): ")
            if xy is not None:
                img_pts.append([float(u), float(v)])
                flr_pts.append([xy[0], xy[1]])
                plane = None
        for p in img_pts:
            cv2.circle(frame, tuple(int(c) for c in p), 6, (255, 0, 255), 2)
        if plane is not None:
            for q in plane.to_image(np.array(flr_pts)):
                cv2.drawMarker(frame, tuple(int(c) for c in q), (0, 200, 255), cv2.MARKER_CROSS, 12, 2)
        lines = [f"points: {len(img_pts)}", "click a tape cross  u undo  f fit  s save  q quit"]
        if plane is not None:
            lines.append(f"fit error (rms): {plane.rms_m * 100:.1f} cm")
        draw_text_lines(frame, lines)
        cv2.imshow("calibrate_floor", frame)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        elif k == ord("u") and img_pts:
            img_pts.pop(); flr_pts.pop(); plane = None
        elif k in (ord("f"), ord("s")):
            if len(img_pts) < 4:
                print("Need at least 4 points (6-9 recommended).")
                continue
            plane = fit_plane(img_pts, flr_pts)
            print(f"Fit error (rms) {plane.rms_m * 100:.1f} cm")
            if k == ord("s"):
                cfg.floor = plane
                cfg.save()
                print(f"Saved floor plane to {args.config}")
    cam.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
