"""Step 1: check the phone stream and find out which ArUco dictionary and IDs
your printed tags use.

  python find_tags.py --source http://<phone-ip>:8080/video
  python find_tags.py --image photo_of_tags.jpg       # works on a photo too

Keys in the window: d = scan all dictionaries on the current frame,
s = save the found dictionary into arena.json, q = quit.
"""

from __future__ import annotations

import argparse
import time

import cv2

import _paths  # noqa: F401
from _paths import DEFAULT_CONFIG
from hardware.perception.camera import LatestFrameCamera
from hardware.perception.localization import TagDetector, find_dictionary
from hardware.perception.viz import draw_tags, draw_text_lines


def report(found):
    if not found:
        print("No tags found in any dictionary. Check focus, lighting, and that "
              "the tag has a white border around it.")
    for name, ids in found:
        print(f"  {name}: ids {ids}")
    if found:
        print(f"Use the first one listed: {found[0][0]} (larger dictionaries of the "
              "same family also match the same tags)")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--source", help="camera source (default: from arena.json)")
    ap.add_argument("--image", help="test on a still image instead")
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    args = ap.parse_args()

    if args.image:
        img = cv2.imread(args.image)
        if img is None:
            raise SystemExit(f"cannot read {args.image}")
        report(find_dictionary(img))
        return

    source = args.source
    if source is None:
        from hardware.perception.arena_config import ArenaConfig
        source = ArenaConfig.load(args.config).camera_source
    cam = LatestFrameCamera(source)
    print(f"Opening {source} ...")
    if not cam.wait_first_frame(10):
        raise SystemExit("No frames. Check the phone app is streaming, the URL, "
                         "and that laptop and phone are on the same network.")

    detector, found = None, []
    last_id = -1
    while True:
        frame, _, fid = cam.read()
        if fid == last_id:
            time.sleep(0.005)
            continue
        last_id = fid
        h, w = frame.shape[:2]
        lines = [f"{w}x{h}  {cam.fps:.1f} fps", "d: scan dictionaries  s: save  q: quit"]
        if detector is not None:
            tags = detector.detect(frame)
            draw_tags(frame, tags)
            lines.append(f"{detector.dictionary_name}: {sorted(tags) or 'none visible'}")
        draw_text_lines(frame, lines)
        cv2.imshow("find_tags", frame)
        k = cv2.waitKey(1) & 0xFF
        if k == ord("q"):
            break
        if k == ord("d"):
            found = find_dictionary(frame)
            report(found)
            if found:
                detector = TagDetector(found[0][0])
        if k == ord("s") and found:
            from hardware.perception.arena_config import ArenaConfig
            cfg = ArenaConfig.load(args.config)
            cfg.dictionary = found[0][0]
            cfg.save()
            print(f"Saved dictionary {found[0][0]} to {args.config}")
    cam.close()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
