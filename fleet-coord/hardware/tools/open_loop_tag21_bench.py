"""Low-speed open-loop jog bench for Robo 1 while watching AprilTag 21.

No floor marks or tag-plane calibration are needed. Each key tap sends a
short fixed body-frame velocity pulse; the camera is used to confirm that
tag 21 remains visible, not to estimate a metric floor position.
"""

from __future__ import annotations

import argparse
import time

import cv2

import _paths  # noqa: F401
from _paths import DEFAULT_CONFIG
from hardware.perception.arena_config import ArenaConfig
from hardware.perception.camera import LatestFrameCamera
from hardware.perception.localization import TagDetector
from hardware.perception.viz import draw_tags, draw_text_lines
from hardware.smorphi_bridge.smorphi_link import SmorphiLink


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--config", default=str(DEFAULT_CONFIG))
    ap.add_argument("--camera-source", help="override the configured source, e.g. the local phone-camera /video stream")
    ap.add_argument("--speed", type=float, default=0.35, help="linear pulse speed m/s (firmware limit is 0.35)")
    ap.add_argument("--pulse", type=float, default=0.20, help="duration per key tap, seconds")
    ap.add_argument("--scale", type=float, default=0.65, help="camera window scale")
    args = ap.parse_args()
    if not 0 < args.speed <= 0.35:
        ap.error("--speed must be greater than 0 and at most 0.35 m/s (firmware linear limit)")
    if not 0.05 <= args.pulse <= 0.5:
        ap.error("--pulse must be between 0.05 and 0.5 seconds")

    cfg = ArenaConfig.load(args.config)
    if args.camera_source:
        cfg.camera_source = args.camera_source
    if 1 not in cfg.robots:
        raise SystemExit("Config has no robot 1 entry.")
    robot = cfg.robots[1]
    # Reuse the saved camera source and robot bridge details from arena.json.
    # The tag finder may have saved the dictionary without assigning an ID to
    # robot 1, so apply this bench's known tag identity in memory only.
    robot.tag_id = 21
    cfg.dictionary = "DICT_APRILTAG_36h11"

    print(f"Camera source: {cfg.camera_source}")
    input("Start the phone camera stream, then press Enter here to connect (Ctrl+C to cancel)... ")
    cam = LatestFrameCamera(cfg.camera_source)
    while not cam.wait_first_frame(3):
        answer = input("No frames yet. Start/restart the phone camera stream, then press Enter to retry (q to quit): ")
        if answer.strip().lower() == "q":
            cam.close()
            return 1
    link = SmorphiLink(1, robot.host, robot.port)
    detector = TagDetector(cfg.dictionary)

    pulse = (0.0, 0.0, 0.0)
    pulse_until = 0.0
    tag_seen_at = 0.0
    last_frame_id = -1
    last_send = 0.0
    estopped = False
    key_pulses = {
        ord("w"): (args.speed, 0.0, 0.0, "forward"),
        ord("s"): (-args.speed, 0.0, 0.0, "backward"),
        ord("a"): (0.0, args.speed, 0.0, "strafe left"),
        ord("d"): (0.0, -args.speed, 0.0, "strafe right"),
        ord("j"): (0.0, 0.0, 0.35, "rotate left"),
        ord("l"): (0.0, 0.0, -0.35, "rotate right"),
    }
    window = "Robo 1 / AprilTag 21 open-loop bench"
    cv2.namedWindow(window)

    try:
        print(f"Robo 1 -> {robot.host}:{robot.port}; tag 21 must stay visible.")
        print("W/S forward/back, A/D strafe, J/L rotate. Each tap is a short pulse.")
        print("SPACE stop, E e-stop, R release e-stop, Q quit.")
        while True:
            frame, _, frame_id = cam.read()
            now = time.monotonic()
            tags = {}
            if frame_id != last_frame_id and frame is not None:
                last_frame_id = frame_id
                tags = detector.detect(frame)
                if 21 in tags:
                    tag_seen_at = now
            visible = now - tag_seen_at <= 0.45

            if not visible or now >= pulse_until or estopped:
                pulse = (0.0, 0.0, 0.0)
            if now - last_send >= 0.05:
                link.send_velocity(*pulse)
                last_send = now

            if frame is not None:
                target_tags = {21: tags[21]} if 21 in tags else {}
                draw_tags(frame, target_tags, {21: "Robo 1 / tag 21"})
                active = "STOPPED" if pulse == (0.0, 0.0, 0.0) else "PULSE ACTIVE"
                telem = link.telemetry
                if telem:
                    link_text = (f"UDP {link.link_age_s():.1f}s applied=({telem.vx:.2f},"
                                 f"{telem.vy:.2f},{telem.w:.2f}) estop={telem.estop}")
                else:
                    link_text = "NO UDP TELEMETRY: check robots.1.host / Wi-Fi"
                draw_text_lines(frame, [
                    f"tag 21: {'VISIBLE' if visible else 'LOST'}  camera {cam.fps:.1f} fps",
                    f"Robo 1: {active}  {link_text}{'  E-STOP' if estopped else ''}",
                    "W/S forward/back  A/D strafe  J/L rotate",
                    "SPACE stop  E e-stop  R release  Q quit",
                ])
                shown = cv2.resize(frame, None, fx=args.scale, fy=args.scale)
                cv2.imshow(window, shown)

            key = cv2.waitKey(1) & 0xFF
            if key == ord("q"):
                break
            if key == ord(" "):
                pulse, pulse_until = (0.0, 0.0, 0.0), 0.0
                link.stop()
            elif key == ord("e"):
                estopped, pulse, pulse_until = True, (0.0, 0.0, 0.0), 0.0
                link.estop()
            elif key == ord("r") and estopped:
                estopped = False
                link.release_estop()
            elif key in key_pulses and not estopped:
                vx, vy, w, name = key_pulses[key]
                if not visible:
                    pulse, pulse_until = (0.0, 0.0, 0.0), 0.0
                    print("Tag 21 is not visible; motion blocked.")
                else:
                    pulse = (vx, vy, w)
                    pulse_until = now + args.pulse
                    if w:
                        print(f"{name} pulse: {args.pulse:.2f}s at {abs(w):.2f}rad/s")
                    else:
                        print(f"{name} pulse: {args.pulse:.2f}s at {args.speed:.2f}m/s")
            elif key == 27:
                break
    except KeyboardInterrupt:
        pass
    finally:
        try:
            link.stop()
            time.sleep(0.1)
        finally:
            link.close()
            cam.close()
            cv2.destroyAllWindows()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
