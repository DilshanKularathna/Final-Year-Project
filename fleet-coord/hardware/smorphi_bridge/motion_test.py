"""Bench tests for one Smorphi over Wi-Fi.

Examples
  # check the link and measure latency (robot does not move)
  python motion_test.py --host 192.168.50.101 latency --seconds 20

  # drive a square: forward, left, back, right
  python motion_test.py --host 192.168.50.101 square --speed 0.15 --seg 2

  # spin in place
  python motion_test.py --host 192.168.50.101 rotate --rate 0.8 --seconds 4

  # speed calibration: drives, then asks you for the distance you measured
  python motion_test.py --host 192.168.50.101 calib --axis x --speed 0.15 --seconds 3

  # against the mock robot
  python mock_robot.py --port 4211 &
  python motion_test.py --host 127.0.0.1 --port 4211 square

FIRST RUN: put the robot on a stand with its wheels off the ground.
Ctrl+C stops the robot at any time (and the robot stops by itself
~0.3 s after commands stop arriving).
"""

from __future__ import annotations

import argparse
import math
import sys
import time

from smorphi_link import SmorphiLink

RATE_HZ = 20.0


def drive(link: SmorphiLink, vx: float, vy: float, w: float, seconds: float,
          ping: bool = True) -> None:
    """Send a constant body-frame velocity at RATE_HZ for `seconds`."""
    period = 1.0 / RATE_HZ
    t_end = time.monotonic() + seconds
    next_t = time.monotonic()
    i = 0
    while time.monotonic() < t_end:
        link.send_velocity(vx, vy, w)
        if ping and i % 2 == 0:
            link.ping()
        i += 1
        next_t += period
        time.sleep(max(0.0, next_t - time.monotonic()))


def pause(link: SmorphiLink, seconds: float) -> None:
    drive(link, 0.0, 0.0, 0.0, seconds)


def report(link: SmorphiLink) -> None:
    t = link.telemetry
    if t is None:
        print("No telemetry received. Check the IP, that the laptop and robot "
              "are on the same network, and that the firmware is running.")
    else:
        print(f"Telemetry: rssi={t.rssi} dBm, ir_bits={t.ir_bits:06b}, "
              f"watchdog={t.watchdog_stopped}, estop={t.estop}, "
              f"clamped={t.clamped}, age={link.link_age_s():.2f}s")
    s = link.rtt_stats_ms()
    if s.get("n"):
        print(f"Round-trip: n={s['n']} lost={s['lost']} min={s['min']:.1f} "
              f"median={s['median']:.1f} p95={s['p95']:.1f} max={s['max']:.1f} ms")
    else:
        print(f"Round-trip: no ping replies (lost={s.get('lost', 0)})")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", required=True)
    ap.add_argument("--port", type=int, default=4210)
    ap.add_argument("--id", type=int, default=1)
    sub = ap.add_subparsers(dest="cmd", required=True)

    p = sub.add_parser("latency", help="ping only, robot stays still")
    p.add_argument("--seconds", type=float, default=10)

    p = sub.add_parser("square", help="forward, left, back, right")
    p.add_argument("--speed", type=float, default=0.15)
    p.add_argument("--seg", type=float, default=2.0, help="seconds per side")

    p = sub.add_parser("rotate", help="spin in place")
    p.add_argument("--rate", type=float, default=0.8, help="rad/s")
    p.add_argument("--seconds", type=float, default=4)

    p = sub.add_parser("calib", help="drive straight, then enter measured distance")
    p.add_argument("--axis", choices=["x", "y"], default="x",
                   help="x = forward, y = sideways (left)")
    p.add_argument("--speed", type=float, default=0.15)
    p.add_argument("--seconds", type=float, default=3.0)

    args = ap.parse_args()
    link = SmorphiLink(args.id, args.host, args.port)

    try:
        pause(link, 0.5)  # establish the link, get first telemetry
        if args.cmd == "latency":
            pause(link, args.seconds)

        elif args.cmd == "square":
            for name, vx, vy in [("forward", args.speed, 0), ("left", 0, args.speed),
                                 ("back", -args.speed, 0), ("right", 0, -args.speed)]:
                print(f"{name} {args.speed} m/s for {args.seg} s")
                drive(link, vx, vy, 0.0, args.seg)
                pause(link, 0.5)

        elif args.cmd == "rotate":
            print(f"rotate {args.rate} rad/s for {args.seconds} s "
                  f"(expected {math.degrees(args.rate * args.seconds):.0f} deg)")
            drive(link, 0.0, 0.0, args.rate, args.seconds)

        elif args.cmd == "calib":
            vx, vy = (args.speed, 0.0) if args.axis == "x" else (0.0, args.speed)
            expected = args.speed * args.seconds
            print(f"Driving {args.axis} at {args.speed} m/s for {args.seconds} s "
                  f"(commanded distance {expected:.3f} m). Mark the start position.")
            time.sleep(2.0)
            drive(link, vx, vy, 0.0, args.seconds)
            link.stop()
            measured = float(input("Measured distance in metres: "))
            print(f"Actual/commanded ratio = {measured / expected:.3f} "
                  f"(1.0 is perfect; record this per robot and per axis)")

        link.stop()
        time.sleep(0.3)
        report(link)
        return 0

    except KeyboardInterrupt:
        print("\nInterrupted, stopping robot")
        return 1
    finally:
        link.close()


if __name__ == "__main__":
    sys.exit(main())
