"""Tests for the laptop client against the mock robot (no hardware needed).

Run:  python -m pytest tests -v     (or: python tests/test_bridge_mock.py)
"""

from __future__ import annotations

import math
import sys
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "hardware" / "smorphi_bridge"))

from mock_robot import MockRobot, limit_velocity, MAX_LINEAR_SPEED  # noqa: E402
from smorphi_link import SmorphiLink, world_to_body  # noqa: E402

_port = [4300]


def start(loss: float = 0.0, latency_s: float = 0.0):
    _port[0] += 1
    robot = MockRobot(1, _port[0], loss=loss, latency_s=latency_s)
    threading.Thread(target=robot.run, daemon=True).start()
    link = SmorphiLink(1, "127.0.0.1", _port[0])
    return robot, link


def stream(link: SmorphiLink, vx, vy, w, seconds, hz=20.0):
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        link.send_velocity(vx, vy, w)
        time.sleep(1.0 / hz)


def test_forward_motion_integrates():
    robot, link = start()
    try:
        stream(link, 0.2, 0.0, 0.0, 1.0)
        x, y, _ = robot.pose()
        assert 0.17 < x < 0.23, x
        assert abs(y) < 0.01
    finally:
        link.close(); robot.close()


def test_strafe_left_is_positive_y():
    robot, link = start()
    try:
        stream(link, 0.0, 0.2, 0.0, 1.0)
        x, y, _ = robot.pose()
        assert 0.17 < y < 0.23 and abs(x) < 0.01, (x, y)
    finally:
        link.close(); robot.close()


def test_speed_is_clamped_and_flagged():
    robot, link = start()
    try:
        stream(link, 2.0, 0.0, 0.0, 0.5)
        time.sleep(0.15)
        t = link.telemetry
        assert t is not None
        assert abs(t.vx - MAX_LINEAR_SPEED) < 1e-3, t.vx
        assert t.clamped
    finally:
        link.close(); robot.close()


def test_wheel_desaturation_keeps_direction():
    # With limits raised, a fast diagonal+spin command must be scaled so the
    # fastest wheel is <= 1.1 m/s, keeping the vx:vy:w ratio.
    vx, vy, w, clamped = limit_velocity(0.8, 0.8, 3.0, max_lin=5.0)
    w = max(min(w, 1.5), -1.5)
    wheel_max = abs(vx) + abs(vy) + (0.05925 + 0.035) * abs(w)
    assert clamped
    assert wheel_max <= 1.1 + 1e-9
    assert abs(vx - vy) < 1e-9


def test_watchdog_stops_robot_when_commands_stop():
    robot, link = start()
    try:
        stream(link, 0.2, 0.0, 0.0, 0.5)
        time.sleep(0.5)                       # > 300 ms with no commands
        x1, _, _ = robot.pose()
        time.sleep(0.5)
        x2, _, _ = robot.pose()
        assert abs(x2 - x1) < 1e-6, "robot kept moving after commands stopped"
        assert link.telemetry.watchdog_stopped
    finally:
        link.close(); robot.close()


def test_estop_latches_until_release():
    robot, link = start()
    try:
        link.estop(); time.sleep(0.05)
        stream(link, 0.2, 0.0, 0.0, 0.5)
        x, _, _ = robot.pose()
        assert abs(x) < 1e-6, "moved while e-stopped"
        link.release_estop(); time.sleep(0.05)
        stream(link, 0.2, 0.0, 0.0, 0.5)
        x, _, _ = robot.pose()
        assert x > 0.05, "did not resume after release"
    finally:
        link.close(); robot.close()


def test_stale_packets_ignored():
    robot, link = start()
    try:
        link.send_velocity(0.2, 0, 0)         # seq 1
        time.sleep(0.05)
        link._seq = 0                          # next packet reuses seq 1 (stale)
        link.send_velocity(-0.2, 0, 0)
        time.sleep(0.05)
        assert robot.vx > 0, "stale packet was applied"
    finally:
        link.close(); robot.close()


def test_survives_packet_loss():
    # 10% loss each way: the 300 ms watchdog must not trip at 20 Hz.
    robot, link = start(loss=0.10)
    try:
        stream(link, 0.2, 0.0, 0.0, 2.0)
        x, _, _ = robot.pose()
        assert x > 0.33, f"motion interrupted by loss, x={x:.3f}"
    finally:
        link.close(); robot.close()


def test_ping_measures_latency():
    robot, link = start(latency_s=0.02)
    try:
        for _ in range(20):
            link.ping(); time.sleep(0.03)
        time.sleep(0.1)
        s = link.rtt_stats_ms()
        assert s["n"] >= 18
        assert 15 < s["median"] < 60, s
    finally:
        link.close(); robot.close()


def test_world_to_body():
    # Robot facing +y (90 deg). Moving +y in the world is "forward" for it.
    bx, by = world_to_body(0.0, 1.0, math.pi / 2)
    assert abs(bx - 1.0) < 1e-9 and abs(by) < 1e-9
    # Moving -x in the world is "left" for it.
    bx, by = world_to_body(-1.0, 0.0, math.pi / 2)
    assert abs(bx) < 1e-9 and abs(by - 1.0) < 1e-9


if __name__ == "__main__":
    tests = [v for k, v in dict(globals()).items() if k.startswith("test_")]
    failed = 0
    for t in tests:
        try:
            t(); print(f"PASS {t.__name__}")
        except AssertionError as e:
            failed += 1; print(f"FAIL {t.__name__}: {e}")
    sys.exit(1 if failed else 0)
