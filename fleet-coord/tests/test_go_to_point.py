"""Closed-loop tests: FleetDriver + GoToPoint controller + UDP links + mock
robots, with a fake camera that delivers poses late and noisy.

Mock robots are made deliberately imperfect, like the real Smorphi:
  - 20 % slower than commanded (open-loop motors)
  - dead zone: wheel speeds below 0.03 m/s don't move the robot
Fake camera: 150 ms latency, 3 mm position noise, 0.5 deg heading noise.
"""

from __future__ import annotations

import math
import random
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "hardware" / "smorphi_bridge"))

from core.control.go_to_point import GoToPoint, GoToPointParams  # noqa: E402
from hardware.fleet_driver import FleetDriver  # noqa: E402
from mock_robot import MockRobot  # noqa: E402
from smorphi_link import SmorphiLink  # noqa: E402

BOUNDS = (0.0, 3.0, 0.0, 2.0)
_port = [4400]


@dataclass
class Pose:
    x: float
    y: float
    theta: float
    t: float


class FakeCamera:
    """Samples the mock robots' true poses at 25 fps; returns each pose
    `latency` seconds late, with noise."""

    def __init__(self, robots: dict[int, MockRobot], latency=0.15, pos_noise=0.003,
                 ang_noise=math.radians(0.5), fps=25.0, seed=0):
        self.robots, self.latency = robots, latency
        self.pos_noise, self.ang_noise = pos_noise, ang_noise
        self.hist = {rid: deque(maxlen=200) for rid in robots}
        self.hidden: set[int] = set()
        self.rng = random.Random(seed)
        self.running = True
        threading.Thread(target=self._loop, args=(1.0 / fps,), daemon=True).start()

    def _loop(self, period):
        while self.running:
            now = time.monotonic()
            for rid, r in self.robots.items():
                x, y, th = r.pose()
                self.hist[rid].append(Pose(x + self.rng.gauss(0, self.pos_noise),
                                           y + self.rng.gauss(0, self.pos_noise),
                                           th + self.rng.gauss(0, self.ang_noise), now))
            time.sleep(period)

    def poses(self) -> dict[int, Pose | None]:
        now = time.monotonic()
        out = {}
        for rid, h in self.hist.items():
            ready = [p for p in h if p.t <= now - self.latency]
            out[rid] = None if (rid in self.hidden or not ready) else ready[-1]
        return out


def make_fleet(starts: dict[int, tuple], speed_scale=0.8, deadzone=0.03):
    robots, links = {}, {}
    for rid, (x, y, th) in starts.items():
        _port[0] += 1
        r = MockRobot(rid, _port[0], speed_scale=speed_scale, deadzone=deadzone)
        r.set_pose(x, y, th)
        threading.Thread(target=r.run, daemon=True).start()
        robots[rid] = r
        links[rid] = SmorphiLink(rid, "127.0.0.1", _port[0])
    return robots, links


def run(driver, cam, seconds, until=None, hz=20.0):
    t_end = time.monotonic() + seconds
    while time.monotonic() < t_end:
        driver.step(cam.poses(), time.monotonic())
        if until and until():
            return True
        time.sleep(1.0 / hz)
    return False


def shutdown(robots, links, cam, driver):
    cam.running = False
    driver.close()
    for l in links.values():
        l.close()
    for r in robots.values():
        r.close()


# ---- pure controller ------------------------------------------------------
def test_controller_arrives_and_holds():
    c = GoToPoint()
    cmd = c.step(0.0, 0.0, 0.0, 1.0, 0.0, 0.0)
    assert not cmd.arrived and cmd.vx > 0 and abs(cmd.vy) < 1e-9
    assert c.step(0.99, 0.0, 0.0, 1.0, 0.0, 0.0).arrived          # within 3 cm
    assert c.step(1.04, 0.0, 0.0, 1.0, 0.0, 0.0).arrived          # hysteresis: still arrived
    assert not c.step(1.10, 0.0, 0.0, 1.0, 0.0, 0.0).arrived      # pushed away: restarts


def test_controller_body_frame_and_speed_floor():
    c = GoToPoint(GoToPointParams(v_min=0.04))
    # Robot facing +y; target to world +x is to the robot's RIGHT (-vy body).
    cmd = c.step(0.0, 0.0, math.pi / 2, 1.0, 0.0, math.pi / 2)
    assert abs(cmd.vx) < 1e-9 and cmd.vy < 0
    # Close to the goal the speed never drops below the dead-zone floor.
    cmd = c.step(0.95, 0.0, 0.0, 1.0, 0.0, 0.0)
    assert math.hypot(cmd.vx, cmd.vy) >= 0.04 - 1e-9


# ---- closed loop over UDP ------------------------------------------------
def test_reaches_target_despite_latency_slow_motors_and_deadzone():
    robots, links = make_fleet({1: (0.5, 0.5, math.radians(20))})
    cam = FakeCamera(robots)
    driver = FleetDriver(links, BOUNDS)
    try:
        time.sleep(0.3)
        driver.set_target(1, 2.2, 1.4, math.radians(20))
        t0 = time.monotonic()
        ok = run(driver, cam, 30, until=lambda: driver.slots[1].status == "arrived")
        elapsed = time.monotonic() - t0
        run(driver, cam, 1.0)          # hold position
        x, y, th = robots[1].pose()
        err = math.hypot(x - 2.2, y - 1.4)
        print(f"\n  1.92 m move: arrived={ok} in {elapsed:.1f} s, final error {err * 100:.1f} cm,"
              f" heading {math.degrees(th):.1f} deg")
        assert ok and err < 0.045
        assert abs(math.degrees(th) - 20) < 8
    finally:
        shutdown(robots, links, cam, driver)


def test_turn_in_place():
    robots, links = make_fleet({1: (1.5, 1.0, 0.0)})
    cam = FakeCamera(robots)
    driver = FleetDriver(links, BOUNDS)
    try:
        time.sleep(0.3)
        driver.set_target(1, 1.5, 1.0, math.radians(90))
        ok = run(driver, cam, 15, until=lambda: driver.slots[1].status == "arrived")
        x, y, th = robots[1].pose()
        print(f"\n  turn 90 deg: arrived={ok}, heading {math.degrees(th):.1f} deg,"
              f" drift {math.hypot(x - 1.5, y - 1.0) * 100:.1f} cm")
        assert ok and abs(math.degrees(th) - 90) < 8
    finally:
        shutdown(robots, links, cam, driver)


def test_stops_when_tag_is_lost():
    robots, links = make_fleet({1: (0.5, 1.0, 0.0)})
    cam = FakeCamera(robots)
    driver = FleetDriver(links, BOUNDS)
    try:
        time.sleep(0.3)
        driver.set_target(1, 2.5, 1.0, 0.0)
        run(driver, cam, 1.5)
        cam.hidden.add(1)                     # tag disappears (occluded)
        run(driver, cam, 0.6)
        x1 = robots[1].pose()[0]
        run(driver, cam, 1.0)
        x2 = robots[1].pose()[0]
        assert driver.slots[1].status == "lost"
        assert abs(x2 - x1) < 0.005, "kept moving with no camera pose"
    finally:
        shutdown(robots, links, cam, driver)


def test_two_robots_do_not_drive_into_each_other():
    robots, links = make_fleet({1: (0.8, 1.0, 0.0), 2: (2.2, 1.0, math.pi)})
    cam = FakeCamera(robots)
    driver = FleetDriver(links, BOUNDS, min_separation_m=0.30)
    try:
        time.sleep(0.3)
        driver.set_target(1, 2.2, 1.0, 0.0)       # head-on swap
        driver.set_target(2, 0.8, 1.0, math.pi)
        closest = 9.0
        t_end = time.monotonic() + 10
        while time.monotonic() < t_end:
            driver.step(cam.poses(), time.monotonic())
            (x1, y1, _), (x2, y2, _) = robots[1].pose(), robots[2].pose()
            closest = min(closest, math.hypot(x1 - x2, y1 - y2))
            time.sleep(0.05)
        print(f"\n  head-on: closest approach {closest * 100:.1f} cm, statuses "
              f"{driver.slots[1].status}/{driver.slots[2].status}")
        assert closest > 0.22            # robot bodies are ~0.17 m across
        assert "blocked" in (driver.slots[1].status, driver.slots[2].status)
    finally:
        shutdown(robots, links, cam, driver)


def test_log_file_written(tmp_path=None):
    import tempfile
    tmp = Path(tmp_path or tempfile.mkdtemp())
    robots, links = make_fleet({1: (1.0, 1.0, 0.0)})
    cam = FakeCamera(robots)
    log = tmp / "run.csv"
    driver = FleetDriver(links, BOUNDS, log_path=log)
    try:
        time.sleep(0.3)
        driver.set_target(1, 1.3, 1.0, 0.0)
        run(driver, cam, 1.0)
    finally:
        shutdown(robots, links, cam, driver)
    rows = log.read_text().strip().splitlines()
    assert rows[0].startswith("t,robot,x,y,theta") and len(rows) > 10


if __name__ == "__main__":
    tests = [v for k, v in dict(globals()).items() if k.startswith("test_")]
    failed = 0
    for t in tests:
        try:
            t(); print(f"PASS {t.__name__}")
        except AssertionError as e:
            failed += 1; print(f"FAIL {t.__name__}: {e}")
    sys.exit(1 if failed else 0)
