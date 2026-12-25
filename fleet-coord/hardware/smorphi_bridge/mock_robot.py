"""Fake Smorphi that speaks the same UDP protocol as the firmware.

Use it to develop and test laptop-side code without hardware:
    python mock_robot.py --id 1 --port 4211
then point robots.json at "127.0.0.1:4211".

It copies the firmware's safety logic (speed clamp, wheel desaturation,
command watchdog, latched e-stop) and integrates a pose so you can see where
the robot "went". Optional packet loss and latency let you check that the
laptop code copes with a bad Wi-Fi link.
"""

from __future__ import annotations

import argparse
import math
import random
import socket
import threading
import time

# Keep these in sync with firmware/smorphi_udp_bridge/config.h
CMD_TIMEOUT_S = 0.300
MAX_LINEAR_SPEED = 0.35
MAX_ANGULAR_SPEED = 1.50
MAX_WHEEL_SPEED = 1.10
L_SUM = 0.05925 + 0.035
TELEMETRY_PERIOD_S = 0.100


def limit_velocity(vx: float, vy: float, w: float,
                   max_lin: float = MAX_LINEAR_SPEED) -> tuple[float, float, float, bool]:
    """Same clamping as the firmware's applyVelocity()."""
    clamped = False
    if abs(vx) < 0.002:
        vx = 0.0
    if abs(vy) < 0.002:
        vy = 0.0
    if abs(w) < 0.005:
        w = 0.0
    lin = math.hypot(vx, vy)
    if lin > max_lin:
        s = max_lin / lin
        vx, vy, clamped = vx * s, vy * s, True
    if abs(w) > MAX_ANGULAR_SPEED:
        w, clamped = math.copysign(MAX_ANGULAR_SPEED, w), True
    wheel_max = abs(vx) + abs(vy) + L_SUM * abs(w)
    if wheel_max > MAX_WHEEL_SPEED:
        s = MAX_WHEEL_SPEED / wheel_max
        vx, vy, w, clamped = vx * s, vy * s, w * s, True
    return vx, vy, w, clamped


class MockRobot:
    def __init__(self, robot_id: int, port: int, loss: float = 0.0,
                 latency_s: float = 0.0, verbose: bool = False,
                 speed_scale: float = 1.0, deadzone: float = 0.0):
        self.robot_id = robot_id
        # Real Smorphi motors are open-loop: actual speed differs from the
        # command (speed_scale), and tiny wheel speeds don't move it at all
        # (deadzone, m/s of the fastest wheel).
        self.speed_scale = speed_scale
        self.deadzone = deadzone
        self.loss = loss
        self.latency_s = latency_s
        self.verbose = verbose
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.sock.settimeout(0.01)

        self.x = self.y = self.theta = 0.0
        self.vx = self.vy = self.w = 0.0
        self.last_seq = 0
        self.have_seq = False
        self.last_cmd_t = 0.0
        self.watchdog_stopped = True
        self.estop = False
        self.clamped = False
        self.pc_addr = None
        self.lock = threading.Lock()
        self.running = True

    # ---- protocol -------------------------------------------------------
    def handle(self, text: str, addr) -> None:
        self.pc_addr = addr
        parts = text.split()
        if not parts:
            return
        kind = parts[0]
        if kind == "V" and len(parts) == 5:
            seq = int(parts[1])
            if self.have_seq and seq <= self.last_seq:
                return
            self.last_seq, self.have_seq = seq, True
            self.last_cmd_t = time.monotonic()
            self.watchdog_stopped = False
            if self.estop:
                return
            vx, vy, w = (float(p) for p in parts[2:])
            self.vx, self.vy, self.w, self.clamped = limit_velocity(vx, vy, w)
        elif kind == "S":
            self.vx = self.vy = self.w = 0.0
        elif kind == "E":
            self.estop = True
            self.vx = self.vy = self.w = 0.0
        elif kind == "R":
            self.estop = False
        elif kind == "P" and len(parts) == 2:
            self.send(f"A {self.robot_id} {parts[1]}\n")

    def send(self, msg: str) -> None:
        if self.pc_addr is None or random.random() < self.loss:
            return
        if self.latency_s > 0:
            threading.Timer(self.latency_s, self._sendto, (msg, self.pc_addr)).start()
        else:
            self._sendto(msg, self.pc_addr)

    def _sendto(self, msg: str, addr) -> None:
        try:
            self.sock.sendto(msg.encode(), addr)
        except OSError:      # socket already closed
            pass

    def telemetry(self) -> str:
        flags = (1 if self.watchdog_stopped else 0) | (2 if self.estop else 0) \
            | (4 if self.clamped else 0)
        return (f"T {self.robot_id} {self.last_seq} 0 {flags} -50 "
                f"{int(time.monotonic() * 1000)} {self.vx:.3f} {self.vy:.3f} {self.w:.3f}\n")

    # ---- main loop --------------------------------------------------------
    def run(self) -> None:
        last = time.monotonic()
        last_telem = last
        last_print = last
        while self.running:
            try:
                data, addr = self.sock.recvfrom(256)
                if random.random() >= self.loss:   # simulate incoming loss too
                    with self.lock:
                        self.handle(data.decode("ascii", errors="ignore"), addr)
            except socket.timeout:
                pass
            except OSError:      # socket closed by close()
                break
            now = time.monotonic()
            dt = now - last
            last = now
            with self.lock:
                if not self.watchdog_stopped and now - self.last_cmd_t > CMD_TIMEOUT_S:
                    self.vx = self.vy = self.w = 0.0
                    self.watchdog_stopped = True
                    self.have_seq = False
                # integrate body-frame velocity into a world pose
                wheel = abs(self.vx) + abs(self.vy) + L_SUM * abs(self.w)
                k = 0.0 if wheel < self.deadzone else self.speed_scale
                vx, vy, w = self.vx * k, self.vy * k, self.w * k
                c, s = math.cos(self.theta), math.sin(self.theta)
                self.x += (c * vx - s * vy) * dt
                self.y += (s * vx + c * vy) * dt
                self.theta = math.atan2(math.sin(self.theta + w * dt),
                                        math.cos(self.theta + w * dt))
                if now - last_telem >= TELEMETRY_PERIOD_S:
                    last_telem = now
                    self.send(self.telemetry())
                if self.verbose and now - last_print >= 0.5:
                    last_print = now
                    print(f"[mock {self.robot_id}] x={self.x:+.3f} y={self.y:+.3f} "
                          f"th={math.degrees(self.theta):+6.1f} deg "
                          f"v=({self.vx:+.2f},{self.vy:+.2f},{self.w:+.2f})"
                          f"{' WATCHDOG' if self.watchdog_stopped else ''}"
                          f"{' ESTOP' if self.estop else ''}")

    def set_pose(self, x: float, y: float, theta: float) -> None:
        with self.lock:
            self.x, self.y, self.theta = x, y, theta

    def pose(self) -> tuple[float, float, float]:
        with self.lock:
            return self.x, self.y, self.theta

    def close(self) -> None:
        self.running = False
        self.sock.close()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--id", type=int, default=1)
    ap.add_argument("--port", type=int, default=4211)
    ap.add_argument("--loss", type=float, default=0.0, help="packet loss fraction, e.g. 0.05")
    ap.add_argument("--latency-ms", type=float, default=0.0)
    ap.add_argument("--speed-scale", type=float, default=1.0,
                    help="actual/commanded speed, e.g. 0.8 for a slow robot")
    ap.add_argument("--deadzone", type=float, default=0.0,
                    help="wheel speed (m/s) below which the robot doesn't move")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()
    robot = MockRobot(args.id, args.port, args.loss, args.latency_ms / 1000, not args.quiet,
                      args.speed_scale, args.deadzone)
    print(f"Mock Smorphi {args.id} listening on 127.0.0.1:{args.port}")
    try:
        robot.run()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
