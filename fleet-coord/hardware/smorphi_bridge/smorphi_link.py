"""Laptop-side UDP client for the Smorphi UDP bridge firmware.

One SmorphiLink per robot. Send velocity commands at ~20 Hz; the robot stops
by itself if commands stop arriving (CMD_TIMEOUT_MS in the firmware).

Frames: velocities are in the ROBOT BODY frame
    vx forward (m/s), vy left (m/s), w counter-clockwise (rad/s).
Use world_to_body() to convert a world-frame velocity using the robot's
heading from the overhead camera.
"""

from __future__ import annotations

import json
import math
import socket
import statistics
import threading
import time
from dataclasses import dataclass
from pathlib import Path

DEFAULT_PORT = 4210

FLAG_WATCHDOG = 1
FLAG_ESTOP = 2
FLAG_CLAMPED = 4
FLAG_IR_SLOW = 8


@dataclass
class Telemetry:
    robot_id: int
    ack_seq: int
    ir_bits: int
    flags: int
    rssi: int
    uptime_ms: int
    vx: float
    vy: float
    w: float
    received_at: float  # laptop time.monotonic()

    @property
    def watchdog_stopped(self) -> bool:
        return bool(self.flags & FLAG_WATCHDOG)

    @property
    def estop(self) -> bool:
        return bool(self.flags & FLAG_ESTOP)

    @property
    def clamped(self) -> bool:
        return bool(self.flags & FLAG_CLAMPED)

    @property
    def ir_slow(self) -> bool:
        return bool(self.flags & FLAG_IR_SLOW)


def parse_telemetry(text: str, received_at: float) -> Telemetry | None:
    parts = text.split()
    if len(parts) != 10 or parts[0] != "T":
        return None
    try:
        return Telemetry(
            robot_id=int(parts[1]),
            ack_seq=int(parts[2]),
            ir_bits=int(parts[3]),
            flags=int(parts[4]),
            rssi=int(parts[5]),
            uptime_ms=int(parts[6]),
            vx=float(parts[7]),
            vy=float(parts[8]),
            w=float(parts[9]),
            received_at=received_at,
        )
    except ValueError:
        return None


def world_to_body(vx_world: float, vy_world: float, heading: float) -> tuple[float, float]:
    """Rotate a world-frame velocity into the robot body frame."""
    c, s = math.cos(heading), math.sin(heading)
    return c * vx_world + s * vy_world, -s * vx_world + c * vy_world


class SmorphiLink:
    def __init__(self, robot_id: int, host: str, port: int = DEFAULT_PORT):
        self.robot_id = robot_id
        self.addr = (host, port)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("", 0))
        self.sock.settimeout(0.2)

        self._seq = 0
        self._lock = threading.Lock()
        self._telemetry: Telemetry | None = None
        self._ping_n = 0
        self._ping_sent: dict[int, float] = {}
        self._rtts: list[float] = []
        self._running = True
        self._rx = threading.Thread(target=self._rx_loop, daemon=True)
        self._rx.start()

    # ---- commands ---------------------------------------------------------
    def send_velocity(self, vx: float, vy: float, w: float) -> int:
        with self._lock:
            self._seq += 1
            seq = self._seq
        self._send(f"V {seq} {vx:.4f} {vy:.4f} {w:.4f}")
        return seq

    def stop(self) -> None:
        self._send("S")

    def estop(self) -> None:
        self._send("E")

    def release_estop(self) -> None:
        self._send("R")

    def ping(self) -> None:
        with self._lock:
            self._ping_n += 1
            n = self._ping_n
            self._ping_sent[n] = time.monotonic()
            if len(self._ping_sent) > 100:  # forget lost pings
                for k in sorted(self._ping_sent)[:-100]:
                    del self._ping_sent[k]
        self._send(f"P {n}")

    def _send(self, msg: str) -> None:
        self.sock.sendto(msg.encode("ascii"), self.addr)

    # ---- telemetry --------------------------------------------------------
    @property
    def telemetry(self) -> Telemetry | None:
        with self._lock:
            return self._telemetry

    def link_age_s(self) -> float:
        """Seconds since the last telemetry packet (inf if none yet)."""
        t = self.telemetry
        return math.inf if t is None else time.monotonic() - t.received_at

    def rtt_stats_ms(self) -> dict[str, float]:
        """Round-trip latency from ping replies."""
        with self._lock:
            r = sorted(self._rtts)
            lost = len(self._ping_sent)
        if not r:
            return {"n": 0, "lost": lost}
        return {
            "n": len(r),
            "lost": lost,
            "min": r[0] * 1000,
            "median": statistics.median(r) * 1000,
            "p95": r[int(0.95 * (len(r) - 1))] * 1000,
            "max": r[-1] * 1000,
        }

    def _rx_loop(self) -> None:
        while self._running:
            try:
                data, _ = self.sock.recvfrom(256)
            except socket.timeout:
                continue
            except OSError:
                break
            now = time.monotonic()
            text = data.decode("ascii", errors="ignore")
            if text.startswith("A "):
                parts = text.split()
                if len(parts) == 3 and parts[2].isdigit():
                    with self._lock:
                        sent = self._ping_sent.pop(int(parts[2]), None)
                        if sent is not None:
                            self._rtts.append(now - sent)
                            self._rtts = self._rtts[-5000:]
                continue
            t = parse_telemetry(text, now)
            if t is not None:
                with self._lock:
                    self._telemetry = t

    def close(self) -> None:
        try:
            self.stop()
        except OSError:
            pass
        self._running = False
        self._rx.join(timeout=1.0)
        self.sock.close()


def load_fleet(path: str | Path) -> dict[int, SmorphiLink]:
    """robots.json: {"1": "192.168.50.101", "2": "192.168.50.102"}
    or {"1": "127.0.0.1:4211"} to point at a mock robot."""
    cfg = json.loads(Path(path).read_text())
    fleet = {}
    for rid, target in cfg.items():
        host, _, port = str(target).partition(":")
        fleet[int(rid)] = SmorphiLink(int(rid), host, int(port) if port else DEFAULT_PORT)
    return fleet
