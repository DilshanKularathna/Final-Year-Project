"""UDP relay: bridges Windows 10 NAT so ESP32 robots can reach WSL2 micro-ROS agent.

Architecture
------------
Windows 10 WSL2 sits behind NAT with a private IP (e.g. 172.24.x.x) that
ESP32 robots on the LAN (192.168.32.x) cannot reach.  This relay binds to
0.0.0.0:8888 on Windows (reachable by ESP32s) and forwards every packet to
the WSL2 agent at <wsl_ip>:8888.

Per-robot socket mapping
-----------------------
Each ESP32 gets its own upstream UDP socket toward WSL2.  This keeps replies
from the agent routed back to the correct robot â without it, multiple robots
would collide on a single upstream socket and odom/cmd_vel would get mixed.

Flow (per robot)
----------------
  ESP32 (ip:port) --UDP--> Windows :8888 (relay)
  relay --> upstream_socket_A --> WSL2 agent :8888
  agent reply --> upstream_socket_A --> relay --> ESP32 (ip:port)

Usage
-----
    python udp_relay.py <wsl_ip> [--listen-port 8888] [--agent-port 8888]

Example
-------
    python udp_relay.py 172.24.16.1
    python udp_relay.py 172.24.16.1 --listen-port 8888 --agent-port 8888

Contingencies handled
---------------------
  - WSL2 IP changes: script takes IP as CLI arg (starter script fetches fresh)
  - Stale upstream sockets: idle sockets cleaned after 30 s of no traffic
  - Packet loss logging: counts and reports dropped/forwarded packets
  - Graceful shutdown: Ctrl+C or SIGTERM cleans up all sockets
  - Per-robot keying: (esp_ip, esp_port)  reconnect from new port creates new upstream
"""

from __future__ import annotations

import argparse
import logging
import signal
import socket
import sys
import time
import threading
from dataclasses import dataclass, field

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(message)s",
    datefmt="%H:%M:%S",
)
log = logging.getLogger("udp_relay")

# ---------------------------------------------------------------------------
# Configuration defaults
# ---------------------------------------------------------------------------
DEFAULT_LISTEN_PORT = 8888
DEFAULT_AGENT_PORT = 8888
IDLE_TIMEOUT_S = 180.0          # close upstream sockets idle for this long
STATS_INTERVAL_S = 10.0        # log packet counts every N seconds
MAX_PACKET_SIZE = 65535


@dataclass
class UpstreamSocket:
    """One UDP socket per ESP32, forwarding to the WSL2 agent."""
    sock: socket.socket
    esp_addr: tuple[str, int]   # (ip, port) of the ESP32
    last_used: float = field(default_factory=time.monotonic)
    packets_fwd: int = 0
    packets_back: int = 0
    stop_event: threading.Event = field(default_factory=threading.Event)


class UDPRelay:
    def __init__(self, wsl_ip: str, listen_port: int, agent_port: int):
        self.wsl_ip = wsl_ip
        self.listen_port = listen_port
        self.agent_port = agent_port
        self.agent_addr = (wsl_ip, agent_port)

        # Main socket: binds to 0.0.0.0:listen_port (reachable by ESP32s on LAN)
        self.listen_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.listen_sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1048576)
        self.listen_sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 1048576)
        self.listen_sock.bind(("0.0.0.0", listen_port))
        self.listen_sock.settimeout(1.0)

        # Per-ESP32 upstream sockets: key = (esp_ip, esp_port)
        self.upstreams: dict[tuple[str, int], UpstreamSocket] = {}
        self._upstreams_lock = threading.Lock()
        self._listen_send_lock = threading.Lock()

        self._running = True
        self._stats_t0 = time.monotonic()
        self._total_fwd = 0
        self._total_back = 0

        log.info("Relay started: 0.0.0.0:%d  ->  %s:%d", listen_port, wsl_ip, agent_port)

    # ------------------------------------------------------------------
    # Main loop
    # ------------------------------------------------------------------
    def run(self):
        log.info("Waiting for ESP32 packets on port %d ...", self.listen_port)
        while self._running:
            try:
                data, esp_addr = self.listen_sock.recvfrom(MAX_PACKET_SIZE)
            except socket.timeout:
                self._cleanup_idle()
                self._maybe_log_stats()
                continue
            except OSError as e:
                if self._running:
                    log.error("Listen socket error: %s", e)
                break

            self._forward_to_agent(data, esp_addr)
            self._maybe_log_stats()

    # ------------------------------------------------------------------
    # Forward ESP32 -> WSL2 agent
    # ------------------------------------------------------------------
    def _forward_to_agent(self, data: bytes, esp_addr: tuple[str, int]):
        upstream = self._get_or_create_upstream(esp_addr)
        try:
            upstream.sock.sendto(data, self.agent_addr)
            upstream.last_used = time.monotonic()
            upstream.packets_fwd += 1
            self._total_fwd += 1
        except OSError as e:
            log.warning("Failed to forward to agent from %s: %s", esp_addr, e)

    def _get_or_create_upstream(self, esp_addr: tuple[str, int]) -> UpstreamSocket:
        with self._upstreams_lock:
            if esp_addr in self.upstreams:
                return self.upstreams[esp_addr]

            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 262144)
            sock.bind(("0.0.0.0", 0))
            sock.settimeout(0.5)
            upstream = UpstreamSocket(sock=sock, esp_addr=esp_addr)
            self.upstreams[esp_addr] = upstream

            t = threading.Thread(
                target=self._recv_from_agent,
                args=(upstream,),
                daemon=True,
                name=f"agent-rx-{esp_addr[0]}",
            )
            t.start()

            log.info("New upstream socket for ESP32 %s (local port %d)", esp_addr, sock.getsockname()[1])
            return upstream

    # ------------------------------------------------------------------
    # Receive agent reply -> forward back to ESP32
    # ------------------------------------------------------------------
    def _recv_from_agent(self, upstream: UpstreamSocket):
        while self._running and not upstream.stop_event.is_set():
            with self._upstreams_lock:
                if upstream.esp_addr not in self.upstreams:
                    break
            try:
                data, _ = upstream.sock.recvfrom(MAX_PACKET_SIZE)
            except socket.timeout:
                continue
            except OSError:
                break

            try:
                with self._listen_send_lock:
                    self.listen_sock.sendto(data, upstream.esp_addr)
                upstream.last_used = time.monotonic()
                upstream.packets_back += 1
                self._total_back += 1
            except OSError as e:
                log.warning("Failed to send reply to %s: %s", upstream.esp_addr, e)

    # ------------------------------------------------------------------
    # Cleanup idle upstream sockets
    # ------------------------------------------------------------------
    def _cleanup_idle(self):
        now = time.monotonic()
        stale = []
        with self._upstreams_lock:
            for addr, up in list(self.upstreams.items()):
                if now - up.last_used > IDLE_TIMEOUT_S:
                    stale.append(addr)
            for addr in stale:
                up = self.upstreams.pop(addr)
                up.stop_event.set()
                try:
                    up.sock.close()
                except OSError:
                    pass
                log.info("Closed idle upstream socket for %s (fwd=%d, back=%d)", addr, up.packets_fwd, up.packets_back)

    # ------------------------------------------------------------------
    # Periodic stats logging
    # ------------------------------------------------------------------
    def _maybe_log_stats(self):
        now = time.monotonic()
        if now - self._stats_t0 >= STATS_INTERVAL_S:
            self._stats_t0 = now
            active = len(self.upstreams)
            log.info(
                "Stats: %d active robot(s), fwd=%d, back=%d",
                active, self._total_fwd, self._total_back,
            )
            for addr, up in self.upstreams.items():
                log.info("  %s: fwd=%d back=%d idle=%.1fs", addr, up.packets_fwd, up.packets_back, now - up.last_used)

    # ------------------------------------------------------------------
    # Shutdown
    # ------------------------------------------------------------------
    def stop(self):
        self._running = False
        with self._upstreams_lock:
            for addr, up in list(self.upstreams.items()):
                up.stop_event.set()
                try:
                    up.sock.close()
                except OSError:
                    pass
            self.upstreams.clear()
        try:
            self.listen_sock.close()
        except OSError:
            pass
        log.info("Relay stopped. Total: fwd=%d, back=%d", self._total_fwd, self._total_back)


def main():
    parser = argparse.ArgumentParser(description="UDP relay: Windows 10 -> WSL2 micro-ROS agent")
    parser.add_argument("wsl_ip", help="WSL2 internal IPv4 address (e.g. 172.24.16.1)")
    parser.add_argument("--listen-port", type=int, default=DEFAULT_LISTEN_PORT, help="Port to listen on (default: 8888)")
    parser.add_argument("--agent-port", type=int, default=DEFAULT_AGENT_PORT, help="Agent port on WSL2 (default: 8888)")
    args = parser.parse_args()

    # Validate IP
    parts = args.wsl_ip.split(".")
    if len(parts) != 4 or not all(p.isdigit() and 0 <= int(p) <= 255 for p in parts):
        log.error("Invalid IPv4 address: %s", args.wsl_ip)
        sys.exit(1)

    relay = UDPRelay(args.wsl_ip, args.listen_port, args.agent_port)

    def _signal_handler(sig, frame):
        log.info("Received signal %s, shutting down...", sig)
        relay.stop()

    signal.signal(signal.SIGINT, _signal_handler)
    signal.signal(signal.SIGTERM, _signal_handler)

    try:
        relay.run()
    except KeyboardInterrupt:
        pass
    except Exception as e:
        log.error("Unexpected error: %s", e)
    finally:
        relay.stop()


if __name__ == "__main__":
    main()
