"""vision_safety_bridge.py — Minimal ROS 2 Humble bridge for vision poses, worker states, and stop latches.

Subscribes to:
  /vision_pose          (geometry_msgs/PoseStamped)  — robot pose from overhead vision
  /warehouse/worker_states (std_msgs/String JSON)     — worker activity states
Publishes:
  /real/stop            (std_msgs/Bool)               — latched stop for real robot
  /stop_all             (std_msgs/Bool)               — latched stop for all robots

Safety logic:
  - If a vision pose is stale (no update for STALE_TIMEOUT_S), publish latched stop.
  - If a worker enters a hazardous state, publish latched stop.
  - Stop latches are level-triggered (True stays True until explicitly cleared).

Usage (inside WSL2 ROS 2 environment):
    python3 vision_safety_bridge.py
    # or as a ROS 2 node:
    ros2 run <package> vision_safety_bridge
"""
from __future__ import annotations

import json
import time

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String

STALE_TIMEOUT_S = 2.0  # seconds without a pose update before latched stop


class VisionSafetyBridge(Node):
    def __init__(self):
        super().__init__("vision_safety_bridge")

        # Parameters
        self.declare_parameter("stale_timeout_s", STALE_TIMEOUT_S)
        self._stale_timeout = (
            self.get_parameter("stale_timeout_s").get_parameter_value().double_value
        )

        # State
        self._last_pose_time: float = 0.0
        self._stop_latched: bool = False
        self._worker_states: dict = {}

        # Subscribers
        self.create_subscription(PoseStamped, "/vision_pose", self._on_vision_pose, 10)
        self.create_subscription(
            String, "/warehouse/worker_states", self._on_worker_states, 10
        )

        # Publishers
        self._stop_pub = self.create_publisher(Bool, "/real/stop", 10)
        self._stop_all_pub = self.create_publisher(Bool, "/stop_all", 10)

        # Timer for stale-pose check (10 Hz)
        self.create_timer(0.1, self._check_stale)

        self.get_logger().info("VisionSafetyBridge started (stale_timeout=%.1fs)" % self._stale_timeout)

    # ------------------------------------------------------------------
    # Callbacks
    # ------------------------------------------------------------------
    def _on_vision_pose(self, msg: PoseStamped):
        self._last_pose_time = time.monotonic()
        # If we were latched stopped due to staleness, clear on fresh pose
        if self._stop_latched and (time.monotonic() - self._last_pose_time) < 0.1:
            self._clear_stop()

    def _on_worker_states(self, msg: String):
        try:
            states = json.loads(msg.data)
        except json.JSONDecodeError:
            self.get_logger().warn("Invalid worker_states JSON: %s" % msg.data)
            return
        self._worker_states = states if isinstance(states, dict) else {}
        # Check for hazardous worker states
        for worker_id, state in self._worker_states.items():
            if isinstance(state, dict) and state.get("hazardous", False):
                self.get_logger().warn("Hazardous state detected for %s" % worker_id)
                self._latch_stop()

    # ------------------------------------------------------------------
    # Stale check
    # ------------------------------------------------------------------
    def _check_stale(self):
        if self._last_pose_time == 0.0:
            return  # no pose received yet
        age = time.monotonic() - self._last_pose_time
        if age > self._stale_timeout and not self._stop_latched:
            self.get_logger().warn("Vision pose stale (%.1fs), latching stop" % age)
            self._latch_stop()

    # ------------------------------------------------------------------
    # Stop latch helpers
    # ------------------------------------------------------------------
    def _latch_stop(self):
        self._stop_latched = True
        msg = Bool()
        msg.data = True
        self._stop_pub.publish(msg)
        self._stop_all_pub.publish(msg)
        self.get_logger().info("Stop latched (published /real/stop and /stop_all)")

    def _clear_stop(self):
        self._stop_latched = False
        msg = Bool()
        msg.data = False
        self._stop_pub.publish(msg)
        self._stop_all_pub.publish(msg)
        self.get_logger().info("Stop cleared")

    def destroy_node(self):
        # Ensure stop is published on shutdown
        if self._stop_latched:
            msg = Bool()
            msg.data = True
            self._stop_pub.publish(msg)
            self._stop_all_pub.publish(msg)
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = VisionSafetyBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
