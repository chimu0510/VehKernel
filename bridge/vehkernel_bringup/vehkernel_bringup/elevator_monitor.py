# SPDX-License-Identifier: GPL-3.0-or-later
"""ROS 2 monitor node for companion-side multi-floor elevator detection (ADR-0001, ADR-0029)."""

from __future__ import annotations

import math
from typing import Any

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32, String
from std_srvs.srv import Empty

from vehkernel_bringup.elevator_detector import (
    ElevatorConfig,
    ElevatorDetector,
    ElevatorEvent,
    ElevatorState,
)


class ElevatorMonitorNode(Node):
    """Detect elevator rides from /imu/data and /odom, and optionally pause/resume RTAB-Map."""

    def __init__(self) -> None:
        super().__init__("elevator_monitor")

        self.declare_parameter("dry_run", True)
        self.declare_parameter("trigger_new_map_on_exit", True)
        self.declare_parameter("pause_service", "/rtabmap/pause")
        self.declare_parameter("resume_service", "/rtabmap/resume")
        self.declare_parameter("trigger_new_map_service", "/rtabmap/trigger_new_map")
        self.declare_parameter("accel_threshold", 0.35)
        self.declare_parameter("min_pulse_duration", 0.5)
        self.declare_parameter("settle_duration", 1.5)
        self.declare_parameter("max_ride_duration", 45.0)

        self._dry_run = bool(self.get_parameter("dry_run").value)
        self._trigger_new_map_on_exit = bool(self.get_parameter("trigger_new_map_on_exit").value)
        pause_service = str(self.get_parameter("pause_service").value)
        resume_service = str(self.get_parameter("resume_service").value)
        trigger_new_map_service = str(self.get_parameter("trigger_new_map_service").value)

        config = ElevatorConfig(
            accel_threshold=float(self.get_parameter("accel_threshold").value),
            min_pulse_duration=float(self.get_parameter("min_pulse_duration").value),
            settle_duration=float(self.get_parameter("settle_duration").value),
            max_ride_duration=float(self.get_parameter("max_ride_duration").value),
        )
        self._detector = ElevatorDetector(config=config)
        self._last_published_state: ElevatorState | None = None
        self._floor_index = 0
        self._linear_speed = 0.0
        self._angular_speed = 0.0

        self._state_pub = self.create_publisher(String, "/vehkernel/elevator_state", 10)
        self._floor_pub = self.create_publisher(Int32, "/vehkernel/floor_index", 10)

        self._pause_client = self.create_client(Empty, pause_service)
        self._resume_client = self.create_client(Empty, resume_service)
        self._trigger_new_map_client = self.create_client(Empty, trigger_new_map_service)

        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)

        self._publish_state(self._detector.state)
        self._publish_floor_index()
        self.get_logger().info(
            f"elevator_monitor started (dry_run={self._dry_run}, "
            f"trigger_new_map_on_exit={self._trigger_new_map_on_exit})"
        )

    def _on_odom(self, msg: Odometry) -> None:
        """Cache latest planar linear speed and yaw angular rate from odometry."""
        vx = msg.twist.twist.linear.x
        vy = msg.twist.twist.linear.y
        self._linear_speed = math.hypot(vx, vy)
        self._angular_speed = msg.twist.twist.angular.z

    def _on_imu(self, msg: Imu) -> None:
        """Feed IMU vertical acceleration into ElevatorDetector and handle transitions."""
        stamp = msg.header.stamp
        if stamp.sec == 0 and stamp.nanosec == 0:
            timestamp_s = self.get_clock().now().nanoseconds * 1e-9
        else:
            timestamp_s = float(stamp.sec) + float(stamp.nanosec) * 1e-9

        prev_state = self._detector.state
        event = self._detector.update(
            timestamp_s=timestamp_s,
            accel_z=float(msg.linear_acceleration.z),
            linear_speed=self._linear_speed,
            angular_speed=self._angular_speed,
        )
        new_state = self._detector.state

        if new_state != self._last_published_state:
            self._publish_state(new_state)

        if event == ElevatorEvent.ENTER_ELEVATOR:
            self._handle_enter_elevator(new_state)
        elif event in (ElevatorEvent.EXIT_ELEVATOR_UP, ElevatorEvent.EXIT_ELEVATOR_DOWN):
            self._handle_exit_elevator(event)
        elif prev_state != ElevatorState.IDLE and new_state == ElevatorState.IDLE:
            self.get_logger().warning("Elevator ride timed out; returning to idle without changing floor_index")
            if not self._dry_run:
                self._call_empty_async(self._resume_client, "resume")

    def _publish_state(self, state: ElevatorState) -> None:
        """Publish the current elevator state string."""
        msg = String()
        msg.data = state.value
        self._state_pub.publish(msg)
        self._last_published_state = state

    def _publish_floor_index(self) -> None:
        """Publish the current floor index."""
        msg = Int32()
        msg.data = self._floor_index
        self._floor_pub.publish(msg)

    def _handle_enter_elevator(self, state: ElevatorState) -> None:
        """Log elevator entry and pause RTAB-Map when not in dry_run."""
        self.get_logger().info(f"Entered elevator ({state.value}), dry_run={self._dry_run}")
        if not self._dry_run:
            self._call_empty_async(self._pause_client, "pause")

    def _handle_exit_elevator(self, event: ElevatorEvent) -> None:
        """Update floor index, log exit, and trigger new map + resume RTAB-Map when not in dry_run."""
        if event == ElevatorEvent.EXIT_ELEVATOR_UP:
            self._floor_index += 1
        elif event == ElevatorEvent.EXIT_ELEVATOR_DOWN:
            self._floor_index -= 1
        self._publish_floor_index()

        self.get_logger().info(
            f"Exited elevator ({event.value}), floor_index={self._floor_index}, dry_run={self._dry_run}"
        )
        if self._dry_run:
            return

        if self._trigger_new_map_on_exit:
            if self._trigger_new_map_client.service_is_ready():
                future = self._trigger_new_map_client.call_async(Empty.Request())
                future.add_done_callback(self._on_trigger_new_map_done)
                return
            self.get_logger().warning(
                f"Service {self._trigger_new_map_client.srv_name} not ready; resuming without triggering new map"
            )

        self._call_empty_async(self._resume_client, "resume")

    def _on_trigger_new_map_done(self, future: Any) -> None:
        """Resume RTAB-Map after trigger_new_map completes."""
        exc = future.exception()
        if exc is not None:
            self.get_logger().warning(f"trigger_new_map call failed: {exc}")
        self._call_empty_async(self._resume_client, "resume")

    def _call_empty_async(self, client: Any, label: str) -> None:
        """Invoke an Empty service asynchronously if available, without blocking callbacks."""
        if not client.service_is_ready():
            self.get_logger().warning(f"Service {client.srv_name} ({label}) not ready; skipping call")
            return
        future = client.call_async(Empty.Request())
        future.add_done_callback(lambda fut: self._log_empty_result(fut, label, client.srv_name))

    def _log_empty_result(self, future: Any, label: str, srv_name: str) -> None:
        """Log completion or failure of an async Empty service call."""
        exc = future.exception()
        if exc is not None:
            self.get_logger().warning(f"Service {srv_name} ({label}) failed: {exc}")
        else:
            self.get_logger().info(f"Service {srv_name} ({label}) succeeded")


def main(args: list[str] | None = None) -> None:
    """Run the elevator_monitor node."""
    rclpy.init(args=args)
    node = ElevatorMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
