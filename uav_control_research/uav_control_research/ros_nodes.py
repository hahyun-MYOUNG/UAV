from __future__ import annotations

from typing import Callable

import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32MultiArray

from .interfaces import ControlCommand, GoalState, SectorScan, VehicleState


class BaseControllerNode(Node):
    def __init__(self, node_name: str, compute_callback: Callable[[], ControlCommand]) -> None:
        super().__init__(node_name)
        self.compute_callback = compute_callback
        self.goal = GoalState(
            x=float(self.declare_parameter('goal.x', 20.0).value),
            y=float(self.declare_parameter('goal.y', 0.0).value),
            z=float(self.declare_parameter('goal.z', 3.0).value),
        )
        self.vehicle = VehicleState()
        self.sectors = SectorScan([])
        self.cpu_usage = 0.0

        self.create_subscription(Float32MultiArray, '/lidar/sectors', self._on_sectors, 10)
        self.create_subscription(PoseStamped, '/vehicle/pose', self._on_pose, 10)
        self.create_subscription(Odometry, '/vehicle/odom', self._on_odom, 10)
        self.create_subscription(DiagnosticArray, '/system/diagnostics', self._on_diagnostics, 10)
        self.command_pub = self.create_publisher(TwistStamped, '/control/cmd_vel', 10)
        self.status_pub = self.create_publisher(Float32MultiArray, '/control/debug', 10)
        self.timer = self.create_timer(0.05, self._on_timer)

    def _on_sectors(self, msg: Float32MultiArray) -> None:
        self.sectors = SectorScan([float(value) for value in msg.data])

    def _on_pose(self, msg: PoseStamped) -> None:
        self.vehicle.x = msg.pose.position.x
        self.vehicle.y = msg.pose.position.y
        self.vehicle.z = msg.pose.position.z

    def _on_odom(self, msg: Odometry) -> None:
        self.vehicle.vx = msg.twist.twist.linear.x
        self.vehicle.vy = msg.twist.twist.linear.y
        self.vehicle.vz = msg.twist.twist.linear.z

    def _on_diagnostics(self, msg: DiagnosticArray) -> None:
        for status in msg.status:
            for value in status.values:
                if value.key.lower() == 'cpu_usage':
                    self.cpu_usage = float(value.value)
                    return

    def _on_timer(self) -> None:
        command = self.compute_callback()
        twist_msg = TwistStamped()
        twist_msg.header.stamp = self.get_clock().now().to_msg()
        twist_msg.twist.linear.x = command.vx
        twist_msg.twist.linear.y = command.vy
        twist_msg.twist.linear.z = command.vz
        twist_msg.twist.angular.z = command.yaw_rate
        self.command_pub.publish(twist_msg)

        debug_msg = Float32MultiArray()
        debug_msg.data = [command.vx, command.vy, command.vz, self.sectors.minimum_distance, self.cpu_usage]
        self.status_pub.publish(debug_msg)


def spin_node(node_factory: Callable[[], Node]) -> None:
    rclpy.init()
    node = node_factory()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
