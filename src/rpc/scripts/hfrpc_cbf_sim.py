#!/usr/bin/env python3
"""Isolated wall-clock bicycle demo; never publishes to real /drive or /joy."""
import math
import time

import numpy as np
import rclpy
from ackermann_msgs.msg import AckermannDriveStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Joy

from rpc.dynamics import VehicleLimits, kinematic_step


class DemoVehicle(Node):
    def __init__(self):
        super().__init__("hfrpc_cbf_sim")
        self.declare_parameter("wheelbase", 0.33)
        self.declare_parameter("max_accel", 3.0)
        self.declare_parameter("max_steer", 0.4189)
        self.declare_parameter("max_speed", 6.0)
        self.vehicle = VehicleLimits(self.get_parameter("wheelbase").value, 0.,
                                     self.get_parameter("max_speed").value,
                                     self.get_parameter("max_accel").value,
                                     self.get_parameter("max_steer").value)
        self.state = np.zeros(4)
        self.command = None
        self.received = None
        self.last_tick = time.monotonic()
        self.odom_pub = self.create_publisher(Odometry, "/hfrpc_cbf_demo/odom", 1)
        self.joy_pub = self.create_publisher(Joy, "/hfrpc_cbf_demo/joy", qos_profile_sensor_data)
        self.sub = self.create_subscription(AckermannDriveStamped, "/hfrpc_cbf_demo/drive", self.drive, 1)
        self.timer = self.create_timer(0.01, self.tick)

    def drive(self, message):
        self.command = message.drive
        self.received = time.monotonic()

    def tick(self):
        now = time.monotonic()
        dt = min(max(now-self.last_tick, 1e-6), 0.05)
        self.last_tick = now
        target, steer = 0., 0.
        if self.received is not None and now-self.received < 0.3:
            target, steer = self.command.speed, self.command.steering_angle
        # Ideal bounded speed servo for Ackermann speed commands.
        accel = np.clip((target-self.state[2])/dt, -self.vehicle.max_accel, self.vehicle.max_accel)
        self.state = kinematic_step(self.state, [accel, steer], dt, self.vehicle)
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = "map", "demo_base_link"
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = map(float, self.state[:2])
        msg.pose.pose.orientation.z = math.sin(self.state[3]/2)
        msg.pose.pose.orientation.w = math.cos(self.state[3]/2)
        msg.twist.twist.linear.x = float(self.state[2])
        msg.twist.twist.angular.z = float(self.state[2]/self.vehicle.wheelbase*math.tan(steer))
        self.odom_pub.publish(msg)
        joy = Joy()
        joy.header.stamp = msg.header.stamp
        joy.buttons = [0, 0, 0, 0, 0, 1]
        self.joy_pub.publish(joy)


def main(args=None):
    rclpy.init(args=args)
    node = DemoVehicle()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
