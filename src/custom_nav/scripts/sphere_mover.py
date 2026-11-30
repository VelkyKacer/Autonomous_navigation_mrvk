#!/usr/bin/env python3
"""Drives the test sphere back and forth along a line at constant speed.

Publishes geometry_msgs/Twist on /model/<model_name>/cmd_vel (VelocityControl system) and
uses /model/<model_name>/odometry (OdometryPublisher system) to know where it is, so the
turnaround points stay correct even when Gazebo runs slower than real time.

Positions are measured as the offset from where the sphere starts, along `direction`.
The sphere moves towards max_offset first, then back to min_offset, and repeats.
"""
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node


class SphereMover(Node):

    def __init__(self):
        super().__init__('sphere_mover')
        self.declare_parameter('model_name', 'test_sphere')
        self.declare_parameter('direction', [0.0, 1.0])
        self.declare_parameter('min_offset', -1.7)
        self.declare_parameter('max_offset', 1.7)
        self.declare_parameter('speed', 0.5)
        self.declare_parameter('start_delay', 20.0)

        model = self.get_parameter('model_name').value
        dx, dy = self.get_parameter('direction').value
        norm = math.hypot(dx, dy)
        self.dir = (dx / norm, dy / norm)
        self.min_offset = self.get_parameter('min_offset').value
        self.max_offset = self.get_parameter('max_offset').value
        self.speed = self.get_parameter('speed').value
        self.start_delay = self.get_parameter('start_delay').value

        self.cmd_pub = self.create_publisher(Twist, f'/model/{model}/cmd_vel', 10)
        self.create_subscription(Odometry, f'/model/{model}/odometry', self.odom_cb, 10)

        self.declare_parameter('stall_time', 0.5)
        self.stall_time = self.get_parameter('stall_time').value

        self.origin = None
        self.offset = 0.0
        self.heading = 1.0
        self.start_time = None
        self.progress_offset = 0.0
        self.progress_time = None
        self.create_timer(0.02, self.update)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        if self.origin is None:
            self.origin = (p.x, p.y)
        self.offset = (p.x - self.origin[0]) * self.dir[0] + (p.y - self.origin[1]) * self.dir[1]

    def update(self):
        cmd = Twist()
        now = self.get_clock().now()
        if self.start_time is None:
            # with use_sim_time the clock reads 0 until /clock arrives
            if now.nanoseconds > 0:
                self.start_time = now
        elif (self.origin is not None and
              (now - self.start_time).nanoseconds * 1e-9 >= self.start_delay):
            if self.heading > 0.0 and self.offset >= self.max_offset:
                self.reverse(-1.0, now)
            elif self.heading < 0.0 and self.offset <= self.min_offset:
                self.reverse(1.0, now)
            elif self.progress_time is None:
                self.progress_offset = self.offset
                self.progress_time = now
            elif abs(self.offset - self.progress_offset) > 0.02:
                self.progress_offset = self.offset
                self.progress_time = now
            elif (now - self.progress_time).nanoseconds * 1e-9 > self.stall_time:
                # blocked by something (e.g. the robot): turn around instead of pushing forever
                self.get_logger().warn(
                    f'sphere blocked at offset {self.offset:.2f} m, reversing')
                self.reverse(-self.heading, now)
            cmd.linear.x = self.heading * self.speed * self.dir[0]
            cmd.linear.y = self.heading * self.speed * self.dir[1]
        self.cmd_pub.publish(cmd)

    def reverse(self, heading, now):
        self.heading = heading
        self.progress_offset = self.offset
        self.progress_time = now


def main():
    rclpy.init()
    node = SphereMover()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()