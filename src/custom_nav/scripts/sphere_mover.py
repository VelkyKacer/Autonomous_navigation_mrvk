#!/usr/bin/env python3
"""Drives the test sphere at constant speed, either back and forth along a line or in a circle.

Publishes geometry_msgs/Twist on /model/<model_name>/cmd_vel (VelocityControl system) and
uses /model/<model_name>/odometry (OdometryPublisher system) to know where it is, so the
motion stays correct even when Gazebo runs slower than real time.

All positions are relative to where the sphere starts.
  mode 'line':   moves along `direction`, towards max_offset first, then back to min_offset, repeat.
  mode 'circle': circles `center_offset` (relative to the start) at the distance it starts from it,
                 counterclockwise unless `clockwise` is true.
If the sphere is blocked for `stall_time` seconds it turns around (line) or reverses direction (circle).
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
        self.declare_parameter('mode', 'line')
        self.declare_parameter('direction', [0.0, 1.0])
        self.declare_parameter('min_offset', -1.5)
        self.declare_parameter('max_offset', 1.5)
        self.declare_parameter('center_offset', [-2.0, 0.0])
        self.declare_parameter('clockwise', False)
        self.declare_parameter('radial_gain', 2.0)
        self.declare_parameter('speed', 0.5)
        self.declare_parameter('start_delay', 20.0)
        self.declare_parameter('stall_time', 0.5)

        model = self.get_parameter('model_name').value
        self.mode = self.get_parameter('mode').value
        if self.mode not in ('line', 'circle'):
            raise ValueError(f"mode must be 'line' or 'circle', got '{self.mode}'")
        dx, dy = self.get_parameter('direction').value
        norm = math.hypot(dx, dy)
        self.dir = (dx / norm, dy / norm)
        self.min_offset = self.get_parameter('min_offset').value
        self.max_offset = self.get_parameter('max_offset').value
        self.center = tuple(self.get_parameter('center_offset').value)
        self.radius = math.hypot(self.center[0], self.center[1])
        self.heading = -1.0 if self.get_parameter('clockwise').value else 1.0
        self.radial_gain = self.get_parameter('radial_gain').value
        self.speed = self.get_parameter('speed').value
        self.start_delay = self.get_parameter('start_delay').value
        self.stall_time = self.get_parameter('stall_time').value

        self.cmd_pub = self.create_publisher(Twist, f'/model/{model}/cmd_vel', 10)
        self.create_subscription(Odometry, f'/model/{model}/odometry', self.odom_cb, 10)

        self.origin = None
        self.pos = (0.0, 0.0)
        self.start_time = None
        self.progress_pos = None
        self.progress_time = None
        self.create_timer(0.02, self.update)

    def odom_cb(self, msg):
        p = msg.pose.pose.position
        if self.origin is None:
            self.origin = (p.x, p.y)
        self.pos = (p.x - self.origin[0], p.y - self.origin[1])

    def update(self):
        cmd = Twist()
        now = self.get_clock().now()
        if self.start_time is None:
            # with use_sim_time the clock reads 0 until /clock arrives
            if now.nanoseconds > 0:
                self.start_time = now
        elif (self.origin is not None and
              (now - self.start_time).nanoseconds * 1e-9 >= self.start_delay):
            self.check_stall(now)
            vx, vy = self.line_velocity() if self.mode == 'line' else self.circle_velocity()
            cmd.linear.x = vx
            cmd.linear.y = vy
        self.cmd_pub.publish(cmd)

    def line_velocity(self):
        offset = self.pos[0] * self.dir[0] + self.pos[1] * self.dir[1]
        if self.heading > 0.0 and offset >= self.max_offset:
            self.heading = -1.0
        elif self.heading < 0.0 and offset <= self.min_offset:
            self.heading = 1.0
        return (self.heading * self.speed * self.dir[0],
                self.heading * self.speed * self.dir[1])

    def circle_velocity(self):
        rx = self.pos[0] - self.center[0]
        ry = self.pos[1] - self.center[1]
        theta = math.atan2(ry, rx)
        radial_error = math.hypot(rx, ry) - self.radius
        # tangential motion plus a correction that pulls the sphere back onto the circle
        vx = -math.sin(theta) * self.heading * self.speed - self.radial_gain * radial_error * math.cos(theta)
        vy = math.cos(theta) * self.heading * self.speed - self.radial_gain * radial_error * math.sin(theta)
        norm = math.hypot(vx, vy)
        return (vx / norm * self.speed, vy / norm * self.speed)

    def check_stall(self, now):
        if self.progress_time is None or math.hypot(
                self.pos[0] - self.progress_pos[0], self.pos[1] - self.progress_pos[1]) > 0.02:
            self.progress_pos = self.pos
            self.progress_time = now
        elif (now - self.progress_time).nanoseconds * 1e-9 > self.stall_time:
            # blocked by something (e.g. the robot): turn around instead of pushing forever
            self.get_logger().warn(
                f'sphere blocked at ({self.pos[0]:.2f}, {self.pos[1]:.2f}) from its start, reversing')
            self.heading = -self.heading
            self.progress_pos = self.pos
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
