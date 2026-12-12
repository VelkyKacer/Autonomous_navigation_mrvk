#!/usr/bin/env python3
"""Sends one Nav2 goal and records the run to CSV files for analyze_run.py.

Usage (with the simulation and Nav2 already running):
  ros2 run custom_nav run_experiment.py --x 15 --y 0 --yaw 0 --name crossing --goal-time 30

The goal is sent when the simulation clock (/clock, seconds since Gazebo started) reaches
--goal-time, so runs start at the same sim time, and in step with the sphere, whenever you
start this script.

Writes <out>/<name>_<date>_<time>/ containing
  samples.csv  one row every 1/rate seconds of sim time while the goal is active
  plan.csv     the first global plan received after the goal was sent
  meta.json    goal, result, duration and the settings used

samples.csv columns:
  t                      sim time since the goal was sent [s]
  x, y, yaw              robot pose in the global frame (TF global_frame -> robot_frame)
  v_odom, w_odom         measured velocity (odom_topic)
  v_cmd, w_cmd           commanded velocity (cmd_topic, by default the controller output)
  sphere_x, sphere_y     ground truth sphere position (sphere_topic), empty if not published
  sphere_clearance       distance between robot and sphere surfaces, < 0 means they overlap
  tracked_count          number of circles in the obstacles message
  tracked_max_speed      speed of the fastest tracked circle (compare with the true 0.5 m/s)
  distance_remaining     Nav2 feedback
  recoveries             Nav2 feedback, number of recoveries so far

The sphere position comes from Gazebo's world frame. It is compared with the robot pose in the
map frame, which matches the world frame as long as the robot spawns at the origin facing +x
(slam_toolbox starts the map at the robot's start pose).
"""
import argparse
import csv
import json
import math
import os
import sys
import threading
from datetime import datetime

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from nav_msgs.msg import Odometry, Path
from obstacle_detector.msg import Obstacles
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rclpy.utilities import remove_ros_args

COLUMNS = ['t', 'x', 'y', 'yaw', 'v_odom', 'w_odom', 'v_cmd', 'w_cmd',
           'sphere_x', 'sphere_y', 'sphere_clearance', 'tracked_count', 'tracked_max_speed',
           'distance_remaining', 'recoveries']


def yaw_from_quaternion(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Recorder(Node):

    def __init__(self, args):
        super().__init__(
            'dwa_run_recorder',
            parameter_overrides=[Parameter('use_sim_time', Parameter.Type.BOOL, args.use_sim_time)])
        self.args = args
        self.lock = threading.Lock()
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.odom = None
        self.cmd = None
        self.sphere = None
        self.obstacles = None
        self.plan = None
        self.distance_remaining = None
        self.recoveries = None

        self.recording = False
        self.t0 = None
        self.rows = []

        self.create_subscription(Odometry, args.odom_topic, self.odom_cb, 10)
        self.create_subscription(Odometry, args.sphere_topic, self.sphere_cb, 10)
        self.create_subscription(
            Obstacles, args.obstacles_topic, self.obstacles_cb, qos_profile_sensor_data)
        self.create_subscription(Path, args.plan_topic, self.plan_cb, 10)
        # cmd_vel can be Twist or TwistStamped depending on enable_stamped_cmd_vel,
        # so subscribe once the topic shows up with its type
        self.cmd_sub = None
        self.create_timer(0.5, self.subscribe_cmd)
        self.create_timer(1.0 / args.rate, self.sample)

    def subscribe_cmd(self):
        if self.cmd_sub is not None:
            return
        types = dict(self.get_topic_names_and_types()).get(self.args.cmd_topic)
        if not types:
            return
        msg_type = TwistStamped if 'geometry_msgs/msg/TwistStamped' in types else Twist
        self.cmd_sub = self.create_subscription(msg_type, self.args.cmd_topic, self.cmd_cb, 10)
        self.get_logger().info(f'recording {self.args.cmd_topic} as {msg_type.__name__}')

    def odom_cb(self, msg):
        with self.lock:
            self.odom = (msg.twist.twist.linear.x, msg.twist.twist.angular.z)

    def cmd_cb(self, msg):
        twist = msg.twist if isinstance(msg, TwistStamped) else msg
        with self.lock:
            self.cmd = (twist.linear.x, twist.angular.z)

    def sphere_cb(self, msg):
        with self.lock:
            self.sphere = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def obstacles_cb(self, msg):
        with self.lock:
            self.obstacles = msg

    def plan_cb(self, msg):
        with self.lock:
            if self.recording and self.plan is None:
                self.plan = [(p.pose.position.x, p.pose.position.y) for p in msg.poses]

    def set_feedback(self, distance_remaining, recoveries):
        with self.lock:
            self.distance_remaining = distance_remaining
            self.recoveries = recoveries

    def robot_pose(self):
        try:
            tf = self.tf_buffer.lookup_transform(self.args.global_frame, self.args.robot_frame, Time())
        except tf2_ros.TransformException:
            return None
        t = tf.transform
        return (t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation))

    def now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def start(self):
        with self.lock:
            self.rows = []
            self.plan = None
            self.t0 = self.now_s()
            self.recording = True

    def stop(self):
        with self.lock:
            self.recording = False

    def elapsed(self):
        return self.now_s() - self.t0 if self.t0 is not None else 0.0

    def sample(self):
        if not self.recording:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        with self.lock:
            row = dict.fromkeys(COLUMNS, '')
            row['t'] = round(self.now_s() - self.t0, 3)
            row['x'], row['y'], row['yaw'] = pose
            if self.odom:
                row['v_odom'], row['w_odom'] = self.odom
            if self.cmd:
                row['v_cmd'], row['w_cmd'] = self.cmd
            if self.sphere:
                row['sphere_x'], row['sphere_y'] = self.sphere
                row['sphere_clearance'] = (
                    math.hypot(pose[0] - self.sphere[0], pose[1] - self.sphere[1]) -
                    self.args.robot_radius - self.args.sphere_radius)
            if self.obstacles is not None:
                circles = self.obstacles.circles
                row['tracked_count'] = len(circles)
                row['tracked_max_speed'] = max(
                    (math.hypot(c.velocity.x, c.velocity.y) for c in circles), default=0.0)
            if self.distance_remaining is not None:
                row['distance_remaining'] = self.distance_remaining
                row['recoveries'] = self.recoveries
            self.rows.append(row)


def parse_args():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--x', type=float, required=True, help='goal x [m]')
    p.add_argument('--y', type=float, required=True, help='goal y [m]')
    p.add_argument('--yaw', type=float, default=0.0, help='goal yaw [rad]')
    p.add_argument('--name', default='run', help='label for the output folder')
    p.add_argument('--out', default=os.path.expanduser('~/dwa_runs'), help='output folder')
    p.add_argument('--timeout', type=float, default=120.0, help='cancel the goal after this many sim seconds')
    p.add_argument('--goal-time', type=float, default=0.0,
                   help='send the goal when /clock reaches this many seconds since the simulation started')
    p.add_argument('--rate', type=float, default=10.0, help='samples per second')
    p.add_argument('--global-frame', default='map')
    p.add_argument('--robot-frame', default='base_link')
    p.add_argument('--odom-topic', default='/odom')
    p.add_argument('--cmd-topic', default='/cmd_vel_nav')
    p.add_argument('--plan-topic', default='/plan')
    p.add_argument('--obstacles-topic', default='/tracked_obstacles')
    p.add_argument('--sphere-topic', default='/model/test_sphere/odometry')
    p.add_argument('--robot-radius', type=float, default=0.32)
    p.add_argument('--sphere-radius', type=float, default=0.3)
    p.add_argument('--no-sim-time', dest='use_sim_time', action='store_false')
    return p.parse_args(remove_ros_args(sys.argv)[1:])


def wait_until_sim_time(node, seconds):
    while rclpy.ok() and node.now_s() < seconds:
        threading.Event().wait(0.01)


def main():
    args = parse_args()
    rclpy.init()

    recorder = Recorder(args)
    executor = SingleThreadedExecutor()
    executor.add_node(recorder)
    threading.Thread(target=executor.spin, daemon=True).start()

    navigator = BasicNavigator()
    navigator.set_parameters([Parameter('use_sim_time', Parameter.Type.BOOL, args.use_sim_time)])
    # no AMCL with SLAM; 'robot_localization' makes it skip waiting for a localizer
    navigator.waitUntilNav2Active(localizer='robot_localization')

    navigator.info(f'waiting for TF {args.global_frame} -> {args.robot_frame}')
    while rclpy.ok() and recorder.robot_pose() is None:
        threading.Event().wait(0.1)
    # with use_sim_time the clock reads 0 until the first /clock message arrives
    while rclpy.ok() and args.use_sim_time and recorder.now_s() <= 0.0:
        threading.Event().wait(0.05)
    if recorder.now_s() > args.goal_time:
        if args.goal_time > 0.0:
            navigator.warn(f'sim time is already {recorder.now_s():.1f} s, past --goal-time '
                           f'{args.goal_time:.1f} s, sending the goal now')
    else:
        navigator.info(f'sim time is {recorder.now_s():.1f} s, sending the goal at {args.goal_time:.1f} s')
        wait_until_sim_time(recorder, args.goal_time)

    goal = PoseStamped()
    goal.header.frame_id = args.global_frame
    goal.header.stamp = navigator.get_clock().now().to_msg()
    goal.pose.position.x = args.x
    goal.pose.position.y = args.y
    goal.pose.orientation.z = math.sin(args.yaw / 2.0)
    goal.pose.orientation.w = math.cos(args.yaw / 2.0)

    start_pose = recorder.robot_pose()
    goal_sim_time = recorder.now_s()
    recorder.start()
    if not navigator.goToPose(goal):
        navigator.error('goal was rejected')
        recorder.stop()
        rclpy.shutdown()
        sys.exit(1)

    timed_out = False
    while not navigator.isTaskComplete():
        feedback = navigator.getFeedback()
        if feedback:
            recorder.set_feedback(feedback.distance_remaining, feedback.number_of_recoveries)
        if recorder.elapsed() > args.timeout and not timed_out:
            navigator.warn(f'no result after {args.timeout:.0f} s, canceling')
            navigator.cancelTask()
            timed_out = True

    result = navigator.getResult()
    duration = recorder.elapsed()
    recorder.stop()
    end_pose = recorder.robot_pose()

    result_name = {TaskResult.SUCCEEDED: 'succeeded', TaskResult.CANCELED: 'canceled',
                   TaskResult.FAILED: 'failed'}.get(result, 'unknown')
    if timed_out:
        result_name = 'timeout'

    folder = os.path.join(args.out, f"{args.name}_{datetime.now().strftime('%Y%m%d_%H%M%S')}")
    os.makedirs(folder, exist_ok=True)
    with open(os.path.join(folder, 'samples.csv'), 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=COLUMNS)
        writer.writeheader()
        writer.writerows(recorder.rows)
    with open(os.path.join(folder, 'plan.csv'), 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['x', 'y'])
        writer.writerows(recorder.plan or [])
    meta = {
        'name': args.name,
        'goal': {'x': args.x, 'y': args.y, 'yaw': args.yaw},
        'start_pose': start_pose,
        'end_pose': end_pose,
        'result': result_name,
        'duration': duration,
        'goal_sim_time': goal_sim_time,
        'robot_radius': args.robot_radius,
        'sphere_radius': args.sphere_radius,
        'samples': len(recorder.rows),
        'args': vars(args),
    }
    with open(os.path.join(folder, 'meta.json'), 'w') as f:
        json.dump(meta, f, indent=2)

    navigator.info(f'{result_name} after {duration:.1f} s, {len(recorder.rows)} samples saved to {folder}')
    executor.shutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()