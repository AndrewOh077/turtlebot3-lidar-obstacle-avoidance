#!/usr/bin/env python3
"""
Performance evaluator for the obstacle-avoidance robot.

Records over a fixed duration (simulation time):
  - distance_m       : total distance traveled, integrated from /odom
  - avg_speed_mps    : distance / duration
  - danger_events    : times the closest LiDAR reading dropped below 0.18 m (near-collision)
  - min_clearance_m  : closest approach to any obstacle
  - stuck_time_s     : time spent moving < 5 cm per 5 s window (stuck / spinning in place)
  - state_switches   : how often the command changed between FORWARD / LEFT / RIGHT
                       (high = chattering or oscillating)

Prints a summary and appends one row to ~/results.csv.

Usage:
  python3 metrics.py 120 safe0.5     # measure for 120 s, label the run 'safe0.5'
"""
import csv
import math
import os
import sys

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, TwistStamped
from sensor_msgs.msg import LaserScan

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0
LABEL = sys.argv[2] if len(sys.argv) > 2 else 'run'
DANGER = 0.18        # [m] near-collision threshold
STUCK_WINDOW = 5.0   # [s] window for stuck detection
STUCK_DIST = 0.05    # [m] min displacement per window
RESULTS = os.path.expanduser('~/results.csv')
USE_STAMPED = os.environ.get('ROS_DISTRO', 'jazzy') != 'humble'


def stamp_sec(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


class Metrics(Node):
    def __init__(self):
        super().__init__('metrics')
        self.create_subscription(Odometry, '/odom', self.on_odom, 10)
        self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.create_subscription(TwistStamped if USE_STAMPED else Twist,
                                 '/cmd_vel', self.on_cmd, 10)

        self.start = None        # start time (sim time, from message stamps)
        self.last_pos = None
        self.distance = 0.0
        self.window_start = None  # (t, x, y) for stuck detection
        self.stuck_time = 0.0
        self.danger_count = 0
        self.in_danger = False
        self.min_clear = math.inf
        self.cmd_state = None
        self.switches = 0
        self.next_report = 30.0
        self.done = False
        self.get_logger().info(f'[{LABEL}] Measuring for {DURATION:.0f} s. Waiting for /odom...')

    def on_odom(self, msg):
        if self.done:
            return
        t = stamp_sec(msg)
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y

        if self.start is None:
            self.start = t
            self.last_pos = (x, y)
            self.window_start = (t, x, y)
            return

        # Accumulate distance (ignore teleports, e.g. after a simulation reset)
        step = math.dist((x, y), self.last_pos)
        if step < 0.5:
            self.distance += step
        self.last_pos = (x, y)

        # Every window: if the robot barely moved, count the window as stuck time
        wt, wx, wy = self.window_start
        if t - wt >= STUCK_WINDOW:
            if math.dist((x, y), (wx, wy)) < STUCK_DIST:
                self.stuck_time += t - wt
            self.window_start = (t, x, y)

        elapsed = t - self.start
        if elapsed >= self.next_report:
            self.get_logger().info(f'  t={elapsed:.0f} s | distance {self.distance:.2f} m | danger {self.danger_count} | switches {self.switches}')
            self.next_report += 30.0
        if elapsed >= DURATION:
            self.finish(elapsed)

    def on_scan(self, scan):
        if self.done or self.start is None:
            return
        valid = [r for r in scan.ranges if scan.range_min < r < scan.range_max]
        if not valid:
            return
        m = min(valid)
        self.min_clear = min(self.min_clear, m)
        if m < DANGER and not self.in_danger:   # count only on entering the danger zone
            self.danger_count += 1
        self.in_danger = m < DANGER

    def on_cmd(self, msg):
        if self.done or self.start is None:
            return
        twist = msg.twist if USE_STAMPED else msg
        if twist.linear.x > 0.01:
            state = 'F'
        elif twist.angular.z > 0.01:
            state = 'L'
        elif twist.angular.z < -0.01:
            state = 'R'
        else:
            state = 'S'
        if self.cmd_state is not None and state != self.cmd_state:
            self.switches += 1
        self.cmd_state = state

    def finish(self, elapsed):
        self.done = True
        row = {
            'label': LABEL,
            'duration_s': round(elapsed, 1),
            'distance_m': round(self.distance, 2),
            'avg_speed_mps': round(self.distance / elapsed, 3),
            'danger_events': self.danger_count,
            'min_clearance_m': round(self.min_clear, 3),
            'stuck_time_s': round(self.stuck_time, 1),
            'state_switches': self.switches,
        }
        # Append the row; if an older results file lacks new columns,
        # rewrite it with the new header (old rows get blank values).
        rows = []
        if os.path.exists(RESULTS):
            with open(RESULTS, newline='') as f:
                rows = list(csv.DictReader(f))
        rows.append(row)
        with open(RESULTS, 'w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=list(row), restval='-')
            w.writeheader()
            w.writerows(rows)

        print('\n===== RESULTS =====')
        for k, v in row.items():
            print(f'  {k:16s} {v}')
        print('Saved to ~/results.csv\n')


def main():
    rclpy.init()
    node = Metrics()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
