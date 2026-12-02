#!/usr/bin/env python3
"""
Reactive obstacle avoidance for TurtleBot3 using a 2D LiDAR (ROS 2 Jazzy).

Behavior:
  - Subscribe to /scan (LaserScan)
  - If the front sector is clear, drive forward
  - If an obstacle is closer than SAFE_DISTANCE, rotate in place
    toward the side (left/right) with more free space
  - Publish velocity commands on /cmd_vel

Usage:
  python3 obstacle_avoider.py          # default safe distance 0.5 m
  python3 obstacle_avoider.py 0.3      # safe distance 0.3 m
"""
import math
import os
import signal
import sys

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, TwistStamped

# ---- Tunable parameters ----
SAFE_DISTANCE = float(sys.argv[1]) if len(sys.argv) > 1 else 0.5  # [m] obstacle threshold
FORWARD_SPEED = 0.15  # [m/s]
TURN_SPEED = 0.8      # [rad/s]
FRONT_ANGLE = 30      # [deg] front sector is +/- this angle

# TurtleBot3 on Jazzy expects TwistStamped on /cmd_vel; Humble uses Twist.
USE_STAMPED = os.environ.get('ROS_DISTRO', 'jazzy') != 'humble'


def min_distance(scan, start_deg, end_deg):
    """Closest valid range within [start_deg, end_deg].
    0 deg = robot front, positive = left (counter-clockwise)."""
    closest = math.inf
    for i, r in enumerate(scan.ranges):
        # Skip invalid readings (inf, nan, out of sensor range)
        if not (scan.range_min < r < scan.range_max):
            continue
        angle = math.degrees(scan.angle_min + i * scan.angle_increment)
        angle = (angle + 180) % 360 - 180   # wrap to [-180, 180)
        if start_deg <= angle <= end_deg:
            closest = min(closest, r)
    return closest


def decide(scan):
    """Decision logic: returns (linear_speed, angular_speed, status_text)."""
    front = min_distance(scan, -FRONT_ANGLE, FRONT_ANGLE)
    if front > SAFE_DISTANCE:
        return FORWARD_SPEED, 0.0, f'FORWARD     (front {front:.2f} m)'

    left = min_distance(scan, 30, 90)
    right = min_distance(scan, -90, -30)
    if left > right:
        return 0.0, TURN_SPEED, f'TURN LEFT   (front {front:.2f} m)'
    return 0.0, -TURN_SPEED, f'TURN RIGHT  (front {front:.2f} m)'


class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('obstacle_avoider')
        msg_type = TwistStamped if USE_STAMPED else Twist
        self.pub = self.create_publisher(msg_type, '/cmd_vel', 10)
        self.sub = self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.last_state = ''
        self.get_logger().info(f'Started. Safe distance = {SAFE_DISTANCE} m. Waiting for /scan...')

    def on_scan(self, scan):
        linear, angular, status = decide(scan)
        self.send(linear, angular)
        state = status.split('(')[0].strip()
        if state != self.last_state:   # log only on state changes
            self.get_logger().info(status)
            self.last_state = state

    def send(self, linear, angular):
        if USE_STAMPED:
            msg = TwistStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            twist = msg.twist
        else:
            msg = Twist()
            twist = msg
        twist.linear.x = linear
        twist.angular.z = angular
        self.pub.publish(msg)


def _raise_interrupt(signum, frame):
    raise KeyboardInterrupt


def main():
    # Handle Ctrl+C / kill ourselves so the ROS context is still alive
    # when we send the final stop command (otherwise the robot keeps
    # executing its last velocity command after this node dies).
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGTERM, _raise_interrupt)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.send(0.0, 0.0)   # always stop the robot on exit
        node.get_logger().info('Stopped. Sent zero velocity.')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
