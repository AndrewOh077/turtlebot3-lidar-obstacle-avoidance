#!/usr/bin/env python3
"""
Obstacle avoidance v3: v2's state machine + a robot-width CORRIDOR check
(ROS 2 Jazzy, TurtleBot3).

v2 problem: "front" was a +/-30 deg cone. A cone widens with distance
  (at 0.7 m range it spans about +/-0.35 m sideways, ~4x the robot's
  half-width), so obstacles that are NOT in the robot's path still
  triggered turns, cutting distance traveled at larger safe distances.

v3 fix: convert each LiDAR point to robot coordinates (x forward, y left)
  and only count points inside a rectangle straight ahead:
      0 < x < SAFE_DISTANCE   and   |y| < CORRIDOR_HALF_WIDTH
  The state machine (direction commitment + hysteresis) is unchanged.

Usage:
  python3 obstacle_avoider_v3.py          # default safe distance 0.5 m
  python3 obstacle_avoider_v3.py 0.7      # safe distance 0.7 m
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
FRONT_ANGLE = 30      # [deg] used only to pick the turn direction
CORRIDOR_HALF_WIDTH = 0.20  # [m] robot half-width (~0.09 m) + 0.11 m margin
HYSTERESIS = 0.15     # [m] extra clearance required before driving forward again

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


def corridor_distance(scan, half_width=None):
    """Distance to the nearest point inside the straight corridor ahead.
    Each reading is converted to robot coordinates: x forward, y left."""
    half_width = CORRIDOR_HALF_WIDTH if half_width is None else half_width
    closest = math.inf
    for i, r in enumerate(scan.ranges):
        if not (scan.range_min < r < scan.range_max):
            continue
        a = scan.angle_min + i * scan.angle_increment
        x, y = r * math.cos(a), r * math.sin(a)
        if x > 0 and abs(y) < half_width:
            closest = min(closest, x)
    return closest


def decide(scan, state):
    """State machine step. state is 'FORWARD', 'TURN LEFT' or 'TURN RIGHT'.
    Returns (linear_speed, angular_speed, new_state, front_distance)."""
    front = corridor_distance(scan)

    if state == 'FORWARD':
        if front > SAFE_DISTANCE:
            return FORWARD_SPEED, 0.0, 'FORWARD', front
        # Obstacle ahead: pick the more open side ONCE and commit to it
        left = min_distance(scan, 30, 90)
        right = min_distance(scan, -90, -30)
        state = 'TURN LEFT' if left > right else 'TURN RIGHT'

    # Turning: keep the same direction until clearly free (hysteresis)
    if front > SAFE_DISTANCE + HYSTERESIS:
        return FORWARD_SPEED, 0.0, 'FORWARD', front
    angular = TURN_SPEED if state == 'TURN LEFT' else -TURN_SPEED
    return 0.0, angular, state, front


class ObstacleAvoider(Node):
    def __init__(self):
        super().__init__('obstacle_avoider_v3')
        msg_type = TwistStamped if USE_STAMPED else Twist
        self.pub = self.create_publisher(msg_type, '/cmd_vel', 10)
        self.sub = self.create_subscription(LaserScan, '/scan', self.on_scan, 10)
        self.state = 'FORWARD'
        self.get_logger().info(
            f'[v3] Started. Safe distance = {SAFE_DISTANCE} m, '
            f'corridor = +/-{CORRIDOR_HALF_WIDTH} m, '
            f'hysteresis = {HYSTERESIS} m. Waiting for /scan...')

    def on_scan(self, scan):
        linear, angular, new_state, front = decide(scan, self.state)
        self.send(linear, angular)
        if new_state != self.state:   # log only on state changes
            self.get_logger().info(f'{new_state:11s} (front {front:.2f} m)')
            self.state = new_state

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
