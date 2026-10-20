#!/usr/bin/env python3
"""Finite live omni motion check in a fresh training world. Requires --drive.

Uses physical world-pose output for motion checks, not command-integrated odom.
Proposed diagnostic thresholds below are not semester acceptance criteria.
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def yaw(q):
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


def angle_delta(a, b):
    return math.atan2(math.sin(a-b), math.cos(a-b))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true', help='Authorize simulated movement; start a fresh training world first')
    args = parser.parse_args()
    if not args.drive:
        parser.error('Pass --drive to move the provisional simulation robot')
    rclpy.init()
    node = Node('omni_motion_smoke', parameter_overrides=[Parameter('use_sim_time', value=True)])
    publisher = node.create_publisher(Twist, '/sim/cmd_vel_manual', 1)
    inactive = node.create_publisher(Twist, '/sim/cmd_vel_autonomous', 1)
    latest = {}
    node.create_subscription(Odometry, '/sim/ground_truth', lambda m: latest.update(gt=(m, time.monotonic())), qos_profile_sensor_data)
    errors = []

    def snapshot():
        if 'gt' not in latest or time.monotonic()-latest['gt'][1] > 1:
            raise RuntimeError('Missing/stale physical ground truth')
        m = latest['gt'][0]
        if (m.header.frame_id, m.child_frame_id) != ('world', 'base_link'):
            raise RuntimeError('Unexpected ground-truth frames')
        p = m.pose.pose
        return p.position.x, p.position.y, yaw(p.orientation), p.position.z

    def tick(duration, command=None, destination=None):
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            if command is not None:
                msg = Twist(); msg.linear.x, msg.linear.y, msg.angular.z = command
                (destination or publisher).publish(msg)
            rclpy.spin_once(node, timeout_sec=0.05)

    def check_motion(label, command):
        before = snapshot()
        tick(1.5, command)
        after = snapshot()
        tick(0.8, (0., 0., 0.))
        dx, dy = after[0]-before[0], after[1]-before[1]
        bx = math.cos(before[2])*dx+math.sin(before[2])*dy
        by = -math.sin(before[2])*dx+math.cos(before[2])*dy
        vx, vy, wz = command
        if vx or vy:
            norm = math.hypot(vx, vy)
            along, cross = (bx*vx+by*vy)/norm, (-bx*vy+by*vx)/norm
            ok = along > 0.05 and abs(cross) < max(0.04, 0.35*along)
            detail = f'body displacement=({bx:.3f},{by:.3f}) m'
        else:
            change = angle_delta(after[2], before[2])
            ok = change*wz > 0 and abs(change) > 0.15
            detail = f'yaw change={change:.3f} rad'
        print(('PASS' if ok else 'FAIL')+f': {label}: {detail}')
        if not ok:
            errors.append(label)
        # Returns translation trials toward their starting position.
        if vx or vy:
            tick(1.5, (-vx, -vy, 0.)); tick(0.8, (0., 0., 0.))

    try:
        deadline = time.monotonic()+10
        while ('gt' not in latest or publisher.get_subscription_count() == 0) and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        tick(0.8, (0., 0., 0.))
        start = snapshot()
        if math.hypot(start[0], start[1]) > 0.1 or abs(start[2]) > 0.1:
            raise RuntimeError('Start a fresh training world at origin before this motion test')
        # A message stream from the unselected source must not drive the robot.
        tick(1.0, (0.2, 0., 0.), inactive)
        after = snapshot()
        if math.hypot(after[0]-start[0], after[1]-start[1]) > 0.03:
            errors.append('inactive source moved robot')
        for label, command in [('forward', (.15, 0., 0.)), ('backward', (-.15, 0., 0.)),
                               ('left', (0., .15, 0.)), ('right', (0., -.15, 0.)),
                               ('diagonal', (.12, .12, 0.)), ('counterclockwise', (0., 0., .4)),
                               ('forward at rotated heading', (.15, 0., 0.)),
                               ('sideways at rotated heading', (0., .15, 0.))]:
            check_motion(label, command)
        tick(0.8, (.15, 0., 0.))
        tick(1.0)  # Publisher stops transmitting: ROS watchdog must expire.
        a = snapshot(); tick(0.5); b = snapshot()
        if math.hypot(b[0]-a[0], b[1]-a[1]) > 0.02 or abs(angle_delta(b[2], a[2])) > 0.03:
            errors.append('stale-command stop')
        if abs(b[3]-start[3]) > 0.03:
            errors.append('base height/stability')
        if errors:
            raise RuntimeError(', '.join(errors))
        print('PASS: omni axes, rotated axes, source isolation, and stale-command stop')
        print('NOT CHECKED: gate-crash/backend timeout, collisions, perception fidelity, navigation')
        return 0
    finally:
        for _ in range(5):
            publisher.publish(Twist()); rclpy.spin_once(node, timeout_sec=0.03)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
