#!/usr/bin/env python3
"""Isolated backend watchdog test. Launch sim with start_gate:=false first.

Explicit --drive required. Publishes directly to /sim/chassis/cmd_vel in this
diagnostic only, simulating a bridge/gate disappearing after a moving command.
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true')
    args = parser.parse_args()
    if not args.drive:
        parser.error('Pass --drive to authorize this isolated simulation diagnostic')
    rclpy.init()
    node = Node('backend_timeout_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
    pub = node.create_publisher(Twist, '/sim/chassis/cmd_vel', 1)
    latest = {}
    node.create_subscription(Odometry, '/sim/ground_truth', lambda m: latest.update(gt=(m, time.monotonic())), qos_profile_sensor_data)

    def wait(duration, send=False):
        deadline = time.monotonic()+duration
        while time.monotonic() < deadline:
            if send:
                msg = Twist(); msg.linear.x = .15; pub.publish(msg)
            rclpy.spin_once(node, timeout_sec=.05)

    def pose():
        if 'gt' not in latest or time.monotonic()-latest['gt'][1] > 1:
            raise RuntimeError('Ground truth missing/stale')
        p = latest['gt'][0].pose.pose.position
        return p.x, p.y

    try:
        wait(2)
        if node.count_publishers('/sim/chassis/cmd_vel') != 1:
            raise RuntimeError('Requires start_gate:=false and no other chassis command publisher')
        start = pose()
        if math.hypot(*start) > .1:
            raise RuntimeError('Use a fresh training world at origin')
        wait(1.2, send=True)
        moving = pose()
        if math.dist(start, moving) < .05:
            raise RuntimeError('Robot did not move; watchdog test would be inconclusive')
        wait(1.2)  # No zero sent: only the simulator-side watchdog can expire.
        stopped = pose(); wait(.5); final = pose()
        drift = math.dist(stopped, final)
        if drift > .02:
            raise RuntimeError(f'Backend did not stop: {drift:.3f} m drift')
        print(f'PASS: moving backend stopped after command stream vanished; drift {drift:.3f} m')
        print('Thresholds are proposed diagnostic bounds, not hardware stopping guarantees.')
        return 0
    finally:
        for _ in range(5):
            pub.publish(Twist()); rclpy.spin_once(node, timeout_sec=.03)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
