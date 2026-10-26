#!/usr/bin/env python3
"""Read-only live topic check. Run after sim.launch.py; no motion commands sent."""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, LaserScan


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=10)
    parser.add_argument('--scan-frame', default='debug_scan_link', help='Use lidar_link for the legacy differential profile')
    parser.add_argument('--odom-child', default='base_link', choices=['base_link', 'base_footprint'],
                        help='Use base_footprint in AMCL/planar-odometry mode')
    args = parser.parse_args()
    if not math.isfinite(args.duration) or args.duration < 2:
        parser.error('duration must be finite and at least 2 seconds')
    rclpy.init()
    node = Node('inspect_sim', parameter_overrides=[Parameter('use_sim_time', value=True)])
    samples = {name: [] for name in ('clock', 'odom', 'scan', 'imu', 'ground_truth')}
    errors = []

    def receive(name, msg):
        stamp = seconds(msg.clock if name == 'clock' else msg.header.stamp)
        if samples[name] and stamp < samples[name][-1]:
            errors.append(f'{name}: timestamp reversed; restart checker after world reset')
        samples[name].append(stamp)
        if name == 'scan':
            if msg.header.frame_id != args.scan_frame:
                errors.append(f'scan frame: {msg.header.frame_id!r}')
            if not any(math.isfinite(x) and msg.range_min <= x <= msg.range_max for x in msg.ranges):
                errors.append('scan: no finite obstacle returns in enclosed training world')
        if name == 'imu' and msg.header.frame_id != 'imu_link':
            errors.append(f'imu frame: {msg.header.frame_id!r}')
        if name == 'odom' and (msg.header.frame_id, msg.child_frame_id) != ('odom', args.odom_child):
            errors.append(f'odom frames: {msg.header.frame_id}, {msg.child_frame_id}')

    subscriptions = []
    for name, topic, msg_type in [
        ('clock', '/clock', Clock), ('odom', '/sim/odom', Odometry),
        ('scan', '/sim/scan', LaserScan), ('imu', '/sim/imu', Imu),
        ('ground_truth', '/sim/ground_truth', Odometry),
    ]:
        subscriptions.append(node.create_subscription(
            msg_type, topic, lambda msg, name=name: receive(name, msg), qos_profile_sensor_data))
    try:
        deadline = time.monotonic() + args.duration
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        for name, stamps in samples.items():
            if len(stamps) < 2 or stamps[-1] <= stamps[0]:
                errors.append(f'{name}: missing or nonadvancing data ({len(stamps)} samples)')
            else:
                print(f'{name}: {len(stamps)} samples, {(len(stamps)-1)/(stamps[-1]-stamps[0]):.1f} Hz in simulation time')
        if samples['clock']:
            for name, stamps in samples.items():
                if stamps and name != 'clock' and abs(stamps[-1]-samples['clock'][-1]) > 0.5:
                    errors.append(f'{name}: over 0.5 simulation seconds from latest clock (proposed diagnostic bound)')
        for error in sorted(set(errors)):
            print('FAIL:', error)
        print('PASS: live data checks' if not errors else 'FAIL: live data checks')
        print('This check does not establish physical stability, motion axes, TF uniqueness or localization accuracy.')
        return 1 if errors else 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
