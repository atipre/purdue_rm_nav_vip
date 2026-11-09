#!/usr/bin/env python3
"""Read-only contact-health inspection, or explicit --drive positive-control test.

--drive requires a FRESH training world, default omni profile, manual gate,
and no other command publishers. It deliberately touches the detour obstacle,
then reverses and stops. Never use it with Nav2 or real hardware nodes.
"""
import argparse
import datetime
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from ros_gz_interfaces.msg import ParamVec
from prm_sentry_sim.collision_status import parse_status, require_fresh


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--drive', action='store_true', help='Authorize intentional contact in the isolated simulator')
    parser.add_argument('--output', type=Path, help='Exclusive result path; existing files are not overwritten')
    args = parser.parse_args()
    if args.output is not None and args.output.exists(): parser.error('Result path already exists; choose a new path before driving')
    stop = [False]
    signal.signal(signal.SIGINT, lambda *_: stop.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stop.__setitem__(0, True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('collision_measurement_check', parameter_overrides=[Parameter('use_sim_time', value=True)])
    latest = {}
    publisher = None
    record = {'success': False, 'drive_authorized': args.drive, 'checks': [], 'collisions': None}

    def receive(message):
        try:
            latest['status'] = (parse_status(message), time.monotonic())
        except ValueError as error:
            latest['error'] = str(error)

    node.create_subscription(ParamVec, '/sim/collision/status', receive, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/sim/ground_truth', lambda m: latest.update(truth=(m, time.monotonic())), qos_profile_sensor_data)

    def status():
        if 'error' in latest:
            raise RuntimeError(latest['error'])
        if 'status' not in latest:
            raise RuntimeError('No collision status')
        value, received = latest['status']
        require_fresh(value, received, time.monotonic(), node.get_clock().now().nanoseconds)
        return value

    def truth():
        if 'truth' not in latest or time.monotonic()-latest['truth'][1] > 1:
            raise RuntimeError('Physical ground truth missing/stale')
        value = latest['truth'][0]
        if value.header.frame_id != 'world' or value.child_frame_id != 'base_link':
            raise RuntimeError('Unexpected physical ground-truth frames')
        return value

    def ownership():
        for topic in ('/sim/cmd_vel_autonomous', '/sim/cmd_vel_manual'):
            expected = 1 if publisher is not None and topic.endswith('manual') else 0
            if node.count_publishers(topic) != expected:
                raise RuntimeError('Competing command publisher: '+topic)
        chassis = node.get_publishers_info_by_topic('/sim/chassis/cmd_vel')
        if len(chassis) != 1 or chassis[0].node_name != 'command_gate':
            raise RuntimeError('Requires exactly one command_gate chassis publisher')
        subscriptions = node.get_subscriber_names_and_types_by_node('command_gate', '/')
        if '/sim/cmd_vel_manual' not in dict(subscriptions):
            raise RuntimeError('Requires command_source:=manual, not an autonomous gate')

    def spin_for(seconds, velocity=0., until=None, check=False):
        started_sim = node.get_clock().now().nanoseconds()
        deadline = time.monotonic()+max(10., seconds*4)
        next_send = 0.
        while True:
            if stop[0]:
                raise RuntimeError('Interrupted')
            if time.monotonic() > deadline:
                raise RuntimeError('Simulation-time wait timed out; check clock/rendering')
            if publisher is not None and time.monotonic() >= next_send:
                ownership()
                command = Twist(); command.linear.x = velocity; publisher.publish(command)
                next_send = time.monotonic()+.1
            rclpy.spin_once(node, timeout_sec=.02)
            if check:
                current = status(); truth()
                if current['run_id'] != record['run_id'] or current['epoch'] != record['epoch']:
                    raise RuntimeError('Monitor restarted or simulation reset during check')
            if until is not None and until():
                return
            if (node.get_clock().now().nanoseconds()-started_sim)*1e-9 >= seconds:
                return

    def passed(label):
        print('PASS:', label, flush=True); record['checks'].append(label)

    try:
        deadline = time.monotonic()+30
        print('Waiting for verified contact feedback and simulation clock...', flush=True)
        while time.monotonic() < deadline and not stop[0]:
            rclpy.spin_once(node, timeout_sec=.1)
            try:
                initial = status(); break
            except (ValueError, RuntimeError):
                pass
        else:
            raise RuntimeError('Contact monitor not ready within 30 wall seconds')
        record.update(run_id=initial['run_id'], epoch=initial['epoch'], initial_episodes=initial['episodes'])
        print(f"Contact backend verified: {initial['monitored_collisions']} shapes, {initial['normal_ground_steps']} normal-ground steps.", flush=True)
        if not args.drive:
            spin_for(1., check=False)
            current = status()
            if current['run_id'] != initial['run_id'] or current['epoch'] != initial['epoch']:
                raise RuntimeError('Monitor restarted/reset during inspection')
            if current['observed_steps'] <= initial['observed_steps']:
                raise RuntimeError('Contact observation steps did not advance')
            record.update(success=True, collisions=current['episodes'])
            passed('physics contact feedback and status advance (read-only; no collision-free claim)')
            return 0
        if initial['world'] != 'training' or initial['profile'] != 'provisional_omni':
            raise RuntimeError('--drive requires the fresh default omni training world, not maze/Nav2')
        physical = truth().pose.pose
        q = physical.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        if math.hypot(physical.position.x, physical.position.y) > .1 or abs(yaw) > .1:
            raise RuntimeError('--drive requires fresh spawn near origin with zero yaw')
        if initial['episodes'] or initial['active']:
            raise RuntimeError('Fresh run required: contact counter is already nonzero/active')
        ownership()
        publisher = node.create_publisher(Twist, '/sim/cmd_vel_manual', 1)
        # Let DDS discover this publisher before checking exclusive ownership.
        ready_wall = time.monotonic()+.5
        while time.monotonic() < ready_wall:
            rclpy.spin_once(node, timeout_sec=.05)
        spin_for(1., check=True)
        idle = status()
        if idle['episodes'] or idle['active'] or idle['normal_ground_steps'] <= initial['normal_ground_steps']:
            raise RuntimeError('Idle ground contact was not excluded or did not advance')
        passed('normal support-floor contact excluded while stationary')
        print('Driving +X at 0.2 m/s until the known training obstacle is touched...', flush=True)
        spin_for(12., .2, until=lambda: status()['episodes'] > 0, check=True)
        hit = status()
        if not hit['episodes'] or hit['last_other_collision'] != 'training::detour::solid::solid':
            raise RuntimeError('Expected measured contact with training::detour::solid::solid')
        if truth().pose.pose.position.x < .5:
            raise RuntimeError('Physical motion was not established; positive control is inconclusive')
        record['first_contact'] = dict(hit.values, stamp_ns=hit.stamp_ns)
        passed('intentional robot-obstacle contact detected from physical contacts')
        spin_for(.3, .2, check=True)
        spin_for(.5, 0., check=True)
        spin_for(1.5, -.2, check=True)
        spin_for(1., 0., check=True)
        separated = status()
        if separated['active']:
            raise RuntimeError('Contact did not clear after reverse; inspect simulation')
        count = separated['episodes']
        position = truth().pose.pose.position
        start_xy = (position.x, position.y)
        spin_for(.5, 0., check=True)
        final = status(); physical = truth().pose.pose.position
        if final['episodes'] != count or math.dist(start_xy, (physical.x, physical.y)) > .02:
            raise RuntimeError('New contact or residual motion during final idle interval')
        record.update(success=True, collisions=final['episodes'])
        passed('contact clears after separation; robot stops without new idle episodes')
        print('These are proposed simulator diagnostic bounds, not hardware guarantees.')
        return 0
    except (RuntimeError, ValueError) as error:
        record['error'] = str(error); print('FAIL:', error, flush=True); return 1
    finally:
        if publisher is not None:
            for _ in range(5):
                publisher.publish(Twist()); rclpy.spin_once(node, timeout_sec=.03)
        if 'status' in latest:
            record['final_status'] = dict(latest['status'][0].values, stamp_ns=latest['status'][0].stamp_ns)
        output = args.output or Path('results')/('collision_check_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'.json')
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open('x') as stream:
            json.dump(record, stream, indent=2); stream.write('\n')
        print('Saved:', output)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
