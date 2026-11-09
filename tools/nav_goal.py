#!/usr/bin/env python3
"""Send one simulated Nav2 goal and record action outcome + independent pose error.

No command publishers are created. Cancellation goes through NavigateToPose.
"""
import argparse
import datetime
import json
import math
from pathlib import Path
import signal
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from ros_gz_interfaces.msg import ParamVec
from prm_sentry_sim.collision_status import parse_status, require_fresh, CollisionWindow
from prm_sentry_bringup.readiness import NavigationProbe
from prm_sentry_bringup.observations import StopObservation


def localization_from_velocity_topic(topic):
    modes = {'/sim/ground_truth': 'ground_truth', '/sim/odom': 'amcl'}
    if topic not in modes:
        raise ValueError('Unknown navigation velocity input; cannot identify supported localization mode')
    return modes[topic]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--x', required=True, type=float)
    parser.add_argument('--y', required=True, type=float)
    parser.add_argument('--yaw', default=0., type=float)
    parser.add_argument('--timeout', default=120., type=float, help='Wall-clock deadline')
    parser.add_argument('--cancel-after', type=float, help='Deliberately cancel after this many wall seconds')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--localization', default='auto', choices=['auto', 'ground_truth', 'amcl'],
                        help='Check expected mode; auto identifies the supported launch from its velocity input')
    parser.add_argument('--require-collision-monitor', action='store_true',
                        help='Refuse motion unless fresh contact measurement is ready; lost coverage invalidates metrics')
    parser.add_argument('--ready-timeout', type=float, default=45., help='Wall-time readiness deadline, separate from goal timeout')
    args = parser.parse_args()
    if args.output is not None and args.output.exists(): parser.error('Result path already exists; choose a new path before sending motion')
    if not all(math.isfinite(x) for x in (args.x, args.y, args.yaw, args.timeout, args.ready_timeout)) or min(args.timeout, args.ready_timeout) <= 0:
        parser.error('Goal and timeout must be finite; timeout must be positive')
    if args.cancel_after is not None and (not math.isfinite(args.cancel_after) or args.cancel_after <= 0):
        parser.error('cancel-after must be finite and positive')
    stopped = [False]
    signal.signal(signal.SIGINT, lambda *_: stopped.__setitem__(0, True))
    signal.signal(signal.SIGTERM, lambda *_: stopped.__setitem__(0, True))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('sim_navigation_goal', parameter_overrides=[Parameter('use_sim_time', value=True)])
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')
    latest = {}
    collision_window = [None]

    def collision_callback(message):
        try:
            status = parse_status(message)
            latest['collision'] = (status, time.monotonic())
            if collision_window[0] is not None:
                collision_window[0].update(status)
        except ValueError as error:
            latest['collision_error'] = str(error)
            if collision_window[0] is not None:
                collision_window[0].error = str(error)

    node.create_subscription(ParamVec, '/sim/collision/status', collision_callback, qos_profile_sensor_data)
    node.create_subscription(Odometry, '/sim/ground_truth', lambda msg: latest.update(gt=(msg, time.monotonic())), qos_profile_sensor_data)
    record = {'goal': {'x': args.x, 'y': args.y, 'yaw': args.yaw}, 'localization': 'unverified',
              'success': False, 'status': 'not_sent', 'collisions': None,
              'collision_method': 'unavailable: no verified contact measurement window',
              'collision_measurement_ready': False, 'collision_free': None, 'attempted': 0}
    handle = None
    probe = NavigationProbe(node, args.localization)

    def await_future(future, seconds):
        deadline = time.monotonic()+seconds
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if not future.done():
            raise RuntimeError('Action operation timed out')
        return future.result()

    try:
        report = probe.wait(args.ready_timeout, interrupted=lambda: stopped[0])
        record['preflight'] = report
        if not report['ready'] or stopped[0]:
            record['failure_category'] = 'setup_failure'
            raise RuntimeError('Preflight failed: '+'; '.join(report['blockers']))
        print('Preflight passed; waiting for navigation action and evaluation truth...', flush=True)
        ready_deadline = time.monotonic()+30
        while not stopped[0] and time.monotonic() < ready_deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if client.server_is_ready() and 'gt' in latest and node.get_clock().now().nanoseconds > 0:
                break
        if stopped[0] or not client.server_is_ready() or 'gt' not in latest:
            raise RuntimeError('Nav2 action or simulator ground truth not ready within 30 seconds')
        if time.monotonic()-latest['gt'][1] > 1:
            raise RuntimeError('Ground truth is stale')
        parameter_client = node.create_client(GetParameters, '/bt_navigator/get_parameters')
        if not parameter_client.wait_for_service(timeout_sec=5.):
            raise RuntimeError('Navigator parameters unavailable; localization mode not verified')
        request = GetParameters.Request(); request.names = ['odom_topic']
        response = await_future(parameter_client.call_async(request), 5)
        topic = response.values[0].string_value if response.values else ''
        mode = localization_from_velocity_topic(topic)
        if args.localization != 'auto' and args.localization != mode:
            raise RuntimeError(f'Expected {args.localization}, but supported launch velocity input indicates {mode}')
        record.update(localization=mode, navigation_velocity_topic=topic)
        try:
            if 'collision' not in latest:
                raise ValueError('Collision status unavailable; rebuild and restart the simulation')
            status, received = latest['collision']
            require_fresh(status, received, time.monotonic(), node.get_clock().now().nanoseconds)
            collision_window[0] = CollisionWindow(status)
        except ValueError as error:
            record['collision_measurement_error'] = str(error)
            if args.require_collision_monitor:
                raise RuntimeError(str(error)) from error
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'; goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x = args.x; goal.pose.pose.position.y = args.y
        goal.pose.pose.orientation.z = math.sin(args.yaw/2); goal.pose.pose.orientation.w = math.cos(args.yaw/2)
        handle = await_future(client.send_goal_async(goal, feedback_callback=lambda msg: latest.update(feedback=msg.feedback)), 10)
        record['attempted'] = 1
        if not handle.accepted:
            record['status'] = 'rejected'; record['failure_category'] = 'goal_rejected'
            record['rejection_diagnostics'] = probe.snapshot()
            raise RuntimeError('Goal rejected after preflight; see rejection_diagnostics (readiness can change)')
        started = time.monotonic(); sim_start = node.get_clock().now().nanoseconds
        record['action_start_simulation_seconds'] = sim_start*1e-9
        print(f'Goal accepted in {mode} mode. Wall timeout: {args.timeout:g} seconds.', flush=True)
        next_progress = started+5
        result_future = handle.get_result_async()
        cancellation = None
        while not result_future.done():
            rclpy.spin_once(node, timeout_sec=.05)
            elapsed = time.monotonic()-started
            if time.monotonic() >= next_progress:
                feedback = latest.get('feedback')
                detail = f', reported remaining {feedback.distance_remaining:.2f} m' if feedback is not None else ''
                print(f'Navigating: {elapsed:.1f} wall seconds{detail}', flush=True)
                next_progress = time.monotonic()+5
            reason = 'interrupted' if stopped[0] else 'timeout' if elapsed > args.timeout else \
                'requested' if args.cancel_after is not None and elapsed > args.cancel_after else None
            if reason and cancellation is None:
                cancellation = reason
                print(f'Requesting cancellation: {reason}', flush=True)
                await_future(handle.cancel_goal_async(), 5)
                cancel_deadline = time.monotonic()+10
            if cancellation and time.monotonic() > cancel_deadline:
                raise RuntimeError('Cancellation did not finish within 10 seconds; inspect Nav2 and stop the simulation')
        result = result_future.result()
        record.update(status=int(result.status), success=result.status == GoalStatus.STATUS_SUCCEEDED,
                      action_end_simulation_seconds=node.get_clock().now().nanoseconds*1e-9,
                      wall_seconds=time.monotonic()-started,
                      simulation_seconds=(node.get_clock().now().nanoseconds-sim_start)*1e-9,
                      cancellation=cancellation)
        if not record['success']:
            record['failure_category'] = 'canceled' if result.status == GoalStatus.STATUS_CANCELED else 'navigation_failure'
        # Action status alone does not prove stopping. No commands are sent here.
        stop_observation = StopObservation(record['action_end_simulation_seconds'], time.monotonic())
        settle = time.monotonic()+3.
        while time.monotonic() < settle and not stop_observation.confirmed:
            rclpy.spin_once(node, timeout_sec=.05)
            physical_msg = latest['gt'][0]; pose = physical_msg.pose.pose; q = pose.orientation
            stamp = physical_msg.header.stamp.sec+physical_msg.header.stamp.nanosec*1e-9
            yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
            stop_observation.add(stamp, pose.position.x, pose.position.y, yaw, time.monotonic())
        record.update(stop_observation.result())
        if time.monotonic()-latest['gt'][1] > 1:
            raise RuntimeError('Final ground truth stale; error metrics unavailable')
        physical = latest['gt'][0].pose.pose
        if latest['gt'][0].header.frame_id != 'world':
            raise RuntimeError('Expected world-aligned map ground truth')
        q = physical.orientation
        heading = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        record.update(final_xy_error_m=math.hypot(physical.position.x-args.x, physical.position.y-args.y),
                      final_yaw_error_rad=abs(math.atan2(math.sin(heading-args.yaw), math.cos(heading-args.yaw))))
        return 0 if record['success'] or (args.cancel_after is not None and result.status == GoalStatus.STATUS_CANCELED) else 1
    except Exception as error:
        record['error'] = str(error)
        if handle is not None and handle.accepted:
            try:
                await_future(handle.cancel_goal_async(), 3)
            except Exception:
                record['cancel_confirmation'] = 'unavailable; inspect/stop simulation'
        return 1
    finally:
        if collision_window[0] is not None:
            try:
                status, received = latest['collision']
                require_fresh(status, received, time.monotonic(), node.get_clock().now().nanoseconds)
            except (ValueError, KeyError) as error:
                collision_window[0].error = str(error)
            record.update(collision_window[0].result())
        output = args.output or Path('results')/('goal_'+datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%S%fZ')+'.json')
        output.parent.mkdir(parents=True, exist_ok=True)
        with output.open('x') as stream:
            json.dump(record, stream, indent=2); stream.write('\n')
        print(json.dumps(record, indent=2)); print('Saved:', output)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
