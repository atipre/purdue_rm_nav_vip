#!/usr/bin/env python3
"""Submit an explicit map/base_footprint initial guess to active AMCL.

Inputs are user-supplied map meters/radians, not read from Gazebo ground truth.
"""
import argparse
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.executors import ExternalShutdownException
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.srv import SetInitialPose
from prm_sentry_bringup.initial_pose import initial_pose


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--x', required=True, type=float)
    parser.add_argument('--y', required=True, type=float)
    parser.add_argument('--yaw', default=0., type=float)
    parser.add_argument('--xy-stddev', default=.25, type=float, help='Meters; initial uncertainty, not measured sensor noise')
    parser.add_argument('--yaw-stddev', default=.15, type=float, help='Radians')
    parser.add_argument('--timeout', default=30., type=float, help='Wall seconds')
    args = parser.parse_args()
    try:
        guess = initial_pose(args.x, args.y, args.yaw, args.xy_stddev, args.yaw_stddev)
        if not math.isfinite(args.timeout) or args.timeout <= 0:
            raise ValueError('Timeout must be finite and positive')
    except ValueError as error:
        parser.error(str(error))
    rclpy.init()
    node = Node('sim_amcl_initial_pose', parameter_overrides=[Parameter('use_sim_time', value=True)])
    state = node.create_client(GetState, '/amcl/get_state')
    client = node.create_client(SetInitialPose, '/set_initial_pose')
    deadline = time.monotonic()+args.timeout

    def wait(future):
        while not future.done() and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not future.done():
            raise RuntimeError('AMCL initialization timed out')
        return future.result()

    try:
        print('Waiting for active AMCL and simulation clock...', flush=True)
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
            if state.service_is_ready() and client.service_is_ready() and node.get_clock().now().nanoseconds > 0:
                if wait(state.call_async(GetState.Request())).current_state.id == State.PRIMARY_STATE_ACTIVE:
                    break
        else:
            raise RuntimeError('AMCL is not active or simulation clock is unavailable')
        guess.header.stamp = node.get_clock().now().to_msg()
        request = SetInitialPose.Request(); request.pose = guess
        wait(client.call_async(request))
        print('Initial guess submitted. This is not a convergence check. Wait for Nav2 active and inspect /amcl_pose.', flush=True)
        return 0
    except (RuntimeError, KeyboardInterrupt, ExternalShutdownException) as error:
        print('Initial pose not confirmed:', error)
        return 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
