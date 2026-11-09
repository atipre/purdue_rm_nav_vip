#!/usr/bin/env python3
"""Read-only Nav2 readiness check. Does not initialize localization or send goals."""
import argparse
import json
import math
from pathlib import Path
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from prm_sentry_bringup.readiness import NavigationProbe


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--localization', choices=['auto', 'amcl', 'ground_truth'], default='auto')
    parser.add_argument('--timeout', type=float, default=30.)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.output is not None and args.output.exists(): parser.error('Output already exists; choose a new path')
    if not math.isfinite(args.timeout) or args.timeout <= 0: parser.error('timeout must be positive/finite')
    rclpy.init()
    node = Node('navigation_preflight', parameter_overrides=[Parameter('use_sim_time', value=True)])
    try:
        report = NavigationProbe(node, args.localization).wait(args.timeout)
        print(json.dumps(report, indent=2))
        if args.output:
            args.output.parent.mkdir(parents=True, exist_ok=True)
            with args.output.open('x') as stream: json.dump(report, stream, indent=2); stream.write('\n')
        return 0 if report['ready'] else 1
    finally:
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': raise SystemExit(main())
