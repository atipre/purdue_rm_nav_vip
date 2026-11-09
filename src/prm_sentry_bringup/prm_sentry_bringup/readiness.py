"""Read-only preflight. An action endpoint existing does not mean Nav2 is active."""
import math
import time

import rclpy
from rclpy.duration import Duration
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from lifecycle_msgs.srv import GetState
from rcl_interfaces.srv import GetParameters
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformListener


def blockers(facts):
    """Pure policy, also used by tests. Unknown is never ready."""
    errors = []
    for key, explanation in (
        ('clock_advancing', 'Simulation clock absent or paused'),
        ('map_valid', 'Map missing/invalid; check map_server'),
        ('scan_fresh', 'Navigation scan missing/stale/invalid; check bridge and stress pipeline'),
        ('scan_tf', 'Scan frame cannot be transformed to base_link at its acquisition time'),
        ('truth_fresh', 'Evaluation ground truth missing/stale'),
        ('tf_current', 'Current map->base_link TF unavailable; check initialization and TF chain'),
        ('tf_unique', 'TF ownership missing, inconsistent or changed; inspect observed_tf_sources and parents'),
        ('parameters_valid', 'Navigation mode, controller or simulation-time parameters unverified'),
    ):
        if not facts.get(key): errors.append(explanation)
    for name, state in facts.get('lifecycle', {}).items():
        if state != 3: errors.append(f'{name} lifecycle is {state!r}, not active [3]')
    if not facts.get('lifecycle'): errors.append('Lifecycle states unavailable')
    if facts.get('mode') == 'amcl' and not facts.get('amcl_initialized'):
        errors.append('AMCL pose not received: submit an explicit initial guess; never seed from truth')
    return errors


class NavigationProbe:
    def __init__(self, node, expected_mode='auto'):
        self.node, self.expected_mode = node, expected_mode
        self.buffer = Buffer(cache_time=Duration(seconds=10))
        self.listener = TransformListener(self.buffer, node, spin_thread=False)
        self.messages, self.states, self.parameters, self.edges = {}, {}, {}, {}
        self.mode = None
        self.clock_ns = 0; self.clock_changed = 0.; self.last_poll = -100.
        self.clients, self.pending = {}, {}
        transient = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                               reliability=ReliabilityPolicy.RELIABLE)
        self.subscriptions = [
            node.create_subscription(OccupancyGrid, '/map', lambda m: self.receive('map', m), transient),
            node.create_subscription(Odometry, '/sim/ground_truth', lambda m: self.receive('truth', m), qos_profile_sensor_data),
            node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: self.receive('amcl', m), transient),
            node.create_subscription(TFMessage, '/tf', self.tf, qos_profile_sensor_data),
            node.create_subscription(TFMessage, '/tf_static', self.tf, transient),
        ]
        self.scan_topic = None
        self.services = {name: (GetState, ['state']) for name in
                         ('map_server', 'controller_server', 'planner_server', 'behavior_server', 'bt_navigator')}
        self.param_requests = {
            'map_server': ['use_sim_time'],
            'planner_server': ['use_sim_time'],
            'behavior_server': ['use_sim_time'],
            'bt_navigator': ['use_sim_time', 'odom_topic'],
            'controller_server': ['use_sim_time', 'odom_topic', 'FollowPath.plugin'],
            'local_costmap/local_costmap': ['use_sim_time', 'obstacle_layer.scan.topic'],
            'global_costmap/global_costmap': ['use_sim_time', 'obstacle_layer.scan.topic'],
        }

    def receive(self, key, message):
        self.messages[key] = (message, time.monotonic())

    def tf(self, message, info):
        source = bytes(info.publisher_gid).hex()
        for t in message.transforms:
            self.edges.setdefault((t.header.frame_id, t.child_frame_id), set()).add(source)

    def poll(self):
        now = time.monotonic()
        clock = self.node.get_clock().now().nanoseconds
        if clock != self.clock_ns:
            self.clock_ns = clock; self.clock_changed = now
        for key, (future, started) in list(self.pending.items()):
            if future.done():
                try:
                    result = future.result()
                    if key[0] == 'state': self.states[key[1]] = (result.current_state.id, now)
                    else: self.parameters[key[1]] = dict(zip(self.param_requests[key[1]], result.values))
                except Exception:
                    pass
                del self.pending[key]
            elif now-started > 3:
                future.cancel(); del self.pending[key]
        if now-self.last_poll < .5: return
        self.last_poll = now
        for name in self.services:
            self.request('state', name, GetState, GetState.Request())
        for name, fields in list(self.param_requests.items()):
            request = GetParameters.Request(); request.names = fields
            self.request('params', name, GetParameters, request)
        bt = self.parameters.get('bt_navigator', {})
        topic = getattr(bt.get('odom_topic'), 'string_value', '')
        self.mode = {'/sim/ground_truth': 'ground_truth', '/sim/odom': 'amcl'}.get(topic)
        if self.mode == 'amcl':
            self.services['amcl'] = (GetState, ['state'])
            self.param_requests['amcl'] = ['use_sim_time']
        costmap = self.parameters.get('local_costmap/local_costmap', {})
        scan_topic = getattr(costmap.get('obstacle_layer.scan.topic'), 'string_value', '')
        if scan_topic and scan_topic != self.scan_topic:
            if self.scan_topic is not None: self.messages.pop('scan', None)
            self.scan_topic = scan_topic
            self.subscriptions.append(self.node.create_subscription(
                LaserScan, scan_topic, lambda m: self.receive('scan', m), qos_profile_sensor_data))

    def request(self, kind, name, service_type, request):
        key = (kind, name)
        if key in self.pending: return
        if key not in self.clients:
            suffix = 'get_state' if kind == 'state' else 'get_parameters'
            self.clients[key] = self.node.create_client(service_type, '/'+name+'/'+suffix)
        if self.clients[key].service_is_ready():
            self.pending[key] = (self.clients[key].call_async(request), time.monotonic())

    def fresh(self, key, max_sim_age=1.):
        if key not in self.messages: return False
        message, arrived = self.messages[key]
        stamp = message.header.stamp.sec*1_000_000_000+message.header.stamp.nanosec
        return stamp > 0 and time.monotonic()-arrived < 1.5 and -.15 <= (self.clock_ns-stamp)*1e-9 < max_sim_age

    def snapshot(self):
        self.poll()
        now = time.monotonic()
        map_msg = self.messages.get('map', (None, 0))[0]
        scan = self.messages.get('scan', (None, 0))[0]
        truth = self.messages.get('truth', (None, 0))[0]
        mode_matches = self.expected_mode == 'auto' or self.mode == self.expected_mode
        params_ok = self.mode is not None and mode_matches and all(
            name in self.parameters and getattr(self.parameters[name].get('use_sim_time'), 'bool_value', False)
            for name in self.param_requests)
        velocity = getattr(self.parameters.get('controller_server', {}).get('odom_topic'), 'string_value', '')
        plugin = getattr(self.parameters.get('controller_server', {}).get('FollowPath.plugin'), 'string_value', '')
        params_ok = params_ok and velocity == {'amcl': '/sim/odom', 'ground_truth': '/sim/ground_truth'}.get(self.mode) and bool(plugin)
        tf_current = False
        if self.clock_ns > 100_000_000:
            tf_current = self.buffer.can_transform('map', 'base_link', Time(nanoseconds=self.clock_ns-100_000_000))
        parents = {}
        for parent, child in self.edges: parents.setdefault(child, set()).add(parent)
        unique = ('map','odom') in self.edges and not any(len(sources) > 1 for sources in self.edges.values()) and not any(len(p) > 1 for p in parents.values())
        scan_tf = scan is not None and bool(scan.header.frame_id) and self.buffer.can_transform(
            'base_link', scan.header.frame_id, Time.from_msg(scan.header.stamp))
        truth_valid = False
        if truth is not None:
            p,q = truth.pose.pose.position,truth.pose.pose.orientation
            truth_valid = all(math.isfinite(v) for v in (p.x,p.y,p.z,q.x,q.y,q.z,q.w)) and abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1)<.001
        facts = dict(mode=self.mode, requested_mode=self.expected_mode,
                     clock_advancing=self.clock_ns > 0 and now-self.clock_changed < 1.,
                     map_valid=map_msg is not None and map_msg.header.frame_id == 'map' and
                     math.isfinite(map_msg.info.resolution) and map_msg.info.resolution > 0 and len(map_msg.data) == map_msg.info.width*map_msg.info.height > 0,
                     scan_fresh=self.fresh('scan') and bool(scan.ranges) and bool(scan.header.frame_id) and
                     math.isfinite(scan.angle_increment) and scan.angle_increment > 0,
                     scan_tf=bool(scan_tf),
                     truth_fresh=self.fresh('truth') and truth_valid and truth.header.frame_id == 'world' and truth.child_frame_id == 'base_link',
                     tf_current=bool(tf_current), tf_unique=unique, parameters_valid=bool(params_ok),
                     amcl_initialized='amcl' in self.messages and self.messages['amcl'][0].header.frame_id == 'map',
                     lifecycle={name: self.states.get(name, (None, 0))[0] if now-self.states.get(name, (None, 0))[1] < 3 else None
                                for name in self.services}, scan_topic=self.scan_topic, controller_plugin=plugin,
                     observed_tf_sources={parent+'->'+child:len(sources) for (parent,child),sources in self.edges.items()},
                     observed_multiple_parents={child:sorted(p) for child,p in parents.items() if len(p)>1},
                     simulation_seconds=self.clock_ns*1e-9)
        errors = blockers(facts)
        return dict(ready=not errors, blockers=errors, facts=facts,
                    warning='Readiness is not a localization-accuracy or collision-free guarantee')

    def wait(self, timeout=30., interrupted=lambda: False):
        deadline = time.monotonic()+timeout; next_print = 0.
        while time.monotonic() < deadline and not interrupted():
            rclpy.spin_once(self.node, timeout_sec=.05)
            report = self.snapshot()
            if report['ready']: return report
            if time.monotonic() >= next_print:
                print('Not ready: '+'; '.join(report['blockers']), flush=True)
                next_print = time.monotonic()+5
        return self.snapshot()
