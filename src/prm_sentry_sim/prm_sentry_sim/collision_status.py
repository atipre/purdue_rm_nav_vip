"""Strict parser and cumulative-window bookkeeping for read-only contact metrics.

No ROS objects are created here. Missing/invalid telemetry never means zero hits.
"""
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CollisionStatus:
    stamp_ns: int
    values: dict

    def __getitem__(self, name):
        return self.values[name]


def parse_status(message):
    stamp = message.header.stamp
    if stamp.sec < 0 or not 0 <= stamp.nanosec < 1_000_000_000:
        raise ValueError('Invalid collision timestamp')
    stamp_ns = stamp.sec*1_000_000_000+stamp.nanosec
    if stamp_ns <= 0:
        raise ValueError('Collision timestamp must be positive')
    values = {}
    for parameter in message.params:
        if parameter.name in values:
            raise ValueError('Duplicate collision parameter')
        fields = {1: 'bool_value', 2: 'integer_value', 3: 'double_value', 4: 'string_value'}
        if parameter.value.type not in fields:
            raise ValueError('Unsupported collision parameter type')
        values[parameter.name] = getattr(parameter.value, fields[parameter.value.type])
    integers = ('schema_version', 'epoch', 'episodes', 'observed_steps', 'normal_ground_steps',
                'self_contact_steps', 'invalid_contacts', 'expected_collisions', 'monitored_collisions')
    booleans = ('ready', 'active', 'ground_contact_seen')
    strings = ('run_id', 'world', 'profile', 'last_robot_collision', 'last_other_collision')
    reals = ('contact_seconds', 'episode_separation_seconds')
    for field in integers:
        if type(values.get(field)) is not int or values[field] < 0:
            raise ValueError(f'Invalid collision integer: {field}')
    for field in booleans:
        if type(values.get(field)) is not bool:
            raise ValueError(f'Invalid collision boolean: {field}')
    for field in strings:
        if not isinstance(values.get(field), str):
            raise ValueError(f'Invalid collision string: {field}')
    for field in reals:
        if type(values.get(field)) is not float or not math.isfinite(values[field]) or values[field] < 0:
            raise ValueError(f'Invalid collision real: {field}')
    if values['schema_version'] != 1 or not values['run_id'] or values['episode_separation_seconds'] <= 0:
        raise ValueError('Unsupported collision schema/run/debounce')
    if values['ready'] and (not values['ground_contact_seen'] or values['invalid_contacts'] or
                            not values['observed_steps'] or not values['expected_collisions'] or
                            values['monitored_collisions'] != values['expected_collisions']):
        raise ValueError('Collision readiness contradicts coverage/backend evidence')
    return CollisionStatus(stamp_ns, values)


def require_fresh(status, received_wall, now_wall, now_sim_ns):
    if now_wall-received_wall > 1.0 or now_sim_ns-status.stamp_ns > 250_000_000 or status.stamp_ns-now_sim_ns > 100_000_000:
        raise ValueError('Collision status missing/stale or clock-mismatched')
    if not status['ready']:
        raise ValueError('Collision measurement is not ready: check floor evidence, identities and coverage')


class CollisionWindow:
    def __init__(self, start):
        if not start['ready']:
            raise ValueError('Cannot start a measured interval without a ready collision monitor')
        self.start = self.latest = start
        self.saw_active = start['active']
        self.error = None

    def update(self, status):
        if status['run_id'] != self.start['run_id'] or status['epoch'] != self.start['epoch']:
            self.error = 'Collision monitor restarted or simulation clock reset'
        elif status.stamp_ns < self.latest.stamp_ns or any(status[key] < self.latest[key] for key in
                                                         ('episodes', 'observed_steps', 'contact_seconds')):
            self.error = 'Collision timestamps/counters decreased'
        elif not status['ready']:
            self.error = 'Collision monitor reported incomplete measurement'
        self.saw_active = self.saw_active or status['active']
        self.latest = status

    def result(self):
        measured = self.error is None
        count = self.latest['episodes']-self.start['episodes'] if measured else None
        return {
            'collisions': count,
            'collision_free': not self.saw_active and count == 0 if measured else None,
            'collision_method': 'Fortress physics episode counter delta; >=0.1 sim s separation; monitor window around goal',
            'collision_measurement_ready': measured,
            'collision_measurement_error': self.error,
            'collision_run_id': self.start['run_id'], 'collision_epoch': self.start['epoch'],
            'collision_active_at_start': self.start['active'],
            'collision_active_at_end': self.latest['active'],
            'collision_window_start_simulation_seconds': self.start.stamp_ns*1e-9,
            'collision_window_end_simulation_seconds': self.latest.stamp_ns*1e-9,
        }
