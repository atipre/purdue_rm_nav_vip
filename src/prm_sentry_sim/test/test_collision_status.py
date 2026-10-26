from types import SimpleNamespace as Object

import pytest
from prm_sentry_sim.collision_status import parse_status, require_fresh, CollisionWindow


def message(**changes):
    fields = dict(schema_version=1, epoch=0, episodes=0, observed_steps=100, normal_ground_steps=99,
                  self_contact_steps=0, invalid_contacts=0, expected_collisions=10, monitored_collisions=10,
                  ready=True, active=False, ground_contact_seen=True, run_id='test', world='training',
                  profile='provisional_omni', last_robot_collision='', last_other_collision='',
                  contact_seconds=0.0, episode_separation_seconds=0.1)
    stamp = changes.pop('stamp', 1_000_000_000)
    fields.update(changes)
    params = []
    for key, value in fields.items():
        kind, field = {bool: (1, 'bool_value'), int: (2, 'integer_value'), float: (3, 'double_value'),
                       str: (4, 'string_value')}[type(value)]
        params.append(Object(name=key, value=Object(type=kind, **{field: value})))
    return Object(header=Object(stamp=Object(sec=stamp//1_000_000_000, nanosec=stamp%1_000_000_000)), params=params)


@pytest.mark.parametrize('changes', [dict(schema_version=2), dict(episodes=-1), dict(episodes=True),
                                   dict(contact_seconds=float('nan')), dict(ground_contact_seen=False),
                                   dict(monitored_collisions=9), dict(invalid_contacts=1), dict(stamp=0)])
def test_invalid_or_contradictory_telemetry_rejected(changes):
    with pytest.raises(ValueError):
        parse_status(message(**changes))


def test_duplicate_or_missing_fields_are_not_zero():
    msg = message(); msg.params.append(msg.params[0])
    with pytest.raises(ValueError): parse_status(msg)
    msg = message(); msg.params.pop()
    with pytest.raises(ValueError): parse_status(msg)
    with pytest.raises(ValueError): CollisionWindow(parse_status(message(ready=False)))


def test_cumulative_counts_survive_dropped_status_messages_and_initial_contact_is_not_free():
    window = CollisionWindow(parse_status(message(episodes=3, active=True)))
    window.update(parse_status(message(stamp=2_000_000_000, episodes=5, observed_steps=1100)))
    result = window.result()
    assert result['collisions'] == 2
    assert result['collision_free'] is False
    assert result['collision_active_at_start'] is True
    clear = CollisionWindow(parse_status(message()))
    clear.update(parse_status(message(stamp=2_000_000_000, observed_steps=1100)))
    assert clear.result()['collisions'] == 0 and clear.result()['collision_free'] is True


@pytest.mark.parametrize('changes', [dict(epoch=1), dict(run_id='restarted'), dict(ready=False),
                                   dict(observed_steps=1), dict(stamp=500_000_000)])
def test_invalid_interval_never_reports_zero(changes):
    window = CollisionWindow(parse_status(message()))
    window.update(parse_status(message(**changes)))
    assert window.result()['collisions'] is None
    assert window.result()['collision_free'] is None


def test_stale_or_missing_backend_proof_fails_closed():
    status = parse_status(message())
    require_fresh(status, 1., 1.5, 1_100_000_000)
    with pytest.raises(ValueError): require_fresh(status, 1., 2.1, 1_100_000_000)
    with pytest.raises(ValueError): require_fresh(status, 1., 1.5, 1_300_000_000)
    with pytest.raises(ValueError): require_fresh(status, 1., 1.5, 800_000_000)
