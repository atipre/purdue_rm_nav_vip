import importlib.util
import math
from pathlib import Path

import pytest
from prm_sentry_bringup.initial_pose import initial_pose


def test_seed_has_explicit_uncertainty_and_correct_yaw():
    msg = initial_pose(1., -2., math.pi, .3, .2)
    assert msg.header.frame_id == 'map'
    assert msg.pose.pose.position.x == 1
    assert msg.pose.pose.position.y == -2
    assert msg.pose.pose.orientation.z == pytest.approx(1)
    assert msg.pose.covariance[0] == pytest.approx(.09)
    assert msg.pose.covariance[7] == pytest.approx(.09)
    assert msg.pose.covariance[35] == pytest.approx(.04)


@pytest.mark.parametrize('args', [(float('nan'), 0, 0, .1, .1), (0, 0, 0, 0, .1), (0, 0, 0, .1, -1),
                                 (0, 0, 0, 1e308, .1), (0, 0, 0, 1e-308, .1)])
def test_invalid_seed_rejected(args):
    with pytest.raises(ValueError):
        initial_pose(*args)


def test_goal_mode_is_inferred_from_actual_navigation_velocity_input():
    path = Path(__file__).resolve().parents[3]/'tools/nav_goal.py'
    spec = importlib.util.spec_from_file_location('prm_nav_goal_test', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    assert module.localization_from_velocity_topic('/sim/odom') == 'amcl'
    assert module.localization_from_velocity_topic('/sim/ground_truth') == 'ground_truth'
    with pytest.raises(ValueError):
        module.localization_from_velocity_topic('/unknown_feedback')
