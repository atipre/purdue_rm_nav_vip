import json
import math
import os
from pathlib import Path
import subprocess
import sys

import pytest
from prm_sentry_evaluation.scenarios import load_scenarios, geometry_check
from prm_sentry_evaluation.reporting import expectation, summarize, trajectory_window, localization_window, crossed_passage
from prm_sentry_evaluation.processes import OwnedProcess

ROOT = Path(__file__).resolve().parents[1]


def test_reviewed_cases_and_changed_footprint_rejected():
    from prm_sentry_bringup.maze_map import collision_boxes
    from prm_sentry_bringup.footprint import collision_footprint
    from prm_sentry_description.model import load_profile, render_model
    repo = ROOT.parents[1]
    scenarios = load_scenarios(ROOT/'config/scenarios.yaml')
    desc = repo/'src/prm_sentry_description'
    sdf,_ = render_model(load_profile(desc/'config/provisional_omni.yaml'))
    boxes = collision_boxes(repo/'src/prm_sentry_sim/worlds/turtlebot4_maze.sdf')
    for case in scenarios: geometry_check(case, boxes, collision_footprint(sdf))
    passage = next(s for s in scenarios if s['id']=='passage')
    with pytest.raises(ValueError): geometry_check(passage, boxes, [[-1,-2],[1,-2],[1,2],[-1,2]])


def test_expected_failure_is_not_timeout_or_success_rate():
    assert expectation('occupied', dict(attempted=1,status=6,success=False))=='observed'
    assert expectation('outside_map',dict(attempted=1,status=5,cancellation='timeout'))=='not_observed'
    assert expectation('cancel',dict(attempted=1,status=5,cancellation='requested'))=='observed'
    assert expectation('navigate',dict(attempted=0))=='setup_failure'
    result = summarize([dict(scenario='open',controller='dwb',stress='nominal',localization='amcl',goal=dict(attempted=0)),
                        dict(scenario='open',controller='dwb',stress='nominal',localization='amcl',goal=dict(attempted=1,success=True,collisions=None))])
    group = next(iter(result['groups'].values()))
    assert group['trials']==2 and group['setup_failures']==1 and group['action_success_rate']==1
    assert group['collision_measured_trials']==0 and group['collision_free_trials']==0


def test_window_metrics_exclude_idle_and_no_data_is_null(tmp_path):
    trace = tmp_path/'trace.csv'
    trace.write_text('epoch,simulation_seconds,x,y,yaw,speed_mps,path_stamp_seconds,path_distance_m\n'
                     '0,0,0,0,0,0,,\n0,1,1,0,0,1,0.9,0.3\n0,2,2,0,0,1,1.9,0.4\n0,3,2,0,0,0,1.9,0.1\n')
    result = trajectory_window(trace,dict(action_start_simulation_seconds=1,action_end_simulation_seconds=3))
    assert result['path_samples']==2 and result['moving_samples']==2
    assert result['rms_path_m']==pytest.approx(math.sqrt(.125))
    assert result['physical_xy_path_length_m']==1
    assert trajectory_window(trace,{})['rms_path_m'] is None
    loc = tmp_path/'loc.csv';loc.write_text('epoch,simulation_seconds,xy_error_m,yaw_error_rad\n0,1,0.03,0.1\n0,2,0.04,0.2\n')
    metrics = localization_window(loc,dict(action_start_simulation_seconds=1,action_end_simulation_seconds=2))
    assert metrics['rms_xy_m']==pytest.approx(math.sqrt(.00125))
    assert localization_window(loc,{})['rms_xy_m'] is None
    passage=dict(cross_section_x=1.5,lower_y=-1,upper_y=1)
    assert crossed_passage(trace,dict(action_start_simulation_seconds=1,action_end_simulation_seconds=3),passage)['crossed']
    passage.update(lower_y=2,upper_y=3)
    assert not crossed_passage(trace,dict(action_start_simulation_seconds=1,action_end_simulation_seconds=3),passage)['crossed']


def test_owned_process_cleanup_does_not_signal_unrelated_process(tmp_path):
    unrelated = subprocess.Popen([sys.executable,'-c','import time;time.sleep(20)'],start_new_session=True)
    owned = None
    try:
        owned = OwnedProcess([sys.executable,'-c','import time;time.sleep(20)'],tmp_path/'owned.log',os.environ.copy(),tmp_path)
        result = owned.close();owned=None
        assert not result['group_remaining'] and not result['forced']
        assert unrelated.poll() is None
    finally:
        if owned is not None: owned.close()
        unrelated.terminate();unrelated.wait(timeout=3)
