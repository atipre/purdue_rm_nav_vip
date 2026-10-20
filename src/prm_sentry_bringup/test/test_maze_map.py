from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest
import yaml
from prm_sentry_bringup.maze_map import collision_boxes, rasterize
from prm_sentry_bringup.footprint import collision_footprint
from prm_sentry_description.model import load_profile, render_model

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT.parent
WORLD = SRC/'prm_sentry_sim/worlds/turtlebot4_maze.sdf'


def value(pixels, x, y):
    col = int((x+10.5)/.05); row = 419-int((y+10.5)/.05)
    return pixels[row*420+col]


def test_actual_maze_alignment_and_thin_boundary():
    boxes = collision_boxes(WORLD)
    pixels = rasterize(boxes)
    assert len(boxes) > 30
    assert value(pixels, 0, 0) == 254
    assert value(pixels, -6.5, -9) == 0
    assert value(pixels, -10, 0) == 0
    assert value(pixels, 10, 0) == 0
    assert value(pixels, 10.3, 0) == 205
    assert value(pixels, 2, 0) == 254


def test_pgm_north_is_not_south_and_thin_obstacles_survive():
    pixels = rasterize([(1, 2, 2, 3), (-.005, -4, .005, -3)])
    assert value(pixels, 1.5, 2.5) == 0
    assert value(pixels, 1.5, -2.5) == 254
    assert value(pixels, 0, -3.5) == 0
    assert len(pixels) == 420*420


@pytest.mark.parametrize('change', ['tilt', 'moving', 'mesh'])
def test_reject_unsupported_world(tmp_path, change):
    root = ET.parse(WORLD)
    model = root.find('world/model')
    if change == 'tilt':
        model.find('pose').text = '0 0 0 0.2 0 0'
    elif change == 'moving':
        model.find('static').text = 'false'
    else:
        geometry = model.find('link/collision/geometry'); geometry.clear()
        ET.SubElement(geometry, 'mesh')
    path = tmp_path/'invalid.sdf'; root.write(path)
    with pytest.raises(ValueError):
        collision_boxes(path)


def test_footprint_covers_high_overhang_and_supports():
    p = load_profile(SRC/'prm_sentry_description/config/provisional_omni.yaml')
    sdf, _ = render_model(p)
    footprint = collision_footprint(sdf)
    assert footprint[0] == pytest.approx([-.42, -.32])
    assert footprint[2] == pytest.approx([.58, .32])
    # Changing a mounting rotation must change projection rather than ignore it.
    p['parts']['tower_link']['pose'][5] = 1.5707963267948966
    rotated = collision_footprint(render_model(p)[0])
    assert rotated[2][1] > footprint[2][1]


def test_world_schema_and_omni_configuration():
    checked = subprocess.run(['ign', 'sdf', '-k', str(WORLD)], capture_output=True, text=True, timeout=20)
    assert checked.returncode == 0, checked.stdout+checked.stderr
    params = yaml.safe_load((ROOT/'config/nav2.yaml').read_text())
    controller = params['controller_server']['ros__parameters']['FollowPath']
    assert controller['min_vel_y'] < 0 < controller['max_vel_y']
    assert controller['vy_samples'] > 1
    assert 'ObstacleFootprint' in controller['critics']
    for bt in (ROOT/'behavior_trees').glob('*.xml'):
        tree = ET.parse(bt)
        assert tree.find('.//FollowPath') is not None
        assert tree.find('.//BackUp') is None


def test_dwb_rotation_window_matches_goal_checker():
    params = yaml.safe_load((ROOT/'config/nav2.yaml').read_text())['controller_server']['ros__parameters']
    # Humble's RotateToGoal reads FollowPath.xy_goal_tolerance separately from
    # SimpleGoalChecker. Its default 0.25 m can forbid translation while the
    # checker still requires 0.15 m, causing a stall outside goal acceptance.
    rotation_window = params['FollowPath']['xy_goal_tolerance']
    acceptance = params['goal_checker']['xy_goal_tolerance']
    assert 0 < rotation_window == acceptance
