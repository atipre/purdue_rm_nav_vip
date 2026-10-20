"""Evaluate launch assembly without starting physics or claiming live behavior."""
import importlib.util
from pathlib import Path
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest
import yaml


def load_launch():
    path = Path(__file__).resolve().parents[1]/'launch/navigation.launch.py'
    spec = importlib.util.spec_from_file_location('prm_navigation_launch_test', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def context(profile, mode='ground_truth'):
    ctx = LaunchContext()
    ctx.launch_configurations.update(profile=str(profile), localization=mode, rviz='false', headless='true')
    return ctx


def test_launch_derives_limits_footprint_and_installed_assets(tmp_path, monkeypatch):
    module = load_launch()
    desc = Path(get_package_share_directory('prm_sentry_description'))
    profile = yaml.safe_load((desc/'config/provisional_omni.yaml').read_text())
    profile.update(max_linear_speed=.1, max_angular_speed=.2, max_acceleration=.2)
    profile['parts']['tower_link']['size'][0] = 1.4
    path = tmp_path/'limited.yaml'; path.write_text(yaml.safe_dump(profile))
    real_temporary_directory = tempfile.TemporaryDirectory
    owned = []

    def capture(**kwargs):
        folder = real_temporary_directory(dir=tmp_path, **kwargs)
        owned.append(folder)
        return folder

    monkeypatch.setattr(module.tempfile, 'TemporaryDirectory', capture)
    try:
        actions = module.setup(context(path))
        assert actions
        parameters = yaml.safe_load((Path(owned[0].name)/'nav2.yaml').read_text())
        controller = parameters['controller_server']['ros__parameters']['FollowPath']
        goal_checker = parameters['controller_server']['ros__parameters']['goal_checker']
        assert controller['xy_goal_tolerance'] == goal_checker['xy_goal_tolerance']
        assert controller['max_speed_xy'] <= profile['max_linear_speed']
        assert controller['max_vel_theta'] <= profile['max_angular_speed']
        assert (controller['acc_lim_x']**2+controller['acc_lim_y']**2)**.5 <= profile['max_acceleration']+1e-12
        for costmap in ('local_costmap', 'global_costmap'):
            footprint = yaml.safe_load(parameters[costmap][costmap]['ros__parameters']['footprint'])
            assert footprint[2][0] > .7  # Expanded overhang affects BOTH costmaps.
        map_yaml = Path(parameters['map_server']['ros__parameters']['yaml_filename'])
        assert map_yaml.is_file()
        metadata = yaml.safe_load(map_yaml.read_text())
        assert (map_yaml.parent/metadata['image']).is_file()
        # map_server trinary conversion must preserve free/unknown/occupied.
        assert 1-254/255 < metadata['free_thresh']
        assert metadata['free_thresh'] < 1-205/255 < metadata['occupied_thresh']
        assert 1 > metadata['occupied_thresh']
        navigator = parameters['bt_navigator']['ros__parameters']
        for key in ('default_nav_to_pose_bt_xml', 'default_nav_through_poses_bt_xml'):
            assert Path(navigator[key]).is_file()
    finally:
        for folder in owned:
            folder.cleanup()


@pytest.mark.parametrize('invalid', ['estimated_mode', 'diff_profile'])
def test_reject_incompatible_navigation_mode(invalid):
    module = load_launch()
    desc = Path(get_package_share_directory('prm_sentry_description'))
    profile = desc/'config'/('provisional_diff_drive.yaml' if invalid == 'diff_profile' else 'provisional_omni.yaml')
    with pytest.raises(ValueError):
        module.setup(context(profile, 'amcl' if invalid == 'estimated_mode' else 'ground_truth'))
