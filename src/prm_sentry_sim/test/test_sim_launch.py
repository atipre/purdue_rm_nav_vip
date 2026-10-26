"""Assembly only: does not launch processes or claim live contact detection."""
import importlib.util
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
import pytest


def load_launch():
    path = Path(__file__).resolve().parents[1]/'launch/sim.launch.py'
    spec = importlib.util.spec_from_file_location('sim_launch_contact_test', path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


@pytest.mark.parametrize('record', ['true', 'false'])
def test_contact_monitor_present_with_recording_optional(tmp_path, monkeypatch, record):
    module = load_launch()
    real_directory = tempfile.TemporaryDirectory
    folders = []

    def capture(**kwargs):
        directory = real_directory(dir=tmp_path, **kwargs)
        folders.append(directory)
        return directory

    monkeypatch.setattr(module.tempfile, 'TemporaryDirectory', capture)
    ctx = LaunchContext()
    desc = Path(get_package_share_directory('prm_sentry_description'))
    ctx.launch_configurations.update(world='training', profile=str(desc/'config/provisional_omni.yaml'),
        x='0', y='0', yaw='0', planar_odometry='false', headless='true', command_source='manual',
        start_gate='true', record_collisions=record, results_dir=str(tmp_path/'evidence'))
    try:
        assert module.setup(ctx)
        model = ET.parse(Path(folders[0].name)/'robot.sdf').find('model')
        monitor = model.find("plugin[@name='prm_sentry_sim::CollisionMonitor']")
        assert monitor is not None
        assert monitor.findtext('ground_collision') == 'training::floor::solid::solid'
        assert (monitor.find('output_directory') is not None) == (record == 'true')
        ctx.launch_configurations['record_collisions'] = 'maybe'
        with pytest.raises(ValueError, match='record_collisions'):
            module.setup(ctx)
    finally:
        for directory in folders:
            directory.cleanup()
