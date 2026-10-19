#!/usr/bin/env python3
"""Check source assets without Gazebo; this does not validate simulation physics."""
import ast
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src/prm_sentry_description'))
from prm_sentry_description.model import load_profile, render_model  # noqa: E402


def main():
    desc = ROOT / 'src/prm_sentry_description'
    profile = load_profile(desc / 'config/provisional_diff_drive.yaml')
    sdf, urdf = render_model(profile, desc / 'models/provisional.sdf.in')
    model = ET.fromstring(sdf).find('model')
    ET.fromstring(urdf)
    world = ET.parse(ROOT / 'src/prm_sentry_sim/worlds/training.sdf')
    assert world.getroot().find('world').attrib['name'] == 'training'
    assert not world.findall('.//uri'), 'Baseline must not download assets'
    assert not model.findall('.//uri')
    bridge = yaml.safe_load((ROOT / 'src/prm_sentry_sim/config/bridge.yaml').read_text())
    assert len({x['ros_topic_name'] for x in bridge}) == len(bridge), 'Duplicate ROS bridge endpoints'
    by_gz = {x['gz_topic_name']: x for x in bridge}
    for sensor in model.findall('.//sensor'):
        entry = by_gz[sensor.findtext('topic')]
        assert entry['direction'] == 'GZ_TO_ROS'
        frame = sensor.findtext('ignition_frame_id')
        assert ET.fromstring(urdf).find(f"link[@name='{frame}']") is not None
    drive = model.find("plugin[@name='ignition::gazebo::systems::DiffDrive']")
    assert by_gz[drive.findtext('topic')]['direction'] == 'ROS_TO_GZ'
    for field in ('odom_topic', 'tf_topic'):
        assert by_gz[drive.findtext(field)]['direction'] == 'GZ_TO_ROS'
    names = []
    for manifest in (ROOT / 'src').glob('*/package.xml'):
        names.append(ET.parse(manifest).findtext('name'))
    assert len(names) == len(set(names)), 'Duplicate colcon packages'
    for path in (ROOT / 'src').rglob('*.py'):
        ast.parse(path.read_text(), filename=str(path))
    print('PASS: model expansion, local resources, sensor frames, bridge directions, unique packages, Python syntax')
    print('NOT CHECKED: SDF schema/plugin loading, physics, rendering, ROS messages, TF or navigation')


if __name__ == '__main__':
    main()
