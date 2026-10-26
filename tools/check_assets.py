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
sys.path.insert(0, str(ROOT / 'src/prm_sentry_sim'))
from prm_sentry_sim.contact_configuration import instrument_contacts  # noqa: E402


def main():
    desc = ROOT / 'src/prm_sentry_description'
    for filename, name in [('training.sdf', 'training'), ('turtlebot4_maze.sdf', 'maze')]:
        world = ET.parse(ROOT / 'src/prm_sentry_sim/worlds' / filename)
        assert world.getroot().find('world').attrib['name'] == name
        assert not world.findall('.//uri'), 'Baseline must not download assets'
    bridge = yaml.safe_load((ROOT / 'src/prm_sentry_sim/config/bridge.yaml').read_text())
    assert len({x['ros_topic_name'] for x in bridge}) == len(bridge), 'Duplicate ROS bridge endpoints'
    by_gz = {x['gz_topic_name']: x for x in bridge}
    contacts = by_gz['/sim/collision/status']
    assert contacts['direction'] == 'GZ_TO_ROS'
    assert contacts['ros_type_name'] == 'ros_gz_interfaces/msg/ParamVec'
    assert contacts['gz_type_name'] == 'ignition.msgs.Param'
    for profile_path in sorted((desc / 'config').glob('*.yaml')):
        profile = load_profile(profile_path)
        sdf, urdf = render_model(profile, desc / 'models/provisional.sdf.in')
        model = ET.fromstring(sdf).find('model')
        assert not model.findall('.//uri')
        for sensor in model.findall('.//sensor'):
            entry = by_gz[sensor.findtext('topic')]
            assert entry['direction'] == 'GZ_TO_ROS'
            frame = sensor.findtext('ignition_frame_id')
            assert ET.fromstring(urdf).find(f"link[@name='{frame}']") is not None
        drives = [x for x in model.findall('plugin') if x.findtext('topic') == '/sim/chassis/cmd_vel']
        assert len(drives) == 1
        assert by_gz[drives[0].findtext('topic')]['direction'] == 'ROS_TO_GZ'
        for world_file in ('training.sdf', 'turtlebot4_maze.sdf'):
            monitored = ET.fromstring(instrument_contacts(sdf, ROOT/'src/prm_sentry_sim/worlds'/world_file, profile['profile']))
            monitor = monitored.find("model/plugin[@name='prm_sentry_sim::CollisionMonitor']")
            expected = {link.get('name')+'::'+collision.get('name')
                        for link in model.findall('link') for collision in link.findall('collision')}
            assert {entry.text for entry in monitor.findall('robot_collision')} == expected
    names = []
    for manifest in (ROOT / 'src').glob('*/package.xml'):
        names.append(ET.parse(manifest).findtext('name'))
    assert len(names) == len(set(names)), 'Duplicate colcon packages'
    for path in list((ROOT / 'src').rglob('*.py'))+list((ROOT/'tools').glob('*.py')):
        ast.parse(path.read_text(), filename=str(path))
    print('PASS: both profiles expand; local resources, sensor frames, bridge directions, contact coverage, unique packages, Python syntax')
    print('NOT CHECKED: SDF schema/plugin loading, physics, rendering, ROS messages, TF or navigation')


if __name__ == '__main__':
    main()
