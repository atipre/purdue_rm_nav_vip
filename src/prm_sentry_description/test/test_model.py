from copy import deepcopy
from pathlib import Path
import xml.etree.ElementTree as ET

import pytest
from prm_sentry_description.model import load_profile, render_model

ROOT = Path(__file__).resolve().parents[1]


def test_geometry_and_sensor_consistency():
    p = load_profile(ROOT / 'config/provisional_diff_drive.yaml')
    sdf, urdf = render_model(p, ROOT / 'models/provisional.sdf.in')
    model = ET.fromstring(sdf).find('model')
    for name, radius in [('left_wheel', p['wheel_radius']), ('front_caster', p['caster_radius'])]:
        z = float(model.find(f"link[@name='{name}']/pose").text.split()[2])
        assert z-radius == pytest.approx(-p['base_height'])
    robot = ET.fromstring(urdf)
    for name in ('lidar', 'imu'):
        pose = model.find(f"link/sensor[@name='{'laser' if name == 'lidar' else name}']/pose").text
        origin = robot.find(f"joint[@name='{name}_mount']/origin")
        assert list(map(float, pose.split())) == list(map(float, (origin.attrib['xyz']+' '+origin.attrib['rpy']).split()))
    for inertia in model.findall('.//inertia'):
        values = [float(inertia.find(k).text) for k in ('ixx', 'iyy', 'izz')]
        assert all(0 < x <= sum(values)-x+1e-9 for x in values)


@pytest.mark.parametrize('key,value', [('mass', -1), ('wheel_radius', float('nan')),
                                    ('wheel_separation', 0.1), ('lidar_pose', [0, 0])])
def test_reject_bad_profiles(tmp_path, key, value):
    import yaml
    p = deepcopy(load_profile(ROOT / 'config/provisional_diff_drive.yaml'))
    p[key] = value
    f = tmp_path / 'bad.yaml'
    f.write_text(yaml.safe_dump(p))
    with pytest.raises(ValueError):
        load_profile(f)


def test_omni_rigid_geometry_and_frames():
    p = load_profile(ROOT / 'config/provisional_omni.yaml')
    sdf, urdf = render_model(p)
    model, robot = ET.fromstring(sdf).find('model'), ET.fromstring(urdf)
    for joint in robot.findall('joint'):
        name = joint.find('child').attrib['link']
        link = model.find(f"link[@name='{name}']")
        assert link.find('pose').attrib['relative_to'] == joint.find('parent').attrib['link']
        origin = joint.find('origin')
        assert list(map(float, link.findtext('pose').split())) == list(map(float, (origin.attrib['xyz']+' '+origin.attrib['rpy']).split()))
    for sensor in model.findall('.//sensor'):
        assert sensor.findtext('ignition_frame_id') in ('debug_scan_link', 'imu_link')
    for index in range(4):
        link = model.find(f"link[@name='proxy_support_{index}']")
        z = float(link.findtext('pose').split()[2])
        assert z-p['support_radius'] == pytest.approx(-p['base_height'])
    for inertial in model.findall('.//inertial'):
        values = [float(inertial.findtext('inertia/'+key)) for key in ('ixx', 'iyy', 'izz')]
        assert all(0 < x <= sum(values)-x+1e-10 for x in values)
    total = sum(float(x.text) for x in model.findall('.//inertial/mass'))
    drive = model.find("plugin[@name='prm_sentry_sim::GuardedOmniDrive']")
    assert float(drive.findtext('total_mass')) == pytest.approx(total)
    assert model.find("link[@name='lidar_mount_link']/sensor") is None
    assert all(j.attrib['type'] == 'fixed' for j in model.findall('joint'))


@pytest.mark.parametrize('change', ['cycle', 'unknown_parent', 'bad_size', 'missing_mount', 'nan_limit', 'timeout_order'])
def test_omni_invalid_configuration(tmp_path, change):
    import yaml
    p = load_profile(ROOT / 'config/provisional_omni.yaml')
    if change == 'cycle':
        p['parts']['tower_link']['parent'] = 'lidar_mount_link'
    elif change == 'unknown_parent':
        p['mounts']['imu_link']['parent'] = 'not_a_link'
    elif change == 'bad_size':
        p['parts']['tower_link']['size'][0] = -1
    elif change == 'missing_mount':
        del p['mounts']['debug_scan_link']
    elif change == 'nan_limit':
        p['max_linear_speed'] = float('nan')
    else:
        p['backend_timeout'] = p['command_timeout']
    path = tmp_path / 'bad_omni.yaml'
    path.write_text(yaml.safe_dump(p))
    with pytest.raises(ValueError):
        load_profile(path)


@pytest.mark.parametrize('name,planar', [('provisional_diff_drive', False), ('provisional_omni', False), ('provisional_omni', True)])
def test_fortress_sdf_schema(tmp_path, name, planar):
    import shutil
    import subprocess
    if not shutil.which('ign'):
        pytest.skip('Ignition CLI unavailable; schema check requires Fortress')
    p = load_profile(ROOT / f'config/{name}.yaml')
    sdf, _ = render_model(p, ROOT / 'models/provisional.sdf.in', planar_odometry=planar)
    path = tmp_path / 'robot.sdf'
    path.write_text(sdf)
    result = subprocess.run(['ign', 'sdf', '-k', str(path)], text=True, capture_output=True, timeout=20)
    assert result.returncode == 0, result.stdout+result.stderr


def test_planar_navigation_frame_has_one_parent_and_no_physical_mass_change():
    p = load_profile(ROOT/'config/provisional_omni.yaml')
    default_sdf, default_urdf = render_model(p)
    planar_sdf, planar_urdf = render_model(p, planar_odometry=True)
    default = ET.fromstring(default_sdf).find('model')
    planar = ET.fromstring(planar_sdf).find('model')
    assert [ET.tostring(link) for link in default.findall('link')] == [ET.tostring(link) for link in planar.findall('link')]
    drive = planar.find("plugin[@name='prm_sentry_sim::GuardedOmniDrive']")
    assert drive.findtext('odom_child_frame') == 'base_footprint'
    assert ET.fromstring(default_urdf).find("link[@name='base_footprint']") is None
    robot = ET.fromstring(planar_urdf)
    parents = {joint.find('child').get('link'): joint.find('parent').get('link') for joint in robot.findall('joint')}
    assert parents['base_link'] == 'base_footprint'
    assert 'base_footprint' not in parents
    assert len(parents) == len(robot.findall('joint')) == len(robot.findall('link'))-1
    z = float(robot.find("joint[@name='planar_base_joint']/origin").get('xyz').split()[2])
    assert z == p['base_height']
    assert float(planar.find("frame[@name='base_footprint']/pose").text.split()[2]) == -z
    with pytest.raises(ValueError):
        render_model(load_profile(ROOT/'config/provisional_diff_drive.yaml'), planar_odometry=True)
    duplicate = deepcopy(p)
    duplicate['mounts']['base_footprint'] = {'parent': 'base_link', 'pose': [0]*6}
    with pytest.raises(ValueError):
        render_model(duplicate, planar_odometry=True)
