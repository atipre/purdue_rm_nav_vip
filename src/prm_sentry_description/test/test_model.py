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
