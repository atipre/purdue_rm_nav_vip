from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

import pytest
from ament_index_python.packages import get_package_share_directory
from prm_sentry_description.model import load_profile, render_model
from prm_sentry_sim.contact_configuration import instrument_contacts

ROOT = Path(__file__).resolve().parents[1]


@pytest.mark.parametrize('profile', ['provisional_omni', 'provisional_diff_drive'])
@pytest.mark.parametrize('filename', ['training.sdf', 'turtlebot4_maze.sdf'])
def test_complete_coverage_without_geometry_changes(tmp_path, profile, filename):
    desc = Path(get_package_share_directory('prm_sentry_description'))
    sdf, _ = render_model(load_profile(desc/'config'/f'{profile}.yaml'), desc/'models/provisional.sdf.in')
    original = ET.fromstring(sdf).find('model')
    instrumented = instrument_contacts(sdf, ROOT/'worlds'/filename, profile, tmp_path)
    model = ET.fromstring(instrumented).find('model')
    assert [ET.tostring(link) for link in original.findall('link')] == [ET.tostring(link) for link in model.findall('link')]
    monitor = model.find("plugin[@name='prm_sentry_sim::CollisionMonitor']")
    physical = {link.get('name')+'::'+shape.get('name') for link in model.findall('link') for shape in link.findall('collision')}
    assert {x.text for x in monitor.findall('robot_collision')} == physical
    assert len(monitor.findall('support_collision')) == 4
    assert monitor.findtext('output_directory') == str(tmp_path.resolve())
    file = tmp_path/'instrumented.sdf'; file.write_text(instrumented)
    result = subprocess.run(['ign', 'sdf', '-k', str(file)], capture_output=True, text=True, timeout=20)
    assert result.returncode == 0, result.stdout+result.stderr
    with pytest.raises(ValueError, match='Duplicate'):
        instrument_contacts(instrumented, ROOT/'worlds'/filename, profile)


def test_reject_unreviewed_floor_and_missing_supports(tmp_path):
    desc = Path(get_package_share_directory('prm_sentry_description'))
    sdf, _ = render_model(load_profile(desc/'config/provisional_omni.yaml'))
    unknown = tmp_path/'unknown.sdf'; unknown.write_text('<sdf><world name="other"/></sdf>')
    with pytest.raises(ValueError, match='Unreviewed world'):
        instrument_contacts(sdf, unknown, 'provisional_omni')
    missing = tmp_path/'missing.sdf'; missing.write_text('<sdf><world name="training"/></sdf>')
    with pytest.raises(ValueError, match='ground collision'):
        instrument_contacts(sdf, missing, 'provisional_omni')
    model = ET.fromstring(sdf)
    model.find('model').remove(model.find("model/link[@name='proxy_support_0']"))
    with pytest.raises(ValueError, match='support collisions'):
        instrument_contacts(ET.tostring(model, encoding='unicode'), ROOT/'worlds/training.sdf', 'provisional_omni')
    with pytest.raises(ValueError, match='empty'):
        instrument_contacts(sdf, ROOT/'worlds/training.sdf', 'provisional_omni', '')
