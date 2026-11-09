from pathlib import Path
import xml.etree.ElementTree as E
import pytest
from ament_index_python.packages import get_package_share_directory
from prm_sentry_description.model import load_profile,render_model
from prm_sentry_sim.stress import stress_configuration


def test_nominal_unchanged_and_bias_changes_no_physical_geometry():
    desc=Path(get_package_share_directory('prm_sentry_description'))
    sdf,_=render_model(load_profile(desc/'config/provisional_omni.yaml'))
    assert stress_configuration(sdf,'nominal',1)==(sdf,None)
    biased,params=stress_configuration(sdf,'odom_bias',1)
    old,new=E.fromstring(sdf).find('model'),E.fromstring(biased).find('model')
    assert [E.tostring(x) for x in old.findall('link')]==[E.tostring(x) for x in new.findall('link')]
    drive=new.find("plugin[@name='prm_sentry_sim::GuardedOmniDrive']")
    assert float(drive.findtext('odom_linear_scale'))==1.1 and float(drive.findtext('odom_yaw_scale'))==.9
    assert params is None
    _,scan=stress_configuration(sdf,'scan_noise',1)
    assert scan['range_stddev']==.03 and scan['scan_drop_probability']==0.
    with pytest.raises(ValueError):stress_configuration(sdf,'invalid',1)
    with pytest.raises(ValueError):stress_configuration(sdf,'nominal','1.5')
    with pytest.raises(ValueError):stress_configuration(sdf,'nominal',-1)
