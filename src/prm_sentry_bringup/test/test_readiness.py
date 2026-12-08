from pathlib import Path
import pytest
import yaml
import time
from types import SimpleNamespace as Object
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from tf2_msgs.msg import TFMessage
from prm_sentry_bringup.readiness import blockers
from prm_sentry_bringup.controller_config import configure_controller
from prm_sentry_bringup.observations import StopObservation
from prm_sentry_bringup.readiness import NavigationProbe
import importlib.util
import tempfile
from launch import LaunchContext
from ament_index_python.packages import get_package_share_directory


def test_action_endpoint_without_lifecycle_tf_and_seed_is_not_ready():
    facts=dict(clock_advancing=True,map_valid=True,scan_fresh=True,scan_tf=True,truth_fresh=True,tf_current=True,
               tf_unique=True,parameters_valid=True,mode='amcl',amcl_initialized=True,lifecycle={'bt_navigator':3})
    assert blockers(facts)==[]
    facts['lifecycle']['bt_navigator']=2;facts['tf_current']=False;facts['amcl_initialized']=False
    reason=';'.join(blockers(facts))
    assert 'not active' in reason and 'TF' in reason and 'initial guess' in reason
    assert blockers({})


def test_matching_controller_envelopes_and_preserving_default():
    root=Path(__file__).resolve().parents[1]/'config'
    profile=dict(max_linear_speed=.3,max_angular_speed=.8,max_acceleration=1.)
    original=yaml.safe_load((root/'nav2.yaml').read_text())
    baseline=configure_controller(yaml.safe_load((root/'nav2.yaml').read_text()),profile,'dwb')
    assert baseline['controller_server']['ros__parameters']['FollowPath']['max_vel_y']==.3
    a=configure_controller(original,profile,'dwb_matched')['controller_server']['ros__parameters']['FollowPath']
    b=configure_controller(yaml.safe_load((root/'nav2.yaml').read_text()),profile,'mppi',yaml.safe_load((root/'mppi.yaml').read_text()))['controller_server']['ros__parameters']['FollowPath']
    assert a['max_vel_x']==b['vx_max'] and a['min_vel_x']==b['vx_min'] and a['max_vel_y']==b['vy_max']
    assert b['vx_max']**2+b['vy_max']**2<=profile['max_linear_speed']**2+1e-12
    assert b['motion_model']=='Omni' and b['CostCritic']['consider_footprint']
    with pytest.raises(ValueError):configure_controller({},profile,'unknown')


def test_pose_stop_requires_observed_quiet_time_not_ack_or_gap():
    s=StopObservation(0,0)
    s.add(0,0,0,0,0);s.add(.1,.1,0,0,.1);assert not s.confirmed
    for t in (.2,.3,.4,.5):s.add(t,.1,0,0,t)
    assert s.confirmed and s.result()['stop_latency_simulation_seconds']==pytest.approx(.1)
    missing=StopObservation(0,0)
    missing.add(0,0,0,0,0);missing.add(1,0,0,0,1)
    assert not missing.confirmed


def test_snapshot_exposes_paused_clock_missing_initialization_and_conflicting_tf_parents():
    # Real ROS message types, no ROS context/sockets; exercise snapshot assembly.
    probe=object.__new__(NavigationProbe)
    probe.poll=lambda:None
    probe.clock_ns=10_000_000_000;probe.clock_changed=time.monotonic()
    probe.mode='amcl';probe.expected_mode='amcl'
    probe.buffer=Object(can_transform=lambda *args:True)
    probe.scan_topic='/sim/scan'
    probe.edges=set()
    def observe_edge(parent, child):
        transform = TransformStamped()
        transform.header.frame_id = parent
        transform.child_frame_id = child
        probe.tf(TFMessage(transforms=[transform]))

    for parent, child in [('map', 'odom'), ('odom', 'base_footprint'), ('base_footprint', 'base_link')]:
        observe_edge(parent, child)
    probe.services={'map_server':None,'amcl':None,'bt_navigator':None}
    probe.states={key:(3,time.monotonic()) for key in probe.services}
    probe.param_requests={key:['use_sim_time'] for key in ('map_server','amcl','controller_server','bt_navigator')}
    probe.parameters={key:{'use_sim_time':Object(bool_value=True)} for key in probe.param_requests}
    probe.parameters['controller_server'].update(odom_topic=Object(string_value='/sim/odom'),
        **{'FollowPath.plugin':Object(string_value='dwb_core::DWBLocalPlanner')})
    grid=OccupancyGrid();grid.header.frame_id='map';grid.info.resolution=.05;grid.info.width=grid.info.height=1;grid.data=[0]
    scan=LaserScan();scan.header.frame_id='debug_scan_link';scan.header.stamp=Time(nanoseconds=9_950_000_000).to_msg();scan.angle_increment=.1;scan.ranges=[1.]
    truth=Odometry();truth.header.frame_id='world';truth.child_frame_id='base_link';truth.header.stamp=scan.header.stamp
    pose=PoseWithCovarianceStamped();pose.header.frame_id='map'
    probe.messages={key:(msg,time.monotonic()) for key,msg in dict(map=grid,scan=scan,truth=truth,amcl=pose).items()}
    assert probe.snapshot()['ready']
    probe.clock_changed=time.monotonic()-2
    assert not probe.snapshot()['facts']['clock_advancing']
    probe.clock_changed=time.monotonic();probe.messages.pop('amcl')
    observe_edge('world', 'odom')
    report=probe.snapshot()
    assert not report['ready'] and report['facts']['observed_multiple_parents']['odom']==['map','world']
    assert any('initial guess' in reason for reason in report['blockers'])


@pytest.mark.parametrize('controller,stress', [('mppi','scan_noise'),('dwb_matched','odom_bias')])
def test_generated_launch_routes_actual_experimental_inputs(tmp_path,monkeypatch,controller,stress):
    path=Path(__file__).resolve().parents[1]/'launch/navigation.launch.py'
    spec=importlib.util.spec_from_file_location('experiment_launch_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    real=tempfile.TemporaryDirectory;owned=[]
    def directory(**kwargs):
        result=real(dir=tmp_path,**kwargs);owned.append(result);return result
    monkeypatch.setattr(module.tempfile,'TemporaryDirectory',directory)
    ctx=LaunchContext();desc=Path(get_package_share_directory('prm_sentry_description'))
    ctx.launch_configurations.update(profile=str(desc/'config/provisional_omni.yaml'),localization='amcl',
        controller=controller,stress=stress,stress_seed='7',rviz='false',headless='true',record_localization='true',
        record_collisions='true',results_dir=str(tmp_path/'results'))
    try:
        assert module.setup(ctx)
        params=yaml.safe_load((Path(owned[0].name)/'nav2.yaml').read_text())
        scan='/sim/scan_nav' if stress=='scan_noise' else '/sim/scan'
        assert params['amcl']['ros__parameters']['scan_topic']==scan
        for name in ('local_costmap','global_costmap'):
            assert params[name][name]['ros__parameters']['obstacle_layer']['scan']['topic']==scan
        plugin=params['controller_server']['ros__parameters']['FollowPath']['plugin']
        assert plugin==('nav2_mppi_controller::MPPIController' if controller=='mppi' else 'dwb_core::DWBLocalPlanner')
        assert all(params[name]['ros__parameters']['odom_topic']=='/sim/odom' for name in ('bt_navigator','controller_server'))
    finally:
        for folder in owned:folder.cleanup()
