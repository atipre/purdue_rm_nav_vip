"""Single provisional robot. No real hardware nodes or map localization launched."""
from pathlib import Path
import os
import shutil
import tempfile
import math
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from prm_sentry_description.model import load_profile, render_model
from prm_sentry_sim.contact_configuration import instrument_contacts
from prm_sentry_sim.stress import stress_configuration


def setup(context):
    if shutil.which('ign') is None:
        raise RuntimeError('Ignition Fortress is missing: install ignition-fortress and ros-humble-ros-gz')
    for package in ('ros_gz_sim', 'ros_gz_bridge'):
        get_package_share_directory(package)
    sim = Path(get_package_share_directory('prm_sentry_sim'))
    desc = Path(get_package_share_directory('prm_sentry_description'))
    world_name = LaunchConfiguration('world').perform(context)
    world_files = {'training': 'training.sdf', 'maze': 'turtlebot4_maze.sdf'}
    if world_name not in world_files:
        raise ValueError('world must be training or maze')
    world_path = sim / 'worlds' / world_files[world_name]
    sdf_world_name = ET.parse(world_path).find('world').attrib['name']
    spawn_pose = [float(LaunchConfiguration(key).perform(context)) for key in ('x', 'y', 'yaw')]
    if not all(math.isfinite(x) for x in spawn_pose):
        raise ValueError('Spawn coordinates must be finite')
    p = load_profile(LaunchConfiguration('profile').perform(context))
    planar = LaunchConfiguration('planar_odometry').perform(context).lower()
    if planar not in ('true', 'false'):
        raise ValueError('planar_odometry must be true or false')
    sdf, urdf = render_model(p, desc / 'models/provisional.sdf.in', planar_odometry=planar == 'true')
    sdf, scan_stress = stress_configuration(sdf, LaunchConfiguration('stress', default='nominal').perform(context),
                                            LaunchConfiguration('stress_seed', default='1').perform(context))
    record = LaunchConfiguration('record_collisions').perform(context).lower()
    if record not in ('true', 'false'):
        raise ValueError('record_collisions must be true or false')
    sdf = instrument_contacts(sdf, world_path, p['profile'],
                              LaunchConfiguration('results_dir').perform(context) if record == 'true' else None)
    headless = LaunchConfiguration('headless').perform(context).lower()
    if headless not in ('true', 'false'):
        raise ValueError('headless must be true or false')
    source = LaunchConfiguration('command_source').perform(context)
    if source not in ('manual', 'autonomous'):
        raise ValueError('command_source must be manual or autonomous')
    start_gate = LaunchConfiguration('start_gate').perform(context).lower()
    if start_gate not in ('true', 'false'):
        raise ValueError('start_gate must be true or false')
    command = ['ign', 'gazebo', '-r', '-v', '3']
    if headless == 'true':
        command += ['-s', '--headless-rendering']
    command += [str(world_path)]
    plugin_dir = str(Path(get_package_prefix('prm_sentry_sim')) / 'lib')
    plugin_path = os.pathsep.join(filter(None, [plugin_dir, os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH', '')]))
    gazebo = ExecuteProcess(cmd=command, output='screen',
                            additional_env={'IGN_GAZEBO_SYSTEM_PLUGIN_PATH': plugin_path})
    generated = tempfile.TemporaryDirectory(prefix='prm_sentry_model_')
    model_path = Path(generated.name) / 'robot.sdf'
    model_path.write_text(sdf)
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', sdf_world_name, '-file', str(model_path), '-name', 'provisional_sentry',
                            '-allow_renaming', 'false', '-z', str(p['base_height'] + 0.005),
                            '-x', str(spawn_pose[0]), '-y', str(spawn_pose[1]), '-Y', str(spawn_pose[2])],
                 parameters=[{'use_sim_time': True}])
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': str(sim / 'config/bridge.yaml'), 'use_sim_time': True}])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': urdf, 'use_sim_time': True}])
    gate_parameters = {'use_sim_time': True, 'drive_model': 'omni' if p['profile'] == 'provisional_omni' else 'differential'}
    if p['profile'] == 'provisional_omni':
        for key in ('max_linear_speed', 'max_angular_speed', 'command_timeout'):
            gate_parameters[key] = p[key]
    gate = Node(package='prm_sentry_interfaces', executable='command_gate', output='screen',
                parameters=[gate_parameters],
                remappings=[('command', '/sim/cmd_vel_' + source)])

    def spawn_exit(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Robot spawn failed'))]
        return []

    def cleanup(_event, _context):
        generated.cleanup()
        return []

    processes = [gazebo, bridge, rsp] + ([gate] if start_gate == 'true' else [])
    if scan_stress is not None:
        processes.append(Node(package='prm_sentry_sim', executable='scan_stress', parameters=[scan_stress], output='screen'))
    actions = [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawn_exit)),
               RegisterEventHandler(OnShutdown(on_shutdown=cleanup))]
    for process in processes:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=process, on_exit=[EmitEvent(event=Shutdown(reason='Required simulation process exited'))])))
    return actions + processes + [spawn]


def generate_launch_description():
    desc = Path(get_package_share_directory('prm_sentry_description'))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true', description='Server with EGL sensors; false starts GUI'),
        DeclareLaunchArgument('world', default_value='training', choices=['training', 'maze']),
        DeclareLaunchArgument('stress', default_value='nominal', choices=['nominal', 'scan_noise', 'scan_dropout', 'odom_bias']),
        DeclareLaunchArgument('stress_seed', default_value='1'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('planar_odometry', default_value='false', choices=['true', 'false'],
                              description='Omni only: odom->base_footprint with nominal fixed base_link height'),
        DeclareLaunchArgument('record_collisions', default_value='true', choices=['true', 'false'],
                              description='Write native contact CSV/summary; status monitoring remains enabled when false'),
        DeclareLaunchArgument('results_dir', default_value=str(Path.cwd()/'results')),
        DeclareLaunchArgument('profile', default_value=str(desc / 'config/provisional_omni.yaml'),
                              description='Omni is default; legacy provisional_diff_drive.yaml remains a diagnostic profile'),
        DeclareLaunchArgument('command_source', default_value='manual', choices=['manual', 'autonomous']),
        DeclareLaunchArgument('start_gate', default_value='true', choices=['true', 'false'],
                              description='false is ONLY for the isolated simulator-backend watchdog test'),
        OpaqueFunction(function=setup),
    ])
