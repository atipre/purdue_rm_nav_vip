"""Single provisional robot. No real hardware nodes or map localization launched."""
from pathlib import Path
import shutil

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from prm_sentry_description.model import load_profile, render_model


def setup(context):
    if shutil.which('ign') is None:
        raise RuntimeError('Ignition Fortress is missing: install ignition-fortress and ros-humble-ros-gz')
    for package in ('ros_gz_sim', 'ros_gz_bridge'):
        get_package_share_directory(package)
    sim = Path(get_package_share_directory('prm_sentry_sim'))
    desc = Path(get_package_share_directory('prm_sentry_description'))
    p = load_profile(LaunchConfiguration('profile').perform(context))
    sdf, urdf = render_model(p, desc / 'models/provisional.sdf.in')
    headless = LaunchConfiguration('headless').perform(context).lower()
    if headless not in ('true', 'false'):
        raise ValueError('headless must be true or false')
    source = LaunchConfiguration('command_source').perform(context)
    if source not in ('manual', 'autonomous'):
        raise ValueError('command_source must be manual or autonomous')
    command = ['ign', 'gazebo', '-r', '-v', '3']
    if headless == 'true':
        command += ['-s', '--headless-rendering']
    command += [str(sim / 'worlds/training.sdf')]
    gazebo = ExecuteProcess(cmd=command, output='screen')
    spawn = Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'training', '-string', sdf, '-name', 'provisional_sentry',
                            '-allow_renaming', 'false', '-z', str(p['base_height'] + 0.005)],
                 parameters=[{'use_sim_time': True}])
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': str(sim / 'config/bridge.yaml'), 'use_sim_time': True}])
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': urdf, 'use_sim_time': True}])
    gate = Node(package='prm_sentry_interfaces', executable='command_gate', output='screen',
                parameters=[{'use_sim_time': True}],
                remappings=[('command', '/sim/cmd_vel_' + source)])

    def spawn_exit(event, _context):
        if event.returncode != 0:
            return [EmitEvent(event=Shutdown(reason='Robot spawn failed'))]
        return []

    actions = [RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=spawn_exit))]
    for process in (gazebo, bridge, rsp, gate):
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=process, on_exit=[EmitEvent(event=Shutdown(reason='Required simulation process exited'))])))
    return actions + [gazebo, bridge, rsp, gate, spawn]


def generate_launch_description():
    desc = Path(get_package_share_directory('prm_sentry_description'))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='true', description='Server with EGL sensors; false starts GUI'),
        DeclareLaunchArgument('profile', default_value=str(desc / 'config/provisional_diff_drive.yaml')),
        DeclareLaunchArgument('command_source', default_value='manual', choices=['manual', 'autonomous']),
        OpaqueFunction(function=setup),
    ])
