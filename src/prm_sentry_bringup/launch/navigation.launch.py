"""Official maze: mutually exclusive ground-truth or scan/AMCL localization."""
from pathlib import Path
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from prm_sentry_description.model import load_profile, render_model
from prm_sentry_bringup.footprint import collision_footprint


def setup(context):
    mode = LaunchConfiguration('localization').perform(context)
    if mode not in ('ground_truth', 'amcl'):
        raise ValueError('localization must be ground_truth or amcl')
    record = LaunchConfiguration('record_localization').perform(context).lower()
    if record not in ('true', 'false'):
        raise ValueError('record_localization must be true or false')
    rviz = LaunchConfiguration('rviz').perform(context).lower()
    if rviz not in ('true', 'false'):
        raise ValueError('rviz must be true or false')
    bringup = Path(get_package_share_directory('prm_sentry_bringup'))
    sim = Path(get_package_share_directory('prm_sentry_sim'))
    profile_path = LaunchConfiguration('profile').perform(context)
    profile = load_profile(profile_path)
    if profile['profile'] != 'provisional_omni':
        raise ValueError('This navigation baseline requires the provisional_omni profile')
    sdf, _ = render_model(profile)
    footprint = str(collision_footprint(sdf))
    parameters = yaml.safe_load((bringup/'config/nav2.yaml').read_text())
    if mode == 'amcl':
        parameters.update(yaml.safe_load((bringup/'config/amcl.yaml').read_text()))
        for name in ('bt_navigator', 'controller_server'):
            parameters[name]['ros__parameters']['odom_topic'] = '/sim/odom'
    for name in ('local_costmap', 'global_costmap'):
        parameters[name][name]['ros__parameters']['footprint'] = footprint
    controller = parameters['controller_server']['ros__parameters']['FollowPath']
    v, w = min(.3, profile['max_linear_speed']), min(.8, profile['max_angular_speed'])
    for axis in ('x', 'y'):
        controller['max_vel_'+axis] = v
        controller['min_vel_'+axis] = -v
        controller['acc_lim_'+axis] = min(.8, profile['max_acceleration']/2**.5)
        controller['decel_lim_'+axis] = -controller['acc_lim_'+axis]
    controller['max_speed_xy'] = v; controller['max_vel_theta'] = w
    parameters['map_server']['ros__parameters']['yaml_filename'] = str(bringup/'maps/maze.yaml')
    navigator = parameters['bt_navigator']['ros__parameters']
    navigator['default_nav_to_pose_bt_xml'] = str(bringup/'behavior_trees/navigate.xml')
    navigator['default_nav_through_poses_bt_xml'] = str(bringup/'behavior_trees/navigate_through_poses.xml')
    generated = tempfile.TemporaryDirectory(prefix='prm_nav2_')
    config = Path(generated.name)/'nav2.yaml'
    config.write_text(yaml.safe_dump(parameters))
    lifecycle = [('map_server', 'nav2_map_server', 'map_server')]
    nodes = []
    if mode == 'ground_truth':
        nodes.append(Node(package='prm_sentry_interfaces', executable='ground_truth_correction',
                          parameters=[{'use_sim_time': True}], output='screen'))
    else:
        lifecycle.append(('amcl', 'nav2_amcl', 'amcl'))
    lifecycle += [
        ('controller_server', 'nav2_controller', 'controller_server'),
        ('planner_server', 'nav2_planner', 'planner_server'),
        ('behavior_server', 'nav2_behaviors', 'behavior_server'),
        ('bt_navigator', 'nav2_bt_navigator', 'bt_navigator'),
    ]
    names = [name for name, _, _ in lifecycle]
    for name, package, executable in lifecycle:
        nodes.append(Node(package=package, executable=executable, name=name, output='screen',
                          parameters=[str(config)], remappings=[('cmd_vel', '/sim/cmd_vel_autonomous')]))
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', output='screen',
                      parameters=[{'use_sim_time': True, 'autostart': True, 'node_names': names,
                                   'bond_timeout': 4.0, 'attempt_respawn_reconnection': False}]))
    if record == 'true':
        nodes.append(Node(package='prm_sentry_interfaces', executable='localization_error_recorder',
                          parameters=[{'use_sim_time': True, 'localization_mode': mode,
                                       'output_directory': LaunchConfiguration('results_dir').perform(context)}],
                          output='screen'))
    simulator = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(sim/'launch/sim.launch.py')),
        launch_arguments={'world': 'maze', 'headless': LaunchConfiguration('headless'),
                          'profile': profile_path, 'command_source': 'autonomous', 'start_gate': 'true',
                          'planar_odometry': 'true' if mode == 'amcl' else 'false',
                          'record_collisions': LaunchConfiguration('record_collisions'),
                          'results_dir': LaunchConfiguration('results_dir'),
                          'x': '0.0', 'y': '0.0', 'yaw': '0.0'}.items())

    def cleanup(_event, _context):
        generated.cleanup()
        return []

    actions = [RegisterEventHandler(OnShutdown(on_shutdown=cleanup))]
    for node in nodes:
        actions.append(RegisterEventHandler(OnProcessExit(
            target_action=node, on_exit=[EmitEvent(event=Shutdown(reason='Required navigation process exited'))])))
    if rviz == 'true':
        nodes.append(Node(package='rviz2', executable='rviz2', output='screen',
                          arguments=['-d', str(bringup/'rviz/navigation.rviz')],
                          parameters=[{'use_sim_time': True}]))
    return actions+[simulator]+nodes


def generate_launch_description():
    desc = Path(get_package_share_directory('prm_sentry_description'))
    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('localization', default_value='ground_truth', choices=['ground_truth', 'amcl']),
        DeclareLaunchArgument('record_localization', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('record_collisions', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('results_dir', default_value=str(Path.cwd()/'results')),
        DeclareLaunchArgument('profile', default_value=str(desc/'config/provisional_omni.yaml')),
        OpaqueFunction(function=setup),
    ])
