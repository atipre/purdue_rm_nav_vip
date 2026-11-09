"""The same navigation stack plus an independent, passive trajectory recorder."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup = Path(get_package_share_directory('prm_sentry_bringup'))
    desc = Path(get_package_share_directory('prm_sentry_description'))
    defaults = dict(localization='amcl', controller='dwb', stress='nominal', stress_seed='1',
                    headless='true', rviz='false', results_dir=str(Path.cwd()/'results'),
                    profile=str(desc/'config/provisional_omni.yaml'))
    recorder = Node(package='prm_sentry_evaluation', executable='trajectory_recorder', output='screen',
                    parameters=[{'use_sim_time': True, 'output_directory': LaunchConfiguration('results_dir')}])
    navigation = IncludeLaunchDescription(PythonLaunchDescriptionSource(str(bringup/'launch/navigation.launch.py')),
        launch_arguments={key: LaunchConfiguration(key) for key in defaults}.items())
    return LaunchDescription([*[DeclareLaunchArgument(key, default_value=value) for key, value in defaults.items()],
        RegisterEventHandler(OnProcessExit(target_action=recorder,
            on_exit=[EmitEvent(event=Shutdown(reason='Required trajectory recorder exited'))])), navigation, recorder])
