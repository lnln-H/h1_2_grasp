"""PC5 hardware drivers."""
from pathlib import Path
import importlib.util
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    project = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location('deployment_config', Path(__file__).with_name('deployment_config.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    config = module.load_config('pc5', project)
    path = lambda key: module.configured_path(config[key], project)
    drivers = LaunchConfiguration('driver_directory')
    interface = LaunchConfiguration('interface')
    environment = {
        'ROS_DOMAIN_ID': '0', 'ROS_LOCALHOST_ONLY': '0',
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
        'H1_SCENE_ROOT': LaunchConfiguration('project_root'),
        'CYCLONEDDS_URI': [
            '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="',
            interface, '"/></Interfaces></General></Domain></CycloneDDS>'],
    }
    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=str(project)),
        DeclareLaunchArgument('driver_directory', default_value=path('driver_directory')),
        DeclareLaunchArgument('interface', default_value=str(config['interface'])),
        DeclareLaunchArgument('enable_lidar', default_value='true'),
        ExecuteProcess(
            name='three_realsense', output='screen', additional_env=environment,
            cmd=['bash', PathJoinSubstitution([drivers, 'pc5.sh']),
                 'cameras', '--right', '--head']),
        ExecuteProcess(
            name='inspire_h1', output='screen', additional_env=environment,
            cmd=['bash', PathJoinSubstitution([drivers, 'pc5.sh']), 'hands']),
        ExecuteProcess(
            name='livox_ros_driver2', output='screen', additional_env=environment,
            condition=IfCondition(LaunchConfiguration('enable_lidar')),
            cmd=['bash', PathJoinSubstitution([drivers, 'pc5.sh']), 'lidar']),

    ])
