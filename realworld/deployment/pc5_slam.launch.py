"""Use the installed MID360 LIO-SAM binaries without its static map TF or demo URDF."""
import importlib.util
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import LaunchConfigurationEquals
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    project = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location('deployment_config', Path(__file__).with_name('deployment_config.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    interface = module.load_config('pc5', project)['interface']
    env = module.pc5_ros_environment(str(project), LaunchConfiguration('interface'))
    actions = [
        DeclareLaunchArgument('interface', default_value=str(interface)),
        DeclareLaunchArgument('mode', default_value='mapping', choices=['mapping', 'localization']),
        DeclareLaunchArgument('map_directory', default_value=str(Path.home() / 'h1_maps/lab_01')),
        DeclareLaunchArgument('params_file', default_value=PathJoinSubstitution(
            [FindPackageShare('lio_sam'), 'config', 'params.yaml'])),
    ]
    for suffix in ('imuPreintegration', 'imageProjection', 'featureExtraction', 'mapOptimization'):
        # Keep upstream's hard-coded lidar_link off the robot's TF tree.
        remaps = [('/tf', '/lio_sam/tf')]
        if suffix == 'imuPreintegration':
            remaps.append(('/lio_sam/mapping/odometry_incremental', '/h1/lio/imu_correction'))
        if suffix == 'imageProjection':
            remaps.append(('lio_sam/deskew/cloud_deskewed', '/livox/lidar'))
        actions.append(Node(
            package='lio_sam', executable='lio_sam_' + suffix,
            output='both' if suffix == 'imuPreintegration' else 'screen',
            additional_env=env, remappings=remaps,
            parameters=[LaunchConfiguration('params_file'), {
                'pointCloudTopic': '/livox/lidar_custom',
                'lidarFrame': 'h1_lio_raw' if suffix == 'imuPreintegration' else 'livox_frame',
                'baselinkFrame': 'h1_lio_base' if suffix == 'imuPreintegration' else 'livox_frame',
                'downsampleRate': 1, 'savePCD': False}]))
    actions.append(Node(
        package='tf2_ros', executable='static_transform_publisher',
        arguments=['--x', '0', '--y', '0', '--z', '0', '--roll', '0', '--pitch', '0', '--yaw', '0',
                   '--frame-id', 'h1_lio_base', '--child-frame-id', 'h1_lio_raw'],
        additional_env=env, output='screen'))
    actions.append(ExecuteProcess(
        cmd=[sys.executable, '-m', 'realworld.localization.imu_correction_gate'],
        cwd=str(project), additional_env=env, output='both'))
    actions.append(ExecuteProcess(
        condition=LaunchConfigurationEquals('mode', 'localization'),
        cmd=[sys.executable, '-m', 'realworld.localization.node', '--ros-args', '-p',
             ['map_directory:=', LaunchConfiguration('map_directory')]],
        cwd=str(project), additional_env=env, output='screen'))
    return LaunchDescription(actions)
