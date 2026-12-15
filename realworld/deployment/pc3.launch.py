"""PC3: the original external bridge and shared real-world control entry point."""
from pathlib import Path
import os
import importlib.util

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    mode = os.environ.get('H1_CONTROL_MODE', 'grasp')
    if mode not in ('stand', 'teach', 'grasp'):
        raise ValueError(f'Invalid H1_CONTROL_MODE={mode!r}; choose stand, teach or grasp')
    project = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location('deployment_config', Path(__file__).with_name('deployment_config.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    config = module.load_config('pc3', project)
    path = lambda key: module.configured_path(config[key], project)
    root = LaunchConfiguration('project_root')
    bridge = LaunchConfiguration('bridge_workspace')
    interface = LaunchConfiguration('interface')
    grasp_cmd = [
        'bash', PathJoinSubstitution([root, 'realworld', 'grasp', 'run.sh']),
        '--execute', '--ik-method', LaunchConfiguration('ik_method'),
        '--policy', LaunchConfiguration('policy'),
    ]
    if mode == 'teach':
        # run.sh dispatches on its first argument; never start the normal controller too.
        grasp_cmd.insert(2, '--pose-debug')
    if mode == 'stand':
        grasp_cmd.append('--stand-only')
    else:
        grasp_cmd.extend(['--task-dir', LaunchConfiguration('task_dir')])
    environment = {
        'CONDA_TOOLCHAIN_HOST': LaunchConfiguration('toolchain_host'),
        'H1_ROS_ENV': LaunchConfiguration('control_environment'),
        'H1_BRIDGE_WORKSPACE': bridge,
        'H1_BRIDGE_PARAMS': LaunchConfiguration('bridge_params'),
        'H1_POSE_TRACKER_WORKSPACE': LaunchConfiguration('tracker_workspace'),
        'UNITREE_NETWORK_INTERFACE': interface,
        'ROS_DOMAIN_ID': '0', 'ROS_LOCALHOST_ONLY': '0',
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
        'CYCLONEDDS_URI': [
            '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="',
            interface, '"/></Interfaces></General></Domain></CycloneDDS>'],
    }
    return LaunchDescription([
        DeclareLaunchArgument('project_root', default_value=str(project)),
        DeclareLaunchArgument('task_dir', default_value=os.environ.get('H1_TASK_DIR', str(project / 'realworld/grasp/tasks/paperbox'))),
        DeclareLaunchArgument('bridge_workspace', default_value=path('bridge_workspace')),
        DeclareLaunchArgument('bridge_params', default_value=PathJoinSubstitution([
            bridge, 'src', 'humanoid_bridge', 'robot_bridge', 'params', 'H1_2_config.yaml'])),
        DeclareLaunchArgument('tracker_workspace', default_value=path('tracker_workspace')),
        DeclareLaunchArgument('control_environment', default_value=path('control_environment')),
        DeclareLaunchArgument('interface', default_value=str(config['interface'])),
        DeclareLaunchArgument('ik_method', default_value=str(config['ik_method'])),
        DeclareLaunchArgument('toolchain_host', default_value='aarch64-conda-linux-gnu'),
        DeclareLaunchArgument('policy', default_value='', description='ONNX policy path; matching YAML has the same name'),
        ExecuteProcess(
            name='h1_2_bridge', output='screen', additional_env=environment,
            cmd=['bash', '-ec',
                 'source "$1/realworld/env/activate_ros2.sh"; '
                 'source "$1/realworld/env/setup_unitree.sh"; '
                 'exec ros2 run robot_bridge H1_2_bridge --ros-args --params-file "$2"',
                 'h1_2_bridge', root, LaunchConfiguration('bridge_params')]),
        ExecuteProcess(
            name='h1_2_real_grasp', output='screen', additional_env=environment,
            cmd=grasp_cmd),
    ])
