"""PC3: the original external bridge and shared real-world control entry point."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    project = Path(__file__).resolve().parents[2]
    root = LaunchConfiguration('project_root')
    bridge = LaunchConfiguration('bridge_workspace')
    interface = LaunchConfiguration('interface')
    environment = {
        'CONDA_TOOLCHAIN_HOST': 'aarch64-conda-linux-gnu',
        'H1_ROS_ENV': LaunchConfiguration('control_environment'),
        'H1_BRIDGE_WORKSPACE': bridge,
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
        DeclareLaunchArgument('bridge_workspace', default_value='/home/unitree/humanoid_bridge_ws'),
        DeclareLaunchArgument('tracker_workspace', default_value='/home/unitree/pose_tracker_ros2'),
        DeclareLaunchArgument('control_environment', default_value='/home/unitree/miniforge3/envs/h1_control'),
        DeclareLaunchArgument('interface', default_value='eth10'),
        DeclareLaunchArgument('ik_method', default_value='solve_then_interpolate'),
        ExecuteProcess(
            name='h1_2_bridge', output='screen', additional_env=environment,
            cmd=['bash', '-ec',
                 'source "$1/realworld/env/activate_ros2.sh"; '
                 'source "$1/realworld/env/setup_unitree.sh"; '
                 'exec ros2 run robot_bridge H1_2_bridge --ros-args --params-file "$2"',
                 'h1_2_bridge', root, PathJoinSubstitution([
                     bridge, 'src', 'humanoid_bridge', 'robot_bridge', 'params', 'H1_2_config.yaml'])]),
        ExecuteProcess(
            name='h1_2_real_grasp', output='screen', additional_env=environment,
            cmd=['bash', PathJoinSubstitution([root, 'realworld', 'grasp', 'run.sh']),
                 '--execute', '--ik-method', LaunchConfiguration('ik_method')]),
    ])
