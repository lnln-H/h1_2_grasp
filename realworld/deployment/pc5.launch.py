"""PC5: existing three-camera, hand, Livox and FoundationPose entry points."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    drivers = LaunchConfiguration('driver_directory')
    tracker = LaunchConfiguration('tracker_workspace')
    interface = LaunchConfiguration('interface')
    environment = {
        'ROS_DOMAIN_ID': '0', 'ROS_LOCALHOST_ONLY': '0',
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
        'CYCLONEDDS_URI': [
            '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="',
            interface, '"/></Interfaces></General></Domain></CycloneDDS>'],
    }
    return LaunchDescription([
        DeclareLaunchArgument('driver_directory', default_value='/home/unitree/h1_deployment'),
        DeclareLaunchArgument('tracker_workspace', default_value='/home/unitree/pose_tracker_ros2'),
        DeclareLaunchArgument('tracker_environment', default_value='pose_tracker'),
        DeclareLaunchArgument('foundationpose_engine', default_value='torch'),
        DeclareLaunchArgument('conda_setup', default_value='/home/unitree/miniforge3/etc/profile.d/conda.sh'),
        DeclareLaunchArgument('interface', default_value='eth10'),
        DeclareLaunchArgument('tracker_cache', default_value='/home/unitree/.cache/pose-tracker-core'),
        ExecuteProcess(
            name='three_realsense', output='screen', additional_env=environment,
            cmd=['bash', PathJoinSubstitution([drivers, 'pc5.sh']),
                 'cameras', '--right', '--head', '--left']),
        ExecuteProcess(
            name='inspire_h1', output='screen', additional_env=environment,
            cmd=['bash', PathJoinSubstitution([drivers, 'pc5.sh']), 'hands']),
        ExecuteProcess(
            name='livox_ros_driver2', output='screen', additional_env=environment,
            cmd=['bash', PathJoinSubstitution([drivers, 'pc5.sh']), 'lidar']),
        ExecuteProcess(
            name='pose_tracker', output='screen',
            additional_env={**environment, 'POSE_TRACKER_CACHE': LaunchConfiguration('tracker_cache'),
                            'POSE_TRACKER_SAM2_COMPILED': '0'},
            cmd=['bash', '-ec',
                 'source "$1"; conda activate "$2"; source "$3/install/local_setup.bash"; '
                 'exec ros2 launch pose_tracker_bringup tracker.launch.py '
                 'image:=/camera/right/color/image_raw '
                 'depth:=/camera/right/aligned_depth_to_color/image_raw '
                 'camera_info:=/camera/right/color/camera_info manual_prompt:=false '
                 'foundationpose_engine:="$4"',
                 'pose_tracker', LaunchConfiguration('conda_setup'),
                 LaunchConfiguration('tracker_environment'), tracker,
                 LaunchConfiguration('foundationpose_engine')]),
    ])
