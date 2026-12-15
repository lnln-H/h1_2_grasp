"""PC5 SAM2 and FoundationPose."""
from pathlib import Path
import importlib.util
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution


def generate_launch_description():
    project = Path(__file__).resolve().parents[2]
    spec = importlib.util.spec_from_file_location('deployment_config', Path(__file__).with_name('deployment_config.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    config = module.load_config('pc5', project)
    path = lambda key: module.configured_path(config[key], project)
    tracker = LaunchConfiguration('tracker_workspace')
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
        DeclareLaunchArgument('tracker_workspace', default_value=path('tracker_workspace')),
        DeclareLaunchArgument('tracker_environment', default_value=str(config['tracker_environment'])),
        DeclareLaunchArgument('foundationpose_engine', default_value=str(config['foundationpose_engine'])),
        DeclareLaunchArgument('pose_diagnostics', default_value='0', choices=['0', '1']),
        DeclareLaunchArgument('camera', default_value='right', choices=['right', 'head']),
        DeclareLaunchArgument('conda_setup', default_value=path('conda_setup')),
        DeclareLaunchArgument('interface', default_value=str(config['interface'])),
        DeclareLaunchArgument('tracker_cache', default_value=path('tracker_cache')),
        ExecuteProcess(
            name='pose_tracker', output='screen',
            additional_env={**environment, 'H1_TRACKER_CYCLONEDDS_URI': environment['CYCLONEDDS_URI'],
                            'POSE_TRACKER_CACHE': LaunchConfiguration('tracker_cache'),
                            'POSE_TRACKER_SAM2_COMPILED': '0'},
            cmd=['bash', '-ec',
                 'source "$1"; conda activate "$2"; source "$3/install/local_setup.bash"; '
                 'export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; '
                 'export CYCLONEDDS_URI="$H1_TRACKER_CYCLONEDDS_URI"; '
                 'exec ros2 launch pose_tracker_bringup tracker.launch.py config:="$6" '
                 'image:=/camera/$7/color/image_raw '
                 'depth:=/camera/$7/aligned_depth_to_color/image_raw '
                 'camera_info:=/camera/$7/color/camera_info manual_prompt:=false '
                 'foundationpose_engine:="$4" pose_diagnostics:="$5"',
                 'pose_tracker', LaunchConfiguration('conda_setup'),
                 LaunchConfiguration('tracker_environment'), tracker,
                 LaunchConfiguration('foundationpose_engine'), LaunchConfiguration('pose_diagnostics'),
                 PathJoinSubstitution([LaunchConfiguration('project_root'), 'realworld', 'deployment', 'config', 'pc5_tracker.yaml']),
                 LaunchConfiguration('camera')]),
        ExecuteProcess(
            name='fp_box_coordinator', output='screen',
            additional_env={**environment, 'H1_TRACKER_CYCLONEDDS_URI': environment['CYCLONEDDS_URI']},
            cmd=['bash', '-ec',
                 'source "$1"; conda activate "$2"; source "$3/install/local_setup.bash"; '
                 'export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp; '
                 'export CYCLONEDDS_URI="$H1_TRACKER_CYCLONEDDS_URI"; '
                 'exec python "$4" --ros-args -p camera:="$5"',
                 'fp_box_coordinator', LaunchConfiguration('conda_setup'),
                 LaunchConfiguration('tracker_environment'), tracker,
                 PathJoinSubstitution([LaunchConfiguration('project_root'), 'realworld', 'grasp', 'fp_box_coordinator.py']),
                 LaunchConfiguration('camera')]),
    ])
