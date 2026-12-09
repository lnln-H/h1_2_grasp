"""Launch three serial-bound RealSense cameras as one managed ROS launch.

The wrist camera starts first; staggered startup reduces simultaneous USB
initialisation. launch owns all nodes and shuts them down on Ctrl+C.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def camera(name, serial):
    # ROS wrapper 4.51 uses <module>.profile; newer wrappers name each stream.
    legacy_profiles = os.environ.get('REALSENSE_PROFILE_STYLE') == 'legacy'
    return Node(
        package='realsense2_camera',
        executable='realsense2_camera_node',
        namespace='camera/' + name if legacy_profiles else 'camera',
        name=name,
        output='screen',
        emulate_tty=True,
        respawn=True,
        respawn_delay=5.0,
        condition=IfCondition(LaunchConfiguration('enable_' + name)),
        parameters=[{
            'camera_name': name,
            'camera_namespace': 'camera',
            'serial_no': '_' + serial,
            'enable_color': True,
            'enable_depth': True,
            # Match rs_launch.py defaults; the node's own defaults may enable
            # extra infrared/IMU streams when launched directly.
            'enable_infra': False,
            'enable_infra1': False,
            'enable_infra2': False,
            'enable_gyro': False,
            'enable_accel': False,
            'enable_motion': False,
            ('rgb_camera.profile' if legacy_profiles else 'rgb_camera.color_profile'): '640x480x6',
            ('depth_module.profile' if legacy_profiles else 'depth_module.depth_profile'): '640x480x6',
            'align_depth.enable': True,
            'pointcloud.enable': False,
        }],
    )


def launch_selected(context):
    devices = [('right', '339222071171'), ('head', '337122072045'), ('left', '420222071645')]
    selected = [(name, os.environ.get('REALSENSE_' + name.upper() + '_SERIAL', serial)) for name, serial in devices
                if IfCondition(LaunchConfiguration('enable_' + name)).evaluate(context)]
    if any(not serial.isdigit() for _, serial in selected):
        raise ValueError('Enabled cameras require a numeric REALSENSE_<NAME>_SERIAL')
    actions = [LogInfo(msg='Enabled cameras: ' + ', '.join(name for name, _ in selected)
                           + '. Ctrl+C stops all nodes.')]
    for index, (name, serial) in enumerate(selected):
        node = camera(name, serial)
        actions.append(node if index == 0 else TimerAction(period=12.0 * index, actions=[node]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('enable_right', default_value='true'),
        DeclareLaunchArgument('enable_head', default_value='true'),
        DeclareLaunchArgument('enable_left', default_value='true'),
        OpaqueFunction(function=launch_selected),
    ])
