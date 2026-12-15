"""PC4 x86 control entry, reusing the shared real-world deployment."""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('policy', default_value=''),
        DeclareLaunchArgument('ik_method', default_value='solve_then_interpolate'),
        DeclareLaunchArgument('prompt_mode', default_value='manual', choices=['config', 'auto', 'manual']),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(__file__).with_name('pc3.launch.py'))),
            launch_arguments={
                'interface': 'eth0',
                'control_environment': '',
                'toolchain_host': 'x86_64-conda-linux-gnu',
                'bridge_params': str(Path(__file__).resolve().parents[2] / 'realworld/deployment/config/H1_2_bridge_hardware.yaml'),
                'policy': LaunchConfiguration('policy'),
                'ik_method': LaunchConfiguration('ik_method'),
                'prompt_mode': LaunchConfiguration('prompt_mode'),
            }.items(),
        ),
    ])
