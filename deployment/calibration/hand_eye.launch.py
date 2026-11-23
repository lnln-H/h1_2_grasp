"""Collect Q12 hand-eye samples from the existing H1-2 bridge and RGB stream."""
from datetime import datetime
import os
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, SetEnvironmentVariable, EmitEvent
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration

PROJECT = Path(__file__).resolve().parents[2]


def build(context):
    output_arg = LaunchConfiguration('output').perform(context)
    output = Path(output_arg).expanduser() if output_arg else PROJECT / 'outputs/hand_eye_real' / datetime.now().strftime('session_%Y%m%d_%H%M%S_%f')
    if not output.is_absolute():
        output = PROJECT / output
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        raise RuntimeError(f'Output must be a new or empty directory: {output}')
    python = sys.executable
    image = LaunchConfiguration('image_topic').perform(context)
    info = LaunchConfiguration('camera_info_topic').perform(context)
    base = LaunchConfiguration('base_frame').perform(context)
    hand = LaunchConfiguration('hand_frame').perform(context)
    state = LaunchConfiguration('state_topic').perform(context)
    preview = LaunchConfiguration('preview').perform(context).lower() in ('true', '1', 'yes', 'on')
    tf_query = LaunchConfiguration('tf_query_time').perform(context)
    pose_source = LaunchConfiguration('pose_time_source').perform(context)
    fk = ExecuteProcess(cmd=[python, '-u', '-m', 'deployment.calibration.hand_eye_robot_tf', '--state-topic', state,
                             '--base-frame', base, '--hand-frame', hand], cwd=str(PROJECT), output='screen',
                        condition=IfCondition(LaunchConfiguration('publish_fk')))
    cmd = [python, '-u', '-m', 'deployment.calibration.record_hand_eye', '--image-topic', image,
           '--camera-info-topic', info, '--base-frame', base, '--hand-frame', hand,
           '--output', str(output), '--pose-time-source', pose_source, '--tf-query-time', tf_query,
           '--service-control']
    if preview:
        cmd.append('--preview')
    recorder = ExecuteProcess(cmd=cmd, cwd=str(PROJECT), output='screen')
    inspect = ExecuteProcess(cmd=[python, '-u', '-m', 'scripts.calibration.hand_eye', 'inspect',
                                  str(output / 'dataset.json'), '--output', str(output / 'corners')],
                             cwd=str(PROJECT), output='screen')
    solve = ExecuteProcess(cmd=[python, '-u', '-m', 'scripts.calibration.hand_eye', 'solve',
                                str(output / 'dataset.json'), '--result', str(output / 'result.json')],
                           cwd=str(PROJECT), output='screen')

    def after_record(event, _context):
        if event.returncode != 0 or not (output / 'dataset.json').exists():
            return [LogInfo(msg='没有完成采集或没有数据；不执行求解。'), EmitEvent(event=Shutdown())]
        return [LogInfo(msg='采集结束，正在生成角点图并求解。'), inspect]

    def after_inspect(event, _context):
        if event.returncode != 0:
            return [LogInfo(msg='角点检查失败；请查看日志。'), EmitEvent(event=Shutdown())]
        return [solve]

    def after_solve(event, _context):
        message = f'标定结果: {output / "result.json"}' if event.returncode == 0 else '求解失败；请查看日志，补采后使用新目录。'
        return [LogInfo(msg=message), EmitEvent(event=Shutdown())]

    return [SetEnvironmentVariable('PYTHONPATH', f'{PROJECT}:{PROJECT / "src"}:{os.environ.get("PYTHONPATH", "")}'),
            LogInfo(msg=f'采集目录: {output}'),
            RegisterEventHandler(OnProcessExit(target_action=recorder, on_exit=after_record)),
            RegisterEventHandler(OnProcessExit(target_action=inspect, on_exit=after_inspect)),
            RegisterEventHandler(OnProcessExit(target_action=solve, on_exit=after_solve)), fk, recorder]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('output', default_value='', description='New session directory; auto-generated when empty'),
        DeclareLaunchArgument('image_topic', default_value='/camera/right/color/image_raw'),
        DeclareLaunchArgument('camera_info_topic', default_value='/camera/right/color/camera_info'),
        DeclareLaunchArgument('state_topic', default_value='/lowstate'),
        DeclareLaunchArgument('base_frame', default_value='right_ankle_roll_link'),
        DeclareLaunchArgument('hand_frame', default_value='right_base_link'),
        DeclareLaunchArgument('publish_fk', default_value='true', description='false when correct TF already exists'),
        DeclareLaunchArgument('preview', default_value='false', description='Show OpenCV window; S capture, Q finish'),
        DeclareLaunchArgument('tf_query_time', default_value='image_receipt'),
        DeclareLaunchArgument('pose_time_source', default_value='lowstate_receipt_time'),
        OpaqueFunction(function=build),
    ])
