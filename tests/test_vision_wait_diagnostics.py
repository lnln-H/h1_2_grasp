"""Human-readable reasons must distinguish recognition from task acceptance."""
from pathlib import Path
from types import SimpleNamespace as NS
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realworld/grasp'))
from real_grasp import vision_wait_reason


def test_reports_current_prompt_gate_even_if_tracker_has_old_pose():
    cmd = NS(request_image=True, vision_diagnostics={'task_pose': {'reason': '本次快照已提供给共同任务'}})
    prompt = NS(registered=True, prompted=False, add_future=None, prompt_future=None)
    assert '当前轮次尚无成功的框选' in vision_wait_reason(cmd, prompt, None)


def test_reports_pose_rejection_after_prompt():
    cmd = NS(request_image=True, vision_diagnostics={})
    prompt = NS(registered=True, prompted=True, add_future=None, prompt_future=None)
    assert 'untrusted' in vision_wait_reason(cmd, prompt, 'untrusted')


def test_reports_task_snapshot_gate_after_pc3_acceptance():
    cmd = NS(request_image=True, vision_diagnostics={'task_pose': {'reason': '位姿图像早于任务开始请求，等待更新帧'}})
    prompt = NS(registered=True, prompted=True, add_future=None, prompt_future=None)
    assert '早于任务开始请求' in vision_wait_reason(cmd, prompt, None)


def test_reports_waiting_for_observation_when_camera_not_requested():
    cmd = NS(request_image=False, vision_diagnostics={})
    assert '尚未请求视觉' in vision_wait_reason(cmd, None, None)
