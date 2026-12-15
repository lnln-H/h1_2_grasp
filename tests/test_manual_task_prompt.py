"""Protocol tests for task-scoped manual prompts without robot or ROS graph."""
import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace
import sys
import pytest


def load_prompt(monkeypatch):
    class String:
        data = ''
    class Request:
        pass
    msg = SimpleNamespace(String=String)
    srv = SimpleNamespace(AddObject=SimpleNamespace(Request=Request), Prompt=SimpleNamespace(Request=Request),
                          RemoveObject=SimpleNamespace(Request=Request))
    for name, value in [('std_msgs', SimpleNamespace(msg=msg)), ('std_msgs.msg', msg),
                        ('pose_tracker_msgs', SimpleNamespace(srv=srv)), ('pose_tracker_msgs.srv', srv)]:
        monkeypatch.setitem(sys.modules, name, value)
    spec = importlib.util.spec_from_file_location('task_manual_prompt',
        Path(__file__).resolve().parents[1] / 'realworld/grasp/manual_prompt.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class Future:
    def __init__(self): self.complete = False
    def done(self): return self.complete
    def result(self): return SimpleNamespace(success=True, message='ok')


class Client:
    def __init__(self): self.sent = []
    def service_is_ready(self): return True
    def call_async(self, request):
        future = Future()
        self.sent.append((request, future))
        return future


class Node:
    def __init__(self): self.clients = []; self.messages = []; self.tracker_gid = b'first'
    def create_client(self, *args):
        client = Client(); self.clients.append(client); return client
    def create_publisher(self, *args): return SimpleNamespace(publish=lambda msg: self.messages.append(msg.data))
    def create_subscription(self, *args): return object()
    def get_clock(self): return SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=1000000000))
    def get_logger(self): return SimpleNamespace(warning=lambda msg: None)
    def get_publishers_info_by_topic(self, topic): return [SimpleNamespace(endpoint_gid=self.tracker_gid)]


def test_registration_and_box_are_bound_to_current_generation(monkeypatch):
    module = load_prompt(monkeypatch)
    node = Node(); prompt = module.ManualPrompt(node, {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses'})
    prompt.begin(); prompt.tick()
    request, pending = node.clients[0].sent[-1]
    assert request.id == 'paperbox' and request.mesh_path == ''
    old_token = prompt.token
    prompt.begin()
    prompt.tick()
    assert len(node.clients[0].sent) == 1  # wait for the old service to finish
    pending.complete = True; prompt.tick(); prompt.tick()
    request, pending = node.clients[0].sent[-1]
    pending.complete = True; prompt.tick()
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': old_token, 'box': [1, 2, 10, 20]})))
    prompt.tick()
    assert not node.clients[1].sent
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': prompt.token, 'box': [1, 2, 10, 20]})))
    prompt.tick()
    request, pending = node.clients[1].sent[-1]
    assert request.id == 'paperbox' and request.box == [1., 2., 10., 20.]
    pending.complete = True; prompt.tick()
    assert prompt.prompted and prompt.prompt_stamp == 1.0
    prompt.cancel()
    assert not prompt.prompted and json.loads(node.messages[-1])['token'] is None


def test_confirmed_prompt_reused_but_tracker_restart_requires_new_box(monkeypatch):
    module = load_prompt(monkeypatch)
    node = Node(); prompt = module.ManualPrompt(node, {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses'})
    prompt.begin(); prompt.tick()
    node.clients[0].sent[-1][1].complete = True; prompt.tick()
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': prompt.token, 'box': [1, 2, 10, 20]})))
    prompt.tick(); node.clients[1].sent[-1][1].complete = True; prompt.tick()
    old_token = prompt.token
    prompt.cancel(); prompt.begin(); prompt.tick()
    assert not prompt.prompted and prompt.token != old_token
    assert len(node.clients[2].sent) == 1 and len(node.clients[0].sent) == 1
    assert node.clients[2].sent[-1][0].id == 'paperbox'
    node.clients[2].sent[-1][1].complete = True; prompt.tick(); prompt.tick()
    assert len(node.clients[0].sent) == 2 and len(node.clients[1].sent) == 1
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2000000000))
    node.clients[0].sent[-1][1].complete = True; prompt.tick()
    assert prompt.prompted and prompt.registered and prompt.prompt_stamp == 2.0
    assert len(node.clients[1].sent) == 1  # segmentation was not prompted again
    node.tracker_gid = b'restarted'
    prompt.last_tracker_check -= 2.0
    prompt.tick()
    assert not prompt.prompted and prompt.cached_prompt is None
    assert len(node.clients[0].sent) == 3


def test_new_box_invalidates_old_prompt_until_confirmed(monkeypatch):
    module = load_prompt(monkeypatch)
    node = Node(); prompt = module.ManualPrompt(node, {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses'})
    prompt.begin(); prompt.tick(); node.clients[0].sent[-1][1].complete = True; prompt.tick()
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': prompt.token, 'box': [1, 2, 10, 20]})))
    prompt.tick(); node.clients[1].sent[-1][1].complete = True; prompt.tick()
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': prompt.token, 'box': [2, 3, 20, 30]})))
    assert not prompt.prompted and prompt.cached_prompt is None
    prompt.tick(); node.clients[1].sent[-1][1].complete = True; prompt.tick()
    assert prompt.prompted and len(node.clients[1].sent) == 2


def test_failed_reinitialization_cannot_reuse_previous_pose(monkeypatch):
    module = load_prompt(monkeypatch)
    node = Node(); prompt = module.ManualPrompt(node, {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses'})
    prompt.begin(); prompt.tick(); node.clients[0].sent[-1][1].complete = True; prompt.tick()
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': prompt.token, 'box': [1, 2, 10, 20]})))
    prompt.tick(); node.clients[1].sent[-1][1].complete = True; prompt.tick()
    prompt.begin(); prompt.tick()
    node.clients[2].sent[-1][1].complete = True; prompt.tick(); prompt.tick()
    pending = node.clients[0].sent[-1][1]
    pending.result = lambda: SimpleNamespace(success=False, message='tracker failed')
    pending.complete = True; prompt.tick()
    assert not prompt.prompted and not prompt.registered
    assert len(node.clients[1].sent) == 1


def test_failed_segmentation_reset_blocks_pose_reinitialization(monkeypatch):
    module = load_prompt(monkeypatch)
    node = Node(); prompt = module.ManualPrompt(node, {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses'})
    prompt.begin(); prompt.tick(); node.clients[0].sent[-1][1].complete = True; prompt.tick()
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': prompt.token, 'box': [1, 2, 10, 20]})))
    prompt.tick(); node.clients[1].sent[-1][1].complete = True; prompt.tick()
    prompt.begin(); prompt.tick()
    pending = node.clients[2].sent[-1][1]
    pending.result = lambda: SimpleNamespace(success=False, message='reset failed')
    pending.complete = True; prompt.tick(); prompt.tick()
    assert not prompt.prompted and not prompt.registered
    assert len(node.clients[0].sent) == 1
    assert 'reset failed' in prompt.box_status or '重置' in prompt.box_status


def test_continuous_tracking_keeps_services_and_requires_new_frames(monkeypatch):
    module = load_prompt(monkeypatch)
    node = Node()
    prompt = module.ManualPrompt(node, {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses',
                                        'foundationpose_observe_mode': 'continuous'})
    prompt.begin(); prompt.tick(); node.clients[0].sent[-1][1].complete = True; prompt.tick()
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': prompt.token, 'box': [1, 2, 10, 20]})))
    prompt.tick(); node.clients[1].sent[-1][1].complete = True; prompt.tick()
    old_token = prompt.token
    prompt.cancel()
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=2000000000))
    prompt.begin(); prompt.tick()
    assert not prompt.prompted and len(node.clients[3].sent) == 1
    node.clients[3].sent[-1][1].complete = True; prompt.tick()
    assert prompt.token != old_token and prompt.registered and prompt.prompted
    assert prompt.prompt_stamp == 2.0
    assert [len(client.sent) for client in node.clients] == [1, 1, 0, 1]
    node.tracker_gid = b'restarted'
    prompt.last_tracker_check -= 2.0
    prompt.tick()
    assert not prompt.prompted and prompt.cached_prompt is None


def test_continuous_reset_failure_never_uses_old_pose(monkeypatch):
    module = load_prompt(monkeypatch)
    node = Node()
    prompt = module.ManualPrompt(node, {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses',
                                        'foundationpose_observe_mode': 'continuous'})
    prompt.begin(); prompt.tick(); node.clients[0].sent[-1][1].complete = True; prompt.tick()
    prompt.on_box(SimpleNamespace(data=json.dumps({'token': prompt.token, 'box': [1, 2, 10, 20]})))
    prompt.tick(); node.clients[1].sent[-1][1].complete = True; prompt.tick()
    prompt.begin(); prompt.tick()
    pending = node.clients[3].sent[-1][1]
    pending.result = lambda: SimpleNamespace(success=False, message='reset failed')
    pending.complete = True; prompt.tick(); prompt.tick()
    assert not prompt.prompted and not prompt.registered and prompt.prompt_stamp is None
    assert len(node.clients[0].sent) == 1


@pytest.mark.parametrize('mode,reset_index', [('restart', 2), ('continuous', 3)])
def test_process_restart_reuses_matching_tracker_after_reset(monkeypatch, tmp_path, mode, reset_index):
    module = load_prompt(monkeypatch)
    cfg = {'object_id': 'paperbox', 'object_asset': 'box', 'pose_topic': '/pose_tracker/object_poses',
           'tuning_file': str(tmp_path / 'tuning.yaml'), 'foundationpose_observe_mode': mode}
    first = module.ManualPrompt(Node(), cfg)
    first.begin(); first.tick(); first.add.sent[-1][1].complete = True; first.tick()
    first.on_box(SimpleNamespace(data=json.dumps({'token': first.token, 'box': [1, 2, 10, 20]})))
    first.tick(); first.prompt.sent[-1][1].complete = True; first.tick()
    assert (tmp_path / '.manual_prompt_cache.json').exists()
    node = Node(); second = module.ManualPrompt(node, cfg)
    second.begin(); second.tick()
    assert len(node.clients[reset_index].sent) == 1 and not second.prompted
    assert not (tmp_path / '.manual_prompt_cache.json').exists()  # no reuse after a crash mid-reset
    node.clients[reset_index].sent[-1][1].complete = True; second.tick()
    if mode == 'restart':
        second.tick(); node.clients[0].sent[-1][1].complete = True; second.tick()
    assert second.prompted and second.prompt_stamp == 1.0
    assert (tmp_path / '.manual_prompt_cache.json').exists()
    assert not node.clients[1].sent


def test_process_restart_rejects_changed_tracker_and_failed_restored_reset(monkeypatch, tmp_path):
    module = load_prompt(monkeypatch)
    cfg = {'object_id': 'paperbox', 'pose_topic': '/pose_tracker/object_poses', 'tuning_file': str(tmp_path / 'tuning.yaml')}
    first = module.ManualPrompt(Node(), cfg)
    first.begin(); first.tick(); first.add.sent[-1][1].complete = True; first.tick()
    first.on_box(SimpleNamespace(data=json.dumps({'token': first.token, 'box': [1, 2, 10, 20]})))
    first.tick(); first.prompt.sent[-1][1].complete = True; first.tick()
    second = module.ManualPrompt(Node(), cfg)
    second.begin(); second.tick()
    pending = second.reset_track.sent[-1][1]
    pending.result = lambda: SimpleNamespace(success=False, message='missing reference')
    pending.complete = True; second.tick()
    assert not second.prompted and second.cached_prompt is None
    assert not (tmp_path / '.manual_prompt_cache.json').exists()
    first._store_cached_prompt()
    node = Node(); node.tracker_gid = b'new'
    third = module.ManualPrompt(node, cfg); third.begin(); third.tick()
    assert not third.prompted and not node.clients[2].sent and node.clients[0].sent
