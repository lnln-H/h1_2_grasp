import importlib.util
import json
from pathlib import Path
import sys
from types import SimpleNamespace as NS


def load(monkeypatch):
    class Request: pass
    modules = {'rclpy': NS(), 'rclpy.node': NS(Node=object),
               'rclpy.qos': NS(qos_profile_sensor_data=object()),
               'sensor_msgs': NS(), 'sensor_msgs.msg': NS(Image=object),
               'std_msgs': NS(), 'std_msgs.msg': NS(String=type('String', (), {})),
               'pose_tracker_msgs': NS(),
               'pose_tracker_msgs.srv': NS(AddObject=NS(Request=Request), Prompt=NS(Request=Request))}
    for name, module in modules.items(): monkeypatch.setitem(sys.modules, name, module)
    path = Path(__file__).resolve().parents[1] / 'realworld/grasp/fp_box_coordinator.py'
    spec = importlib.util.spec_from_file_location('fp_box_coordinator_test', path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


class Future:
    complete = False
    def done(self): return self.complete
    def result(self): return NS(success=True, message='ok')


class Client:
    def __init__(self): self.requests = []
    def service_is_ready(self): return True
    def call_async(self, req):
        future = Future(); self.requests.append((req, future)); return future


def coordinator(mod, tmp_path):
    c = mod.BoxCoordinator.__new__(mod.BoxCoordinator)
    c.camera = 'head'; c.image_topic = '/camera/head/color/image_raw'; c.cache_dir = tmp_path
    c.token = c.object_id = None; c.generation = 0; c.last_request = 0.
    c.image_size = None; c.image_received = 0.; c.registered = c.prompted = False
    c.prompt_stamp = None; c.box = None; c.cache_attempted = False; c.inflight = None; c.retry_at = 0.
    c.add = Client(); c.prompt = Client(); c.publish = lambda: None
    c.get_clock = lambda: NS(now=lambda: NS(nanoseconds=2_000_000_000))
    c.get_logger = lambda: NS(warning=lambda message: None)
    return c


def message(**data): return NS(data=json.dumps(data))


def test_pc5_box_saved_reused_and_replaced(monkeypatch, tmp_path):
    mod = load(monkeypatch); monkeypatch.setattr(mod.time, 'monotonic', lambda: 10.)
    c = coordinator(mod, tmp_path)
    request = dict(token='a', object_id='block', image_topic=c.image_topic)
    c.on_request(message(**request)); c.on_image(NS(width=640, height=480)); c.tick()
    assert c.add.requests[0][0].id == 'block'
    c.add.requests[-1][1].complete = True; c.tick(); c.tick()
    assert not c.prompt.requests
    c.on_box(message(token='a', image_topic=c.image_topic, image_size=[640, 480], box=[1, 2, 20, 30]))
    c.tick(); c.prompt.requests[-1][1].complete = True; c.tick()
    assert c.prompted and c.read_box() == [1, 2, 20, 30]
    # New coordinator process can reuse the successful box on a fresh frame.
    d = coordinator(mod, tmp_path); d.on_request(message(**{**request, 'token': 'b'}))
    d.on_image(NS(width=640, height=480)); d.tick(); d.add.requests[-1][1].complete = True; d.tick(); d.tick()
    assert d.prompt.requests[-1][0].box == [1., 2., 20., 30.]
    d.prompt.requests[-1][1].complete = True; d.tick()
    d.on_box(message(token='b', image_topic=d.image_topic, image_size=[640, 480], box=[4, 5, 40, 50]))
    assert not d.prompted
    d.tick(); d.prompt.requests[-1][1].complete = True; d.tick()
    assert d.read_box() == [4, 5, 40, 50]
    d.image_size = (1280, 720)
    assert d.read_box() is None


def test_old_requests_and_callbacks_cannot_confirm_new_generation(monkeypatch, tmp_path):
    mod = load(monkeypatch); monkeypatch.setattr(mod.time, 'monotonic', lambda: 10.)
    c = coordinator(mod, tmp_path); topic = c.image_topic
    c.on_request(message(token='old', object_id='block', image_topic=topic)); c.tick()
    c.on_request(message(token='new', object_id='block', image_topic=topic))
    c.add.requests[-1][1].complete = True; c.tick()
    assert not c.registered and not c.prompted
    c.tick(); assert len(c.add.requests) == 2
    c.add.requests[-1][1].complete = True; c.tick(); c.on_image(NS(width=640, height=480))
    c.on_box(message(token='old', image_topic=topic, image_size=[640, 480], box=[1, 2, 20, 30]))
    c.tick(); assert not c.prompt.requests


def test_control_request_waits_until_observation_ready_and_status_is_current(monkeypatch):
    load(monkeypatch)
    path = Path(__file__).resolve().parents[1] / 'realworld/grasp/remote_prompt.py'
    spec = importlib.util.spec_from_file_location('remote_prompt_test', path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    now = [10.]; monkeypatch.setattr(mod.time, 'monotonic', lambda: now[0])
    messages, invalidations = [], []
    node = NS(create_publisher=lambda *a: NS(publish=lambda m: messages.append(json.loads(m.data))),
              create_subscription=lambda *a: None)
    cfg = {'object_id': 'block', 'auto_prompt_image_topic': '/camera/head/color/image_raw'}
    remote = mod.RemotePrompt(node, cfg, lambda: invalidations.append(True))
    remote.begin()
    assert messages[-1]['token'] is None
    remote.tick(); assert messages[-1]['token'] == remote.token
    status = dict(token=remote.token, object_id='block', image_topic=cfg['auto_prompt_image_topic'],
                  ready=True, prompted=True, prompt_stamp=12., status='ok')
    remote.on_status(message(**{**status, 'token': 'old'})); assert not remote.prompted
    remote.on_status(message(**status)); assert remote.prompted and remote.prompt_stamp == 12.
    now[0] += 2.; remote.tick()
    assert not remote.prompted and invalidations == [True]
