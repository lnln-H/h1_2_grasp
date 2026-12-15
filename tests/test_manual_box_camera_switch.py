"""The box window follows the active request and discards old camera images."""
import importlib.util
import json
import sys
from pathlib import Path
from types import SimpleNamespace


def test_request_switches_camera_and_discards_old_image(monkeypatch):
    rclpy = SimpleNamespace()
    modules = {
        'rclpy': rclpy, 'rclpy.node': SimpleNamespace(Node=object),
        'rclpy.qos': SimpleNamespace(qos_profile_sensor_data=object()),
        'sensor_msgs': SimpleNamespace(), 'sensor_msgs.msg': SimpleNamespace(Image=object),
        'std_msgs': SimpleNamespace(), 'std_msgs.msg': SimpleNamespace(String=object),
        'pose_tracker_ros': SimpleNamespace(),
        'pose_tracker_ros.images': SimpleNamespace(to_rgb=lambda msg: msg.data),
    }
    for name, module in modules.items():
        monkeypatch.setitem(sys.modules, name, module)
    path = Path(__file__).resolve().parents[1] / 'realworld/grasp/manual_box_window.py'
    spec = importlib.util.spec_from_file_location('manual_box_test', path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    window = mod.ManualBoxPrompt.__new__(mod.ManualBoxPrompt)
    window.image_topic = '/camera/right/color/image_raw'
    window.subscription = 'old'
    window.rgb = 'old image'
    window.image_received_at = 12
    window.photo = 'old photo'
    window.anchor = (1, 2)
    window.selected = [1, 2, 3, 4]
    window.request_token = 'old'
    window.registered = True
    window.image_item = 1
    window.rectangle = 2
    window.canvas = SimpleNamespace(itemconfigure=lambda *a, **kw: None)
    window.root = SimpleNamespace(title=lambda text: None)
    window.status = SimpleNamespace(set=lambda text: None)
    destroyed, subscriptions = [], []
    window.destroy_subscription = destroyed.append
    window.create_subscription = lambda typ, topic, callback, qos: subscriptions.append((topic, callback)) or 'new'
    head = '/camera/head/color/image_raw'
    window.on_request(SimpleNamespace(data=json.dumps({'token': 'new', 'ready': True, 'image_topic': head})))
    assert destroyed == ['old'] and subscriptions[0][0] == head
    assert window.rgb is None and window.image_received_at is None and window.selected is None
    assert window.image_topic == head and window.registered
    window.on_image(SimpleNamespace(data='stale'), '/camera/right/color/image_raw')
    assert window.rgb is None
    subscriptions[0][1](SimpleNamespace(data='head image'))
    assert window.rgb == 'head image'
