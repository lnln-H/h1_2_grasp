import sys
from pathlib import Path
from threading import Lock
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'realworld' / 'visualization'))

from h1_2_viewer.image_gallery import ImageSubscriptions


class Node:
    def __init__(self):
        self.data_lock = Lock()
        self.pending = {}
        self.active = {}

    def create_subscription(self, kind, topic, callback, qos):
        sub = SimpleNamespace(topic=topic, callback=callback)
        self.active[topic] = sub
        return sub

    def destroy_subscription(self, sub):
        self.active.pop(sub.topic)


def test_sensor_selection_shares_and_releases_subscriptions():
    node = Node()
    choices = {'head_rgb': ('rgb', '/rgb', 'rgb'),
               'head_depth': ('depth', '/depth', 'depth'),
               'lidar': ('lidar', '/lidar', 'lidar')}
    manager = ImageSubscriptions(node, choices, image_type=object, qos=object(),
                                 head_info_topic='/info', head_colorize_depth=True)
    assert node.active == {}
    manager.update('a', ['head_depth', 'lidar'])
    assert set(node.active) == {'/rgb', '/depth', '/info', '/lidar'}
    old_lidar = node.active['/lidar'].callback
    old_lidar('sample')
    assert node.pending['lidar'] == 'sample'
    manager.update('b', ['lidar'])
    manager.update('a', [])
    assert set(node.active) == {'/lidar'}
    manager.update('b', [])
    assert node.active == {}
    assert 'lidar' not in node.pending
    assert node.pending['gallery_lidar_closed']
    old_lidar('late sample')
    assert 'lidar' not in node.pending
    manager.close()
