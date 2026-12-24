from types import SimpleNamespace
from unittest.mock import patch

from realworld.localization.navigation_web import Viewer


def test_viewer_keeps_old_pose_and_reports_its_age():
    viewer = Viewer.__new__(Viewer)
    viewer.node = SimpleNamespace(get_clock=lambda: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=102_000_000_000)))
    position = SimpleNamespace(x=1., y=2.)
    orientation = SimpleNamespace(x=0., y=0., z=0., w=1.)
    msg = SimpleNamespace(header=SimpleNamespace(frame_id='map', stamp=SimpleNamespace(sec=100, nanosec=0)),
                          pose=SimpleNamespace(pose=SimpleNamespace(position=position, orientation=orientation)))
    with patch('realworld.localization.navigation_web.time.monotonic', return_value=50.):
        viewer.on_pose(msg)
    assert viewer.pose == [1., 2., 0.]
    assert viewer.pose_at == 48.
