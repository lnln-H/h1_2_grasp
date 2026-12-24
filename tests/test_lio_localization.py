"""Offline fixtures matching PCL binary XYZI and the upstream registered clouds."""
import numpy as np
from scipy.spatial.transform import Rotation

from realworld.localization.registration import MapMatcher, alignment, transform


def save_pcd(path, points):
    with path.open('wb') as out:
        out.write(('VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
                   f'COUNT 1 1 1 1\nWIDTH {len(points)}\nHEIGHT 1\nPOINTS {len(points)}\n'
                   'DATA binary\n').encode())
        np.column_stack([points, np.ones(len(points))]).astype('<f4').tofile(out)


def room():
    rng = np.random.default_rng(42)
    walls = []
    for x, y, dx, dy, height in [(0, 0, 10, 0, 3), (0, 0, 0, 8, 3), (10, 0, 0, 8, 3),
                                 (0, 8, 10, 0, 3), (2, 1, 0, 3, 1), (6, 2, 3, 0, 2),
                                 (4, 6, 1, 0, 1.5), (8, 5, 0, 2, 2.8)]:
        t, z = rng.random((2, 1600))
        walls.append(np.column_stack([x + dx*t, y + dy*t, z*height - 1.5]))
    return np.vstack(walls)


def test_automatic_alignment_and_drift_correction(tmp_path):
    cloud = room()
    route = np.array([[x, y, 0] for x in range(1, 10) for y in range(1, 8)])
    save_pcd(tmp_path / 'GlobalMap.pcd', cloud)
    save_pcd(tmp_path / 'trajectory.pcd', route)
    matcher = MapMatcher.load(tmp_path)
    center = np.array([1., -.8, .1])
    goal = np.array([3.27, 4.36, .05])
    expected = alignment(center, goal, np.deg2rad(137))
    rng = np.random.default_rng(123)
    scan = transform(cloud[::4], np.linalg.inv(expected))
    scan += rng.normal(0, .015, scan.shape)
    found = matcher.match(scan, center)
    assert found is not None
    np.testing.assert_allclose(transform(center, found), goal, atol=.05)
    np.testing.assert_allclose(found[:3, :3], expected[:3, :3], atol=.02)
    found[:3, 3] += [.08, -.06, .04]
    corrected = matcher.match(scan, center, found)
    np.testing.assert_allclose(transform(center, corrected), goal, atol=.05)


def test_repeated_rooms_and_no_overlap():
    cloud = room()
    center = np.array([4., 4., 0.])
    shift = np.array([40., 0., 0.])
    matcher = MapMatcher(np.vstack([cloud, cloud + shift]), np.array([center, center + shift]))
    assert matcher.match(cloud, center) is None
    assert matcher.match(cloud + 100., center, np.eye(4)) is None


def test_ros_pose_preserves_sensor_tilt():
    from realworld.localization.node import as_tf, matrix
    from builtin_interfaces.msg import Time
    from geometry_msgs.msg import Pose
    pose = Pose()
    pose.position.x = 2.
    q = pose.orientation
    q.x, q.y, q.z, q.w = Rotation.from_euler('xyz', [3.14, .24, -.5]).as_quat().tolist()
    stamp = Time(sec=5)
    msg = as_tf(matrix(pose), 'odom', 'h1_lio_sensor', stamp)
    assert msg.header.stamp == stamp and msg.transform.translation.x == 2.
    assert np.isclose(msg.transform.rotation.x, q.x)


def test_synchronized_lio_inputs_publish_map_pose(tmp_path, monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock
    from realworld.localization import node
    from sensor_msgs.msg import PointField

    # Run the actual synchronizer and worker without opening DDS or starting drivers.
    save_pcd(tmp_path / 'GlobalMap.pcd', room())
    save_pcd(tmp_path / 'trajectory.pcd', np.array([[4., 4., 0.]]))
    subscriptions = {}
    monkeypatch.setattr(node.Node, '__init__', lambda *a: None)
    monkeypatch.setattr(node.Node, 'declare_parameter', lambda *a: SimpleNamespace(value=tmp_path))
    monkeypatch.setattr(node.Node, 'get_logger', Mock())
    monkeypatch.setattr(node.Node, 'get_clock', lambda self: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=500_000_000)))
    monkeypatch.setattr(node.Node, 'create_subscription',
                        lambda self, **kw: subscriptions.update({kw['topic']: kw['callback']}))
    monkeypatch.setattr(node.Node, 'create_publisher', Mock())
    monkeypatch.setattr(node, 'TransformBroadcaster', Mock())
    localizer = node.Localization()
    points = (room()[::4] - [4., 4., 0.]).astype('<f4')
    cloud = node.PointCloud2(height=1, width=len(points), point_step=12, row_step=points.nbytes,
                             data=points.tobytes(), fields=[
                                 PointField(name=k, offset=4*i, datatype=7, count=1)
                                 for i, k in enumerate('xyz')])
    odom = node.Odometry()
    odom.pose.pose.orientation.w = 1.
    try:
        for i in range(6):
            cloud.header.stamp.nanosec = odom.header.stamp.nanosec = i * 100_000_000
            subscriptions['/lio_sam/mapping/cloud_registered'](cloud)
            localizer.output.publish.assert_not_called()
            subscriptions['/lio_sam/mapping/odometry'](odom)
            if i == 4:
                localizer.job.result(timeout=5)
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'odom_imu'
        localizer.on_fused_odom(odom)
        msg, = localizer.output.publish.call_args.args
        assert (msg.header.frame_id, msg.child_frame_id) == ('map', 'h1_lio_sensor')
        assert msg.header.stamp == odom.header.stamp
        p = msg.pose.pose.position
        np.testing.assert_allclose([p.x, p.y, p.z], [4, 4, 0], atol=.05)
        chain, = localizer.tf.sendTransform.call_args.args
        assert [(tf.header.frame_id, tf.child_frame_id) for tf in chain] == [
            ('map', 'odom'), ('odom', 'h1_lio_sensor')]
    finally:
        localizer.worker.shutdown()


def test_fused_output_stops_when_alignment_or_scan_stale(monkeypatch):
    from types import SimpleNamespace
    from unittest.mock import Mock, patch
    from realworld.localization import node

    localizer = node.Localization.__new__(node.Localization)
    localizer.correction = np.eye(4)
    localizer.correction_stamp = 10.
    localizer.correction_at = 100.
    localizer.last_sync_at = 100.
    localizer.last_publish_at = -np.inf
    localizer.output = Mock()
    localizer.tf = Mock()
    monkeypatch.setattr(node.Node, 'get_clock', lambda self: SimpleNamespace(
        now=lambda: SimpleNamespace(nanoseconds=10_100_000_000)))
    odom = node.Odometry()
    odom.header.frame_id, odom.child_frame_id = 'odom', 'odom_imu'
    odom.header.stamp.sec, odom.header.stamp.nanosec = 10, 100_000_000
    odom.pose.pose.orientation.w = 1.
    with patch.object(node.time, 'monotonic', return_value=100.1):
        localizer.on_fused_odom(odom)
    assert localizer.output.publish.call_count == 1
    with patch.object(node.time, 'monotonic', return_value=101.):
        localizer.on_fused_odom(odom)
    assert localizer.output.publish.call_count == 1
