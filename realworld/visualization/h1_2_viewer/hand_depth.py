"""On-demand wrist RGB-D clouds; each camera has independent calibration/pairing."""
from pathlib import Path
from functools import lru_cache
import numpy as np
import yaml

from .head_camera_ros import decode_depth, decode_rgb
from .rgbd import RgbdPairer
from .spatial_data import Pose


class HandDepthSubscriptions:
    def __init__(self, node, choices, qos):
        self.node, self.choices, self.qos = node, choices, qos
        self.active = {}

    def dependencies(self, wanted):
        return {side + '_rgb' for side in ('left', 'right')
                if side + '_depth' in wanted and self.colorized(side)}

    def colorized(self, side):
        depth = self.choices.get(side + '_depth')
        return bool(depth and 'aligned_depth_to_color' in depth[1]
                    and side + '_rgb' in self.choices)

    def enable(self, side):
        if side in self.active:
            return
        from sensor_msgs.msg import CameraInfo
        record = dict(pairer=RgbdPairer() if self.colorized(side) else None,
                      info=None, pair=None, subscription=None)
        self.active[side] = record
        with self.node.data_lock:
            self.node.pending['depth_cloud_waiting_' + side] = '等待相机内参及同时间戳的 RGB-D 图像。'
        def receive_info(msg):
            with self.node.data_lock:
                if self.active.get(side) is record:
                    record['info'] = msg
                    self._queue(side, record)
        topic = self.choices[side + '_depth'][1].rsplit('/', 1)[0] + '/camera_info'
        record['subscription'] = self.node.create_subscription(CameraInfo, topic, receive_info, self.qos)

    def receive(self, key, msg):
        side, _, kind = key.partition('_')
        record = self.active.get(side)
        if record is None or kind not in ('rgb', 'depth'):
            return
        with self.node.data_lock:
            if record['pairer'] is not None:
                pair = record['pairer'].add(kind, msg)
                if pair is not None:
                    record['pair'] = pair
            elif kind == 'depth':
                record['pair'] = (msg, None)
            self._queue(side, record)

    def _queue(self, side, record):
        if record['info'] is not None and record['pair'] is not None:
            self.node.pending.pop('depth_cloud_waiting_' + side, None)
            self.node.pending['depth_cloud_' + side] = (*record['pair'], record['info'])
            record['pair'] = None

    def disable(self, side):
        with self.node.data_lock:
            record = self.active.pop(side, None)
            self.node.pending.pop('depth_cloud_' + side, None)
            self.node.pending.pop('depth_cloud_waiting_' + side, None)
            self.node.pending['depth_cloud_closed_' + side] = True
        if record is not None and record['subscription'] is not None:
            self.node.destroy_subscription(record['subscription'])


@lru_cache(maxsize=1)
def wrist_calibration():
    cfg = yaml.safe_load((Path(__file__).resolve().parents[2] / 'grasp/config.yaml').read_text())
    eye = cfg['hand_eye']
    q = eye['quaternion_wxyz']
    return eye['camera_frame'], eye['reference_body'], Pose(
        eye['reference_body'], eye['translation'], [q[1], q[2], q[3], q[0]]).matrix()


def render_cloud(dashboard, profile, side, sample):
    depth, rgb, info = sample
    if depth.header.frame_id != info.header.frame_id or (depth.width, depth.height) != (info.width, info.height):
        raise ValueError(f'{side}: depth and CameraInfo frame/resolution differ')
    if any(abs(x) > 1e-9 for x in info.d):
        raise ValueError(f'{side}: rectified depth and zero-distortion CameraInfo required')
    cfg = profile.settings['head_camera']
    key = side + '_depth_cloud'
    if not dashboard.due(key, cfg['depth_hz']):
        return
    from .sensors import depth_points
    points, colors = depth_points(decode_depth(depth), np.asarray(info.k).reshape(3, 3),
                                 decode_rgb(rgb) if rgb is not None else None,
                                 cfg['stride'], cfg['max_depth'])
    frame = depth.header.frame_id
    # Use the same real hand-eye as grasping; do not invent a wrist camera TF
    # or override the driver's internal optical transforms.
    if side == 'right':
        optical, reference, transform = wrist_calibration()
        if frame == optical:
            points = points @ transform[:3, :3].T + transform[:3, 3]
            frame = reference
    if dashboard.spatial is None or dashboard.sensors is None:
        raise ValueError('Robot spatial model is unavailable')
    # Validate the full chain before adding the cloud. Left wrist mounting TF
    # must be supplied explicitly; a mirrored right calibration is not valid.
    try:
        dashboard.spatial.graph.lookup(dashboard.spatial.robot_frame, dashboard.spatial.resolve(frame))
    except ValueError as error:
        raise ValueError(f'{side} 相机缺少到机器人的有效 TF／安装标定：{error}') from error
    dashboard.timestamp()
    dashboard.sensors.cloud(side + '_depth', points, frame, colors)
    dashboard.errors.pop(key, None)


def clear_cloud(dashboard, side):
    import rerun as rr
    key = side + '_depth'
    if dashboard.sensors is not None:
        dashboard.sensors.latest.pop(key, None)
        dashboard.sensors.dirty.discard(key)
    dashboard.errors.pop(side + '_depth_cloud', None)
    rr.log('robot/sensors/' + key, rr.Clear(recursive=True))
