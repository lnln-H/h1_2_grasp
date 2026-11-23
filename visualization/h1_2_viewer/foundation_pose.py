"""Read-only FoundationPose visualization using image-time body feedback."""
from collections import deque
from pathlib import Path
import time

import numpy as np
import rerun as rr
import yaml

from .attitude import matrix_quaternion
from .spatial_data import Pose


class FoundationPoseView:
    def __init__(self, dashboard, profile):
        self.dashboard, self.profile = dashboard, profile
        self.history = deque(maxlen=1000)
        self.last_valid = None
        self.visible = False
        self.status = None
        path = Path(__file__).resolve().parents[2] / 'deployment/grasp/config.yaml'
        cfg = yaml.safe_load(path.read_text())
        eye = cfg['hand_eye']
        self.object_id = cfg['object_id']
        self.camera_frame = eye['camera_frame']
        self.stamp_offset = float(cfg.get('camera_stamp_offset_sec', 0.))
        self.sync_tolerance = float(cfg['sync_tolerance'])
        self.object_size = cfg['object_size_m']
        q = eye['quaternion_wxyz']
        hand_camera = Pose('right_base_link', eye['translation'], [q[1], q[2], q[3], q[0]]).matrix()
        # Exact right_hand_mount from the grasp controller's H1-2 model.
        wrist_hand = Pose('right_wrist_yaw_link', [.0415, 0., 0.],
                          [0., np.sqrt(.5), 0., np.sqrt(.5)]).matrix()
        self.wrist_camera = wrist_hand @ hand_camera

    def add_body(self, stamp, q):
        self.history.append((float(stamp), np.asarray(q, dtype=float).copy()))

    def show_status(self, message):
        if message != self.status:
            rr.log('panels/foundation_pose', rr.TextDocument(message, media_type='text/markdown'))
            self.status = message

    def clear(self, reason):
        if self.visible and self.dashboard.spatial is not None:
            self.dashboard.spatial.clear_object('foundation_' + self.object_id)
        self.visible = False
        self.show_status('# FoundationPose\n\n' + reason)

    def receive(self, msg, history=None):
        matches = [obj for obj in msg.objects if obj.id == self.object_id]
        if len(matches) != 1 or matches[0].state != 'tracking' or matches[0].trust != matches[0].TRUST_OK or matches[0].held_frames:
            self.clear('等待可信的目标跟踪结果。')
            return
        if msg.header.frame_id != self.camera_frame:
            self.clear(f'相机坐标系不匹配：{msg.header.frame_id}')
            return
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9 + self.stamp_offset
        history = self.history if history is None else history
        if not history:
            self.clear('等待机器人关节反馈。')
            return
        body_stamp, q = min(history, key=lambda item: abs(item[0] - stamp))
        if abs(body_stamp - stamp) > self.sync_tolerance:
            self.clear('没有与图像时间匹配的关节反馈。')
            return
        if self.dashboard.spatial is None:
            self.clear('三维机器人模型不可用。')
            return
        p = matches[0].pose.pose
        camera_object = Pose(self.camera_frame, [p.position.x, p.position.y, p.position.z],
                             [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]).matrix()
        kin = self.dashboard.spatial.kinematics
        values = dict(zip((j.name for j in self.profile.joints), q))
        root_wrist = kin.tip_matrix(values, 'right_wrist_yaw_link', require_complete=True)
        root_foot = kin.tip_matrix(values, 'right_ankle_roll_link', require_complete=True)
        root_object = root_wrist @ self.wrist_camera @ camera_object
        foot_object = np.linalg.inv(root_foot) @ root_object
        pose = Pose(self.dashboard.spatial.robot_frame, root_object[:3, 3],
                    matrix_quaternion(root_object[:3, :3]))
        self.dashboard.spatial.object_pose('foundation_' + self.object_id, pose, size=self.object_size)
        self.visible = True
        self.last_valid = time.monotonic()
        foot_q = matrix_quaternion(foot_object[:3, :3])
        self.show_status(f'# FoundationPose\n\n目标：`{self.object_id}` · tracking · TRUST_OK\n\n'
                         f'右脚系位置 (m): `{np.array2string(foot_object[:3, 3], precision=4)}`\n\n'
                         f'右脚系四元数 (xyzw): `{np.array2string(np.asarray(foot_q), precision=5)}`\n\n'
                         f'图像与关节匹配误差: `{(body_stamp - stamp)*1000:.1f} ms`')

    def expire(self):
        if self.visible and time.monotonic() - self.last_valid > self.profile.settings['foundation_pose']['stale_after']:
            self.clear('目标数据已停止更新。')
