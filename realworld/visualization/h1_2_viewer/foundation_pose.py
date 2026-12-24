"""Read-only FoundationPose visualization using image-time body feedback."""
from collections import deque
from pathlib import Path
import time

import numpy as np
import rerun as rr
import yaml

from h1_2_wbc.objects import load_object
from h1_2_wbc.configuration import load_real_grasp_tuning

from .attitude import matrix_quaternion
from .spatial_data import Pose, identifier


class FoundationPoseView:
    def __init__(self, dashboard, profile):
        self.dashboard, self.profile = dashboard, profile
        self.history = deque(maxlen=1000)
        self.last_valid = None
        self.visible = set()
        self.status = None
        from .object_meshes import ObjectMeshes
        self.meshes = ObjectMeshes(Path(__file__).resolve().parents[3])
        path = Path(__file__).resolve().parents[2] / 'grasp/config.yaml'
        cfg = yaml.safe_load(path.read_text())
        eye = cfg['hand_eye']
        self.object_id = cfg['object_id']
        self.camera_frame = eye['camera_frame']
        self.stamp_offset = float(cfg.get('camera_stamp_offset_sec', 0.))
        tuning_path = path.parent / cfg.get('tuning_file', 'tuning.yaml')
        self.sync_tolerance = float(load_real_grasp_tuning(cfg['grasp_program'], cfg['object_asset'], tuning_path)['sync_tolerance'])
        self.object_size = list(load_object(cfg['object_asset']).size_m)
        q = eye['quaternion_wxyz']
        hand_camera = Pose('right_base_link', eye['translation'], [q[1], q[2], q[3], q[0]]).matrix()
        # Exact right_hand_mount from the grasp controller's H1-2 model.
        wrist_hand = Pose('right_wrist_yaw_link', [.0415, 0., 0.],
                          [0., np.sqrt(.5), 0., np.sqrt(.5)]).matrix()
        self.wrist_camera = wrist_hand @ hand_camera

    def add_body(self, stamp, q):
        self.history.append((float(stamp), np.asarray(q, dtype=float).copy()))

    def receive_observe(self, msg):
        """Render the accepted planning pose; retain it when tracking or IK fails."""
        spatial = self.dashboard.spatial
        if spatial is None:
            return
        name = 'observe_' + self.object_id
        if not msg.poses:
            spatial.clear_object(name)
            rr.log('panels/observe_pose', rr.TextDocument('等待 observe 接受物体位姿。'))
            return
        if msg.header.frame_id != 'pelvis' or len(msg.poses) != 1:
            raise ValueError('Observe pose must contain one pelvis-relative object pose')
        p = msg.poses[0]
        pose = Pose('pelvis', [p.position.x, p.position.y, p.position.z],
                    [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w])
        spatial.object_pose(name, pose, size=self.object_size)
        rr.log('panels/observe_pose', rr.TextDocument(
            '# Observe：抓取采用的物体位姿\n\n'
            f'骨盆系位置 (m): `{np.array2string(np.asarray(pose.position), precision=4)}`\n\n'
            f'四元数 (xyzw): `{np.array2string(np.asarray(pose.quaternion_xyzw), precision=5)}`\n\n'
            '显示任务接受的规划位姿；新任务开始时清除。', media_type='text/markdown'))

    def show_status(self, message):
        if message != self.status:
            rr.log('panels/foundation_pose', rr.TextDocument(message, media_type='text/markdown'))
            self.status = message

    def clear(self, reason):
        if self.dashboard.spatial is not None:
            for object_id in self.visible:
                self.dashboard.spatial.clear_object('foundation_' + object_id)
        self.visible.clear()
        self.show_status('# FoundationPose\n\n' + reason)

    def receive(self, msg, history=None):
        ids = [obj.id for obj in msg.objects]
        matches = [obj for obj in msg.objects if ids.count(obj.id) == 1 and obj.state == 'tracking'
                   and obj.trust == obj.TRUST_OK and not obj.held_frames]
        if not matches:
            self.clear('等待可信的目标跟踪结果。')
            return
        camera_frame = msg.header.frame_id
        if camera_frame not in (self.camera_frame, 'head_color_optical_frame'):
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
        kin = self.dashboard.spatial.kinematics
        values = dict(zip((j.name for j in self.profile.joints), q))
        root_foot = kin.tip_matrix(values, 'right_ankle_roll_link', require_complete=True)
        if camera_frame == 'head_color_optical_frame':
            root_camera = kin.tip_matrix(values, 'camera_link', require_complete=True)
            # Factory TF for the head RealSense 337122072003, composed with optical axes.
            camera_color = Pose('camera_link', [-0.00020862884412053972, 0.01491854153573513,
                                               0.000011042822734452784],
                                [0.0006597930332645771, -0.00026204861933365464,
                                 0.004543691873550415, 0.99998939037323]).matrix()
            camera_optical = camera_color @ Pose('head_color_frame', [0., 0., 0.], [-.5, .5, -.5, .5]).matrix()
            root_camera = root_camera @ camera_optical
        else:
            root_wrist = kin.tip_matrix(values, 'right_wrist_yaw_link', require_complete=True)
            root_camera = root_wrist @ self.wrist_camera
        current, lines, mesh_warnings = set(), [], []
        for obj in matches:
            try:
                object_id = identifier(obj.id)
                p = obj.pose.pose
                camera_object = Pose(camera_frame, [p.position.x, p.position.y, p.position.z],
                                     [p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w]).matrix()
                root_object = root_camera @ camera_object
                foot_object = np.linalg.inv(root_foot) @ root_object
                pose = Pose(self.dashboard.spatial.robot_frame, root_object[:3, 3],
                            matrix_quaternion(root_object[:3, :3]))
                self.dashboard.spatial.object_pose('foundation_' + object_id, pose)
                try:
                    vertices, faces = self.meshes.get(object_id)
                    if self.dashboard.due('foundation_mesh_' + object_id, 5.0):
                        xyz = vertices @ root_object[:3, :3].T + root_object[:3, 3]
                        self.dashboard.spatial.log('robot/spatial/objects/foundation_' + object_id + '/mesh',
                            self.dashboard.spatial.robot_frame,
                            rr.Mesh3D(vertex_positions=xyz, triangle_indices=faces, albedo_factor=[0.95, 0.55, 0.15, 0.75]))
                except (ValueError, OSError, ImportError, KeyError) as error:
                    mesh_warnings.append(f'{object_id} 模型不可用: {error}')
                current.add(object_id)
                foot_q = matrix_quaternion(foot_object[:3, :3])
                lines.append(f'目标：`{object_id}` · tracking · TRUST_OK\n\n'
                             f'右脚系位置 (m): `{np.array2string(foot_object[:3, 3], precision=4)}`\n\n'
                             f'右脚系四元数 (xyzw): `{np.array2string(np.asarray(foot_q), precision=5)}`')
            except (ValueError, TypeError):
                continue
        for object_id in self.visible - current:
            self.dashboard.spatial.clear_object('foundation_' + object_id)
        self.visible = current
        if not current:
            self.show_status('# FoundationPose\n\n没有有效的可信目标位姿。')
            return
        self.last_valid = time.monotonic()
        self.show_status(f'# FoundationPose\n\n' + '\n\n'.join(lines + mesh_warnings) + '\n\n' +
                         f'相机坐标系：`{camera_frame}`\n\n'
                         f'图像与关节匹配误差: `{(body_stamp - stamp)*1000:.1f} ms`')

    def expire(self):
        if self.visible and time.monotonic() - self.last_valid > self.profile.settings['foundation_pose']['stale_after']:
            self.clear('目标数据已停止更新。')
