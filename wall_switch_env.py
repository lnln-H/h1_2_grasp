"""H1_2 墙面开关场景。

这个文件只负责 Newton 场景：机器人站在墙前，墙上固定一个简化的电灯开关。
开关目前用盒体几何表示，后续可以在此基础上增加转轴、接触和拨动关节。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

import numpy as np
import warp as wp

import newton
from newton import JointTargetMode


PROJECT_DIR = Path(__file__).resolve().parent
# 开关场景必须和抓取场景使用同一套 FTP 灵巧手 MJCF；旧的
# assets/h1_2/h1_2.xml 不包含 FTP 手的掌心刚体和手指关节，
# 会导致 IK/控制器查找刚体失败或场景加载成旧手模型。
H12_MJCF_PATH = PROJECT_DIR / "assets" / "h1_2_ftp" / "h1_2_robot.xml"
H12_NEWTON_MJCF_PATH = PROJECT_DIR / "assets" / "h1_2_ftp" / "scene_h1_2_with_FTP_hand.xml"
SWITCH_ASSET_PATH = PROJECT_DIR / "assets" / "switch" / "wall_switch.xml"


@dataclass(frozen=True)
class WallSwitchSceneConfig:
    """墙面和开关的世界坐标参数，单位为米。"""

    robot_position: tuple[float, float, float] = (-0.55, 0.0, 1.005)
    wall_center: tuple[float, float, float] = (0.42, 0.0, 1.45)
    wall_size: tuple[float, float, float] = (0.08, 1.60, 1.55)

    switch_position: tuple[float, float, float] = (0.365, -0.20, 1.20)
    switch_plate_size: tuple[float, float, float] = (0.035, 0.16, 0.23)
    # 翘板开关绕 Y 轴转动：两个角度分别表示下端按下和上端按下。
    # 黑色翘板嵌入白色凹槽，只保留少量前后方向的凸出。
    switch_toggle_size: tuple[float, float, float] = (0.04, 0.105, 0.17)
    switch_angle_off: float = -0.22
    switch_angle_on: float = 0.22
    initial_switch_on: bool = False


def _pose(x: float, y: float, z: float) -> wp.transform:
    return wp.transform(p=wp.vec3(x, y, z), q=wp.quat_identity())


class H12WallSwitchEnv:
    """Newton 中的 H1_2、墙面和简化开关。"""

    def __init__(
        self,
        viewer,
        controlled_joint_names: Sequence[str],
        *,
        config: WallSwitchSceneConfig | None = None,
        enable_contacts: bool = False,
        sim_substeps: int = 8,
    ) -> None:
        if sim_substeps < 1:
            raise ValueError("sim_substeps 必须至少为 1")
        if not H12_NEWTON_MJCF_PATH.is_file():
            raise FileNotFoundError(f"找不到 H1_2 Newton 兼容 MJCF：{H12_NEWTON_MJCF_PATH}")

        self.viewer = viewer
        self.config = config or WallSwitchSceneConfig()
        self.enable_contacts = enable_contacts
        self.fps = 50
        self.frame_dt = 1.0 / self.fps
        self.sim_substeps = sim_substeps
        self.sim_dt = self.frame_dt / self.sim_substeps
        self.sim_time = 0.0

        builder = newton.ModelBuilder()
        newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
        builder.default_shape_cfg.ke = 2.0e3
        builder.default_shape_cfg.kd = 1.0e2
        builder.default_shape_cfg.kf = 1.0e3
        builder.default_shape_cfg.mu = 0.8

        # 固定基座只用于先验证手臂到达；后续接入站立控制器时再改成浮动基座。
        # Newton 和 MuJoCo IK 共用同一个 MJCF，只需维护一套机器人模型。
        builder.add_mjcf(
            str(H12_NEWTON_MJCF_PATH),
            xform=_pose(*self.config.robot_position),
            floating=False,
            override_root_xform=True,
            enable_self_collisions=False,
            collapse_fixed_joints=True,
            parse_visuals_as_colliders=False,
        )

        controlled = set(controlled_joint_names)
        for dof, label in enumerate(builder.joint_label):
            joint_name = label.split("/")[-1]
            if joint_name in controlled:
                builder.joint_target_ke[dof] = 0.0
                builder.joint_target_kd[dof] = 0.0
                builder.joint_target_mode[dof] = int(JointTargetMode.EFFORT)
            else:
                is_finger = joint_name.startswith(("L_", "R_", "left_", "right_")) and any(
                    finger in joint_name for finger in ("thumb_", "index_", "middle_", "ring_", "little_")
                )
                builder.joint_target_ke[dof] = 10.0 if is_finger else 60.0
                builder.joint_target_kd[dof] = 1.0 if is_finger else 5.0
                builder.joint_target_mode[dof] = int(JointTargetMode.POSITION)

        self.switch_joint = self._add_wall_and_switch(builder)
        # 将按钮滑动关节登记为独立单关节 articulation，避免 SolverMuJoCo 将其当作无关节根节点。
        builder.add_articulation([self.switch_joint])
        builder.add_ground_plane()

        self.model = builder.finalize()
        self.state_0 = self.model.state()
        self.state_1 = self.model.state()
        self.control = self.model.control()
        # 翘板按钮只有一个转动 q 坐标，后续可通过 set_switch_state() 切换开/关。
        self.switch_q_index = int(self.model.joint_q_start.numpy()[self.switch_joint])
        self.switch_is_on = self.config.initial_switch_on
        self._set_switch_target(self.switch_is_on)
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state_0)

        if enable_contacts:
            self.solver = newton.solvers.SolverMuJoCo(
                self.model, iterations=100, ls_iterations=50, njmax=512, nconmax=1024
            )
            self.collision_pipeline = newton.CollisionPipeline(self.model)
            self.contacts = self.collision_pipeline.contacts()
        else:
            self.solver = newton.solvers.SolverMuJoCo(self.model, disable_contacts=True)
            self.collision_pipeline = None
            self.contacts = None

        self.viewer.set_model(self.model)
        self.viewer.set_camera(pos=wp.vec3(2.5, -3.8, 2.2), pitch=-10.0, yaw=140.0)
        if hasattr(self.viewer, "camera"):
            self.viewer.camera.fov = 55.0

    def _add_wall_and_switch(self, builder: newton.ModelBuilder) -> int:
        """加入墙体、开关底座和绕 Y 轴转动的翘板按钮。"""

        cfg = self.config
        wx, wy, wz = cfg.wall_center
        sx, sy, sz = cfg.wall_size
        builder.add_shape_box(
            body=-1,
            xform=_pose(wx, wy, wz),
            hx=sx * 0.5,
            hy=sy * 0.5,
            hz=sz * 0.5,
            color=wp.vec3(0.72, 0.74, 0.78),
            label="switch_wall",
        )

        px, py, pz = cfg.switch_position
        bx, by, bz = cfg.switch_plate_size
        # 白色部分用四条边组成框，中心留下凹槽。
        cavity_y = by - 0.05
        cavity_z = bz - 0.06
        frame_y = (by - cavity_y) * 0.5
        frame_z = (bz - cavity_z) * 0.5
        frame_color = wp.vec3(0.93, 0.93, 0.90)
        for y, label in ((py - (by - frame_y) * 0.5, "left"), (py + (by - frame_y) * 0.5, "right")):
            builder.add_shape_box(
                body=-1,
                xform=_pose(px, y, pz),
                hx=bx * 0.5,
                hy=frame_y * 0.5,
                hz=cavity_z * 0.5,
                color=frame_color,
                label=f"switch_plate_{label}",
            )
        for z, label in ((pz - (bz - frame_z) * 0.5, "bottom"), (pz + (bz - frame_z) * 0.5, "top")):
            builder.add_shape_box(
                body=-1,
                xform=_pose(px, py, z),
                hx=bx * 0.5,
                hy=cavity_y * 0.5,
                hz=frame_z * 0.5,
                color=frame_color,
                label=f"switch_plate_{label}",
            )

        tx, ty, tz = cfg.switch_toggle_size
        # 按钮是独立刚体，通过绕 Y 轴的转动关节形成上下两端不同的按压状态。
        # 使用 add_link()，避免 add_body() 自动附带 FREE 关节。
        toggle_body = builder.add_link(label="switch_toggle")
        builder.add_shape_box(
            body=toggle_body,
            xform=_pose(0.0, 0.0, 0.0),
            hx=tx * 0.5,
            hy=ty * 0.5,
            hz=tz * 0.5,
            color=wp.vec3(0.10, 0.10, 0.12),
            label="switch_toggle",
        )
        return builder.add_joint_revolute(
            parent=-1,
            child=toggle_body,
            # 翘板中心位于凹槽内，只向机器人方向略微突出。
            parent_xform=_pose(px - 0.010, py, pz),
            axis=newton.Axis.Y,
            target_pos=self.config.switch_angle_on if self.config.initial_switch_on else self.config.switch_angle_off,
            target_ke=2.0e3,
            target_kd=40.0,
            limit_lower=min(self.config.switch_angle_off, self.config.switch_angle_on),
            limit_upper=max(self.config.switch_angle_off, self.config.switch_angle_on),
            label="switch_rocker_joint",
        )

    def _set_switch_target(self, is_on: bool) -> None:
        """设置翘板目标角度：上端/下端按下分别代表 ON/OFF。"""

        target = self.config.switch_angle_on if is_on else self.config.switch_angle_off
        target_q = self.control.joint_target_q.numpy()
        target_q[self.switch_q_index] = target
        self.control.joint_target_q.assign(target_q)

    def set_switch_state(self, is_on: bool) -> None:
        """切换开关状态；翘板会上端或下端转动到对应位置。"""

        self.switch_is_on = bool(is_on)
        self._set_switch_target(self.switch_is_on)

    def find_body(self, leaf_name: str) -> int:
        """通过末级名称查找 Newton 刚体。"""

        return next(i for i, label in enumerate(self.model.body_label) if label.endswith(f"/{leaf_name}"))

    def tcp_position(self, body_index: int, local_offset: wp.vec3) -> np.ndarray:
        """读取右手 TCP 世界坐标。"""

        body_pose = self.state_0.body_q.numpy()[body_index]
        point = wp.transform_point(wp.transform(*body_pose), local_offset)
        return np.array([point[0], point[1], point[2]], dtype=np.float32)

    def step_physics(self) -> None:
        """推进一个显示帧。"""

        for _ in range(self.sim_substeps):
            self.state_0.clear_forces()
            self.viewer.apply_forces(self.state_0)
            if self.collision_pipeline is not None:
                self.collision_pipeline.collide(self.state_0, self.contacts)
            self.solver.step(self.state_0, self.state_1, self.control, self.contacts, self.sim_dt)
            self.state_0, self.state_1 = self.state_1, self.state_0
        self.sim_time += self.frame_dt

    def begin_render(self) -> None:
        self.viewer.begin_frame(self.sim_time)
        self.viewer.log_state(self.state_0)
        if self.contacts is not None:
            self.viewer.log_contacts(self.contacts, self.state_0)

    def end_render(self) -> None:
        self.viewer.end_frame()
