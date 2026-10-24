"""H1_2 桌面操作环境。

这个文件只负责 Newton 场景和动力学，不负责目标生成和逆运动学。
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
H12_URDF_PATH = PROJECT_DIR / "assets" / "h1_2" / "h1_2.urdf"
H12_MJCF_PATH = PROJECT_DIR / "assets" / "h1_2" / "h1_2.xml"


@dataclass(frozen=True)
class GraspSceneConfig:
    """场景参数，长度单位统一为米。"""

    robot_position: tuple[float, float, float] = (-0.35, 0.0, 1.005)

    table_center: tuple[float, float] = (0.45, 0.0)
    table_size: tuple[float, float, float] = (1.00, 0.80, 0.06)
    table_top_height: float = 0.92
    table_leg_size: float = 0.07

    block_size: tuple[float, float, float] = (0.28, 0.16, 0.16)
    block_xy: tuple[float, float] = (0.10, 0.0)


def _pose(x: float, y: float, z: float) -> wp.transform:
    return wp.transform(p=wp.vec3(x, y, z), q=wp.quat_identity())


class H12GraspEnv:
    """Newton 中的 H1_2、桌子和物块环境。"""

    def __init__(
        self,
        viewer,
        controlled_joint_names: Sequence[str],
        *,
        config: GraspSceneConfig | None = None,
        enable_contacts: bool = False,
        sim_substeps: int = 8,
    ) -> None:
        if not H12_URDF_PATH.is_file():
            raise FileNotFoundError(f"找不到 H1_2 URDF：{H12_URDF_PATH}")

        self.viewer = viewer
        self.config = config or GraspSceneConfig()
        self.enable_contacts = enable_contacts
        self.fps = 60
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

        # 当前先固定机器人基座，只研究手臂控制；以后接入站立控制器后可改 floating=True。
        builder.add_urdf(
            H12_URDF_PATH,
            xform=wp.transform(p=wp.vec3(*self.config.robot_position), q=wp.quat_identity()),
            floating=False,
            enable_self_collisions=False,
            collapse_fixed_joints=True,
            parse_visuals_as_colliders=False,
        )

        # 右臂由外部控制器输出力矩；其他关节保持默认姿态。
        controlled = set(controlled_joint_names)
        for dof, label in enumerate(builder.joint_label):
            joint_name = label.split("/")[-1]
            if joint_name in controlled:
                builder.joint_target_ke[dof] = 0.0
                builder.joint_target_kd[dof] = 0.0
                builder.joint_target_mode[dof] = int(JointTargetMode.EFFORT)
            else:
                is_finger = joint_name.startswith(("L_", "R_"))
                builder.joint_target_ke[dof] = 10.0 if is_finger else 60.0
                builder.joint_target_kd[dof] = 1.0 if is_finger else 5.0
                builder.joint_target_mode[dof] = int(JointTargetMode.POSITION)

        self._add_table(builder)
        self.block_body = self._add_block(builder, dynamic=enable_contacts)
        builder.add_ground_plane()

        self.model = builder.finalize()
        self.state_0 = self.model.state()
        self.state_1 = self.model.state()
        self.control = self.model.control()
        newton.eval_fk(self.model, self.model.joint_q, self.model.joint_qd, self.state_0)

        if enable_contacts:
            self.solver = newton.solvers.SolverMuJoCo(
                self.model,
                iterations=100,
                ls_iterations=50,
                njmax=512,
                nconmax=1024,
            )
            self.collision_pipeline = newton.CollisionPipeline(self.model)
            self.contacts = self.collision_pipeline.contacts()
        else:
            # 自由空间跟踪阶段不需要接触，关闭后可独立评估 IK 和控制精度。
            self.solver = newton.solvers.SolverMuJoCo(self.model, disable_contacts=True)
            self.collision_pipeline = None
            self.contacts = None

        self.viewer.set_model(self.model)
        self.viewer.set_camera(pos=wp.vec3(3.0, -4.0, 2.2), pitch=-12.0, yaw=140.0)
        if hasattr(self.viewer, "camera"):
            self.viewer.camera.fov = 55.0

    def _add_table(self, builder: newton.ModelBuilder) -> None:
        """加入固定桌面和四条桌腿。"""

        cfg = self.config
        cx, cy = cfg.table_center
        sx, sy, sz = cfg.table_size
        tabletop_z = cfg.table_top_height - sz * 0.5

        builder.add_shape_box(
            body=-1,
            xform=_pose(cx, cy, tabletop_z),
            hx=sx * 0.5,
            hy=sy * 0.5,
            hz=sz * 0.5,
            color=wp.vec3(0.45, 0.28, 0.13),
            label="table_top",
        )

        leg_half = cfg.table_leg_size * 0.5
        leg_height = tabletop_z - sz * 0.5
        leg_z = leg_height * 0.5
        inset = 0.09
        offsets = (
            (-sx * 0.5 + inset, -sy * 0.5 + inset),
            (-sx * 0.5 + inset, sy * 0.5 - inset),
            (sx * 0.5 - inset, -sy * 0.5 + inset),
            (sx * 0.5 - inset, sy * 0.5 - inset),
        )
        for index, (dx, dy) in enumerate(offsets):
            builder.add_shape_box(
                body=-1,
                xform=_pose(cx + dx, cy + dy, leg_z),
                hx=leg_half,
                hy=leg_half,
                hz=leg_height * 0.5,
                color=wp.vec3(0.23, 0.24, 0.27),
                label=f"table_leg_{index}",
            )

    def _add_block(self, builder: newton.ModelBuilder, *, dynamic: bool) -> int:
        """加入桌面物块；接触关闭时设为运动学物体，避免自由落体。"""

        cfg = self.config
        bx, by, bz = cfg.block_size
        x, y = cfg.block_xy
        z = cfg.table_top_height + bz * 0.5 + 0.002
        body = builder.add_body(xform=_pose(x, y, z), is_kinematic=not dynamic, label="table_block")
        builder.add_shape_box(
            body=body,
            hx=bx * 0.5,
            hy=by * 0.5,
            hz=bz * 0.5,
            color=wp.vec3(0.92, 0.25, 0.10),
            label="table_block_collision",
        )
        return body

    def find_body(self, leaf_name: str) -> int:
        """通过末级名称查询 Newton 刚体索引。"""

        return next(i for i, label in enumerate(self.model.body_label) if label.endswith(f"/{leaf_name}"))

    def tcp_position(self, body_index: int, local_offset: wp.vec3) -> np.ndarray:
        """读取 Newton 状态中的末端点世界坐标。"""

        body_pose = self.state_0.body_q.numpy()[body_index]
        point = wp.transform_point(wp.transform(*body_pose), local_offset)
        return np.array([point[0], point[1], point[2]], dtype=np.float32)

    def step_physics(self) -> None:
        """用已经写入 control 的力矩推进一个显示帧。"""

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
