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
# 抓取场景统一使用 H1_2 FTP 白色灵巧手版本。
H12_MJCF_PATH = PROJECT_DIR / "assets" / "h1_2_ftp" / "h1_2_robot.xml"
# Newton 1.8 的 XML 导入器尚不展开 MuJoCo ``attach``。动力学侧因此读取
# 同一模型的扁平兼容文件；MuJoCo IK 和 Viewer 使用上面的模块化源文件。
H12_NEWTON_MJCF_PATH = PROJECT_DIR / "assets" / "h1_2_ftp" / "scene_h1_2_with_FTP_hand.xml"


@dataclass(frozen=True)
class GraspSceneConfig:
    """场景参数，长度单位统一为米。"""

    robot_position: tuple[float, float, float] = (-0.35, 0.0, 1.005)

    table_center: tuple[float, float] = (0.45, 0.0)
    table_size: tuple[float, float, float] = (1.00, 0.80, 0.06)
    table_top_height: float = 0.92
    table_leg_size: float = 0.07

    block_size: tuple[float, float, float] = (0.14, 0.1, 0.1)
    block_xy: tuple[float, float] = (0.10, 0.0)
    block_yaw: float = 0.0


@dataclass(frozen=True)
class BlockHandContact:
    """一次真实的物块-右手碰撞接触（接触点使用物块局部坐标）。"""

    body_name: str
    block_local_point: np.ndarray
    block_outward_normal: np.ndarray


def _pose(x: float, y: float, z: float) -> wp.transform:
    return wp.transform(p=wp.vec3(x, y, z), q=wp.quat_identity())


def _pose_with_yaw(x: float, y: float, z: float, yaw: float) -> wp.transform:
    return wp.transform(
        p=wp.vec3(x, y, z),
        q=wp.quat_from_axis_angle(wp.vec3(0.0, 0.0, 1.0), wp.float32(float(yaw))),
    )


class H12GraspEnv:
    """Newton 中的 H1_2、桌子和物块环境。"""

    def __init__(
        self,
        viewer,
        controlled_joint_names: Sequence[str],
        *,
        config: GraspSceneConfig | None = None,
        enable_contacts: bool = False,
        sim_substeps: int = 10,
    ) -> None:
        if sim_substeps < 1:
            raise ValueError("sim_substeps 必须至少为 1")
        if not H12_NEWTON_MJCF_PATH.is_file():
            raise FileNotFoundError(f"找不到 H1_2 Newton 兼容 MJCF：{H12_NEWTON_MJCF_PATH}")

        self.viewer = viewer
        self.config = config or GraspSceneConfig()
        self.enable_contacts = enable_contacts
        # 控制按 50 Hz 更新；每个控制周期推进 10 个 2 ms 物理子步，
        # 因而物理引擎保持 500 Hz。控制目标在周期之间保持不变。
        self.fps = 50
        self.frame_dt = 1.0 / self.fps
        self.sim_substeps = sim_substeps
        self.sim_dt = self.frame_dt / self.sim_substeps
        self.sim_time = 0.0

        builder = newton.ModelBuilder()
        newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
        # Newton 的 ModelBuilder 默认 rigid_gap=0.1 m，对桌面抓取过大，会
        # 让手指尚未真正碰到物块时就产生接触。毫米级 gap 既保留稳定的
        # 预接触检测，又不会制造肉眼可见的接触间隙。
        builder.rigid_gap = 0.0005
        builder.default_shape_cfg.gap = 0.0005
        builder.default_shape_cfg.ke = 5.0e3
        builder.default_shape_cfg.kd = 1.5e2
        builder.default_shape_cfg.kf = 1.5e3
        # 抓取物块和手指使用较高摩擦，避免闭合后物块从指间滑落。
        builder.default_shape_cfg.mu = 2.5
        # SolverMuJoCo 的 RAW 模式直接采用 MuJoCo 的约束参数。三项
        # solimp 在 MuJoCo 中会补齐默认 midpoint=0.5、power=2。
        self.contact_custom_attributes = {
            "mujoco:solref": (0.004, 1.0),
            "mujoco:solref_mode": 1,
            "mujoco:geom_solimp": (0.95, 0.99, 0.001, 0.5, 2.0),
        }

        # 当前先固定机器人基座，只研究手臂控制；以后接入站立控制器后可改 floating=True。
        builder.add_mjcf(
            str(H12_NEWTON_MJCF_PATH),
            xform=_pose(*self.config.robot_position),
            floating=False,
            override_root_xform=True,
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
                is_finger = joint_name.startswith(("L_", "R_", "left_", "right_")) and any(
                    finger in joint_name for finger in ("thumb_", "index_", "middle_", "ring_", "little_")
                )
                right_active_fingers = {
                    "right_thumb_1_joint",
                    "right_thumb_2_joint",
                    "right_index_1_joint",
                    "right_middle_1_joint",
                    "right_ring_1_joint",
                    "right_little_1_joint",
                }
                is_right_passive_finger = (
                    joint_name.startswith("right_")
                    and is_finger
                    and joint_name not in right_active_fingers
                )
                # 手指需要有足够的跟踪力矩才能真正闭合并保持接触；
                # 右手从动指节只由 MJCF 联动约束带动，避免和位置目标互相对抗。
                if joint_name in right_active_fingers:
                    # 自由空间优先抑制低惯量手指的过冲；接触后的法向力由
                    # 小预紧和受限 effort 补充，不依赖极高位置刚度。
                    builder.joint_target_ke[dof] = 250.0
                    builder.joint_target_kd[dof] = 18.0
                elif is_right_passive_finger:
                    builder.joint_target_ke[dof] = 0.0
                    builder.joint_target_kd[dof] = 0.0
                else:
                    builder.joint_target_ke[dof] = 25.0 if is_finger else 60.0
                    builder.joint_target_kd[dof] = 2.5 if is_finger else 5.0
                builder.joint_target_mode[dof] = int(JointTargetMode.POSITION)

        table_shape_start = len(builder.shape_label)
        self._add_table(builder)
        table_shapes = tuple(range(table_shape_start, len(builder.shape_label)))
        # 开启接触的抓取实验中，物块始终参与重力、桌面支撑、手指碰撞和
        # 摩擦求解。实验逻辑不得直接改写它的位姿；是否能被抬起完全由
        # 真实接触决定。无接触的纯运动学调试仍将其固定，避免自由落体。
        self.block_body = self._add_block(builder, dynamic=enable_contacts)
        # 与成功的独立手实验一致：手指/掌部只需与任务物块接触，不应被
        # 桌面边缘或桌面微小穿透卡住。这里只过滤“右手-桌子”；物块仍
        # 同时与右手和桌面碰撞，手臂其他连杆也仍会与桌面碰撞。
        right_hand_shapes = tuple(
            index
            for index, label in enumerate(builder.shape_label)
            if "/right_base_link/" in label
        )
        for hand_shape in right_hand_shapes:
            for table_shape in table_shapes:
                builder.add_shape_collision_filter_pair(hand_shape, table_shape)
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
            custom_attributes=self.contact_custom_attributes,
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
                custom_attributes=self.contact_custom_attributes,
            )

    def _add_block(self, builder: newton.ModelBuilder, *, dynamic: bool) -> int:
        """加入桌面物块。"""

        cfg = self.config
        bx, by, bz = cfg.block_size
        x, y = cfg.block_xy
        # 物块底面与桌面严格重合，避免初始时出现肉眼可见的悬浮。
        # 接触求解器会在后续帧中自动处理微小穿透和静止支撑。
        z = cfg.table_top_height + bz * 0.5
        # 当前实验先使用轻质物块，便于验证手指闭合和接触抓取控制。
        body = builder.add_body(
            xform=_pose_with_yaw(x, y, z, cfg.block_yaw),
            mass=0.05,
            is_kinematic=not dynamic,
            label="table_block",
        )
        builder.add_shape_box(
            body=body,
            hx=bx * 0.5,
            hy=by * 0.5,
            hz=bz * 0.5,
            color=wp.vec3(0.92, 0.25, 0.10),
            custom_attributes=self.contact_custom_attributes,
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

    def block_hand_contacts(self) -> tuple[BlockHandContact, ...]:
        """返回当前真实的物块-右手碰撞接触及其位置、法向。"""

        if self.contacts is None:
            return ()
        count = min(int(self.contacts.rigid_contact_count.numpy()[0]), self.contacts.rigid_contact_max)
        if count <= 0:
            return ()
        shape0 = self.contacts.rigid_contact_shape0.numpy()[:count]
        shape1 = self.contacts.rigid_contact_shape1.numpy()[:count]
        shape_body = self.model.shape_body.numpy()
        point0 = self.contacts.rigid_contact_point0.numpy()[:count]
        point1 = self.contacts.rigid_contact_point1.numpy()[:count]
        normals = self.contacts.rigid_contact_normal.numpy()[:count]
        samples: list[BlockHandContact] = []
        for first, second, first_point, second_point, normal in zip(
            shape0, shape1, point0, point1, normals, strict=True
        ):
            if first < 0 or second < 0:
                continue
            body0 = int(shape_body[first])
            body1 = int(shape_body[second])
            if body0 == self.block_body:
                other = body1
                block_point = first_point
                block_normal = normal
            elif body1 == self.block_body:
                other = body0
                block_point = second_point
                block_normal = -normal
            else:
                other = -1
            if other < 0:
                continue
            leaf_name = self.model.body_label[other].split("/")[-1]
            if leaf_name.startswith("right_"):
                samples.append(
                    BlockHandContact(
                        body_name=leaf_name,
                        block_local_point=np.asarray(block_point, dtype=np.float64).copy(),
                        block_outward_normal=np.asarray(block_normal, dtype=np.float64).copy(),
                    )
                )
        return tuple(samples)

    def begin_render(self) -> None:
        self.viewer.begin_frame(self.sim_time)
        self.viewer.log_state(self.state_0)
        if self.contacts is not None:
            self.viewer.log_contacts(self.contacts, self.state_0)

    def end_render(self) -> None:
        self.viewer.end_frame()
