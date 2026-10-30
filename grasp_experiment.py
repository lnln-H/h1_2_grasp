"""H1_2 随机物块抓取基线实验。

流程：随机放置物块 -> 物体位姿接口 -> MuJoCo IK -> 预抓取/接近/闭合/抬升。
默认开启 Newton 接触；物块始终是动态刚体，只能靠手指接触和摩擦被抬起。
"""

from __future__ import annotations

from enum import Enum, auto
import numpy as np
import warp as wp

import newton.examples

from grasp_env import GraspSceneConfig, H12GraspEnv, H12_MJCF_PATH
from grasp_perception import GroundTruthObjectPose
from robot_controller import (
    LEFT_ARM_JOINTS,
    RIGHT_ARM_JOINTS,
    RIGHT_HAND_TCP_OFFSET,
    MuJoCoRightArmIK,
    NewtonArmController,
)


class GraspPhase(Enum):
    PREGRASP = auto()
    APPROACH = auto()
    CLOSE = auto()
    LIFT = auto()
    DONE = auto()


class GraspExperiment:
    """随机单物块抓取实验。"""

    # 在 hand_debug_scene.xml 调节器中保存的示教结果。正式 IK 的 TCP 是
    # 掌心力传感器，因此这里记录它相对物块中心的位置，而非手基座位置。
    TUNED_PALM_POSITION_IN_OBJECT = np.array(
        (-0.00411561, 0.02353112, 0.04673176), dtype=np.float64
    )
    TUNED_PREGRASP_FINGERS = {"right_thumb_1_joint": 0.253}
    # 示教位置就是预抓取点；到达后再竖直靠近 10 mm 才允许闭指。
    APPROACH_DISTANCE_M = 0.010

    # 下面三组确定性初值覆盖当前桌面工作区的主要肘/腕构型，求解后按
    # 关节限位余量选择最稳健的一组。
    POSITION_IK_SEEDS = (
        (-0.2236, -0.3007, 0.4295, -0.0388, -1.2319, 0.2471, 0.1148),
        (-0.1800, -0.1500, 0.2200, -0.0300, -1.3800, 0.0200, 0.1600),
        (-0.3000, -0.4500, 0.6000, -0.0500, -1.0500, 0.3500, 0.0500),
    )

    def _solve_position_target(self, target: np.ndarray):
        """多初值求解示教位置，并选取远离关节限位的可执行方向。"""

        candidates = []
        span = self.ik.upper - self.ik.lower
        for values in self.POSITION_IK_SEEDS:
            seed = dict(zip(RIGHT_ARM_JOINTS, values, strict=True))
            result = self.ik.solve(
                target,
                seed=seed,
            )
            if not result.success:
                continue
            joints = np.array([result.joint_positions[name] for name in RIGHT_ARM_JOINTS])
            margin = float(np.min(np.minimum(joints - self.ik.lower, self.ik.upper - joints) / span))
            candidates.append((margin, result))
        if not candidates:
            raise RuntimeError("示教相对预抓取位置的多初值 IK 全部失败")
        margin, selected = max(candidates, key=lambda item: item[0])
        selected = self.ik.solve(target, seed=selected.joint_positions)
        quaternion = self.ik.data.xquat[self.ik.body_id].copy()
        return margin, selected, quaternion

    def __init__(self, viewer, args) -> None:
        self.viewer = viewer
        self.rng = np.random.default_rng(args.seed)
        # 随机放在桌面的右臂可达区域；示教相对位置会随物块位置和偏航
        # 一起变换，不再使用旧版的掌心朝下目标生成方式。
        block_xy = (float(self.rng.uniform(0.075, 0.11)), float(self.rng.uniform(-0.15, -0.105)))
        block_yaw = float(self.rng.uniform(-args.block_yaw_range_deg, args.block_yaw_range_deg))
        block_yaw = np.deg2rad(block_yaw)
        # 抓取实验使用更接近真实小物块的尺寸；旧桌面场景的尺寸不改。
        # 物块尺寸与当前 H1_2 灵巧手的指间距匹配，先验证稳定抓取。
        self.config = GraspSceneConfig(
            block_xy=block_xy,
            block_size=(0.075, 0.160, 0.070),
            block_yaw=block_yaw,
        )
        self.env = H12GraspEnv(
            viewer,
            RIGHT_ARM_JOINTS + LEFT_ARM_JOINTS,
            config=self.config,
            enable_contacts=True,
            sim_substeps=args.sim_substeps,
        )
        self.frame_dt = self.env.frame_dt
        self.sim_time = 0.0
        self.ik = MuJoCoRightArmIK(H12_MJCF_PATH, self.config.robot_position)
        self.controller = NewtonArmController(
            self.env.model,
            self.env.control,
            self.env.state_0,
            kp=50.0,
            kd=10.0,
            use_inertia_decoupling=False,
        )
        # 左臂不参与本次抓取，但同样持续做位置保持和逆动力学重力补偿。
        self.left_controller = NewtonArmController(
            self.env.model,
            self.env.control,
            self.env.state_0,
            joint_names=LEFT_ARM_JOINTS,
            kp=40.0,
            kd=8.0,
            use_inertia_decoupling=False,
        )
        # Newton 在合并固定刚体时可能把掌心力传感器合并到 right_base_link；
        # 此时使用掌心在手掌基座坐标系中的近似偏移。
        try:
            self.ee_body = self.env.find_body("right_palm_force_sensor")
            self.tcp_offset = wp.vec3(*RIGHT_HAND_TCP_OFFSET.astype(np.float32))
        except StopIteration:
            # Newton 的 fixed-joint 合并会省略 palm_force_sensor 和 right_base_link，
            # 因此回退到 wrist_yaw_link，并使用 MuJoCo 中测得的掌心相对偏移。
            self.ee_body = self.env.find_body("right_wrist_yaw_link")
            self.tcp_offset = wp.vec3(0.1611, 0.0123, 0.0004)
        self.perception = GroundTruthObjectPose()

        # 与环境中的物块中心高度保持一致：底面正好落在桌面上。
        block_z = self.config.table_top_height + self.config.block_size[2] * 0.5
        object_quaternion = (
            float(np.cos(block_yaw * 0.5)),
            0.0,
            0.0,
            float(np.sin(block_yaw * 0.5)),
        )
        estimate = self.perception.estimate(
            (block_xy[0], block_xy[1], block_z),
            object_quaternion,
        )
        self.object_pose = estimate
        self.object_initial_z = block_z
        p = estimate.position.astype(np.float64)
        object_yaw = block_yaw
        object_rotation = np.array(
            (
                (np.cos(object_yaw), -np.sin(object_yaw), 0.0),
                (np.sin(object_yaw), np.cos(object_yaw), 0.0),
                (0.0, 0.0, 1.0),
            ),
            dtype=np.float64,
        )
        # 唯一预抓取目标是调节器保存的相对平移。旧版的人工偏移以及
        # 拇指/中指双目标点联合 IK 均不再参与正式实验。
        self.pregrasp = p + object_rotation @ self.TUNED_PALM_POSITION_IN_OBJECT
        self.pregrasp_approach_distance = self.APPROACH_DISTANCE_M
        self.grasp = self.pregrasp + np.array((0.0, 0.0, -self.pregrasp_approach_distance))
        # 动力学实测在持物抬升时约有 30 mm 稳态跟踪差，因此命令 130 mm，
        # 但仍按物块实际升高至少 80 mm 判断成功。
        self.requested_lift_height = 0.13
        self.required_lift_height = 0.08
        self.lift = self.grasp + np.array([0.0, 0.0, self.requested_lift_height])
        pregrasp_joint_margin, ik_pre, self.grasp_quaternion = self._solve_position_target(
            self.pregrasp
        )
        if not ik_pre.success:
            raise RuntimeError(
                f"示教预抓取 IK 失败，位置误差={ik_pre.error_m:.4f} m"
            )
        # 接近和抬升保持同一掌心方向，防止闭指前后腕部转动。
        ik_grasp = self.ik.solve(
            self.grasp,
            seed=ik_pre.joint_positions,
            target_quaternion_wxyz=self.grasp_quaternion,
        )
        if not ik_grasp.success:
            raise RuntimeError(
                f"下降抓取 IK 失败，位置误差={ik_grasp.error_m:.4f} m，"
                f"姿态误差={np.rad2deg(ik_grasp.orientation_error_rad):.2f}°"
            )
        ik_lift = self.ik.solve(
            self.lift,
            seed=ik_grasp.joint_positions,
            target_quaternion_wxyz=self.grasp_quaternion,
        )
        if not ik_lift.success:
            raise RuntimeError(
                f"抬升位姿 IK 失败，位置误差={ik_lift.error_m:.4f} m，"
                f"姿态误差={np.rad2deg(ik_lift.orientation_error_rad):.2f}°"
            )
        self.pregrasp_q = ik_pre.joint_positions
        self.grasp_q = ik_grasp.joint_positions
        self.lift_q = ik_lift.joint_positions

        self.finger_q_indices = self._find_finger_q_indices()
        self.open_fingers = self._finger_targets(closed=False)
        self.closed_fingers = self._finger_targets(closed=True)
        self._assign_finger_targets(self.open_fingers)

        self.phase = GraspPhase.PREGRASP
        self.phase_time = 0.0
        self.phase_durations = {
            GraspPhase.PREGRASP: 2.0,
            GraspPhase.APPROACH: 2.5,
            GraspPhase.CLOSE: 3.0,
            GraspPhase.LIFT: 2.0,
        }
        # 只有 TCP 真正到达抓取位姿，才允许手指闭合；不再用超时强行闭合。
        self.pregrasp_position_tolerance = 0.025
        self.grasp_position_tolerance = 0.025
        self.grasp_joint_tolerance = np.deg2rad(5.0)
        self.grasp_confirmed = False
        self.contact_stable_frames = 0
        self.required_contact_stable_frames = 10
        self.thumb_contact_count = 0
        self.finger_contact_count = 0
        self.digit_contacts = {
            "thumb": False,
            "index": False,
            "middle": False,
            "ring": False,
            "little": False,
        }
        self.contact_side_separation = 0.0
        self.opposing_contact_face = "none"
        self.opposing_contact_ready = False
        self.lift_contact_loss_frames = 0
        self.allowed_lift_contact_loss_frames = 8
        self._reported_contact_wait = False
        self._reported_lift_wait = False
        self.close_wrist_reference = None
        self.wrist_compact_indices = np.array(
            [
                self.controller.compact_index_by_name[name]
                for name in RIGHT_ARM_JOINTS
                if "wrist_" in name
            ],
            dtype=np.int32,
        )
        self.phase_goal = self.pregrasp_q
        self.controller.set_goal(self.phase_goal, self.env.state_0.joint_q.numpy())
        self.block_point = wp.array(
            [wp.vec3(*estimate.position)], dtype=wp.vec3, device=self.env.model.device
        )
        self.success = False
        self.finished = False
        self.max_lift_z = self.object_initial_z
        self.current_object_z = self.object_initial_z
        self._reported_gravity_compensation = False
        self._reported_pregrasp_wait = False

        print(f"随机物块位置: ({block_xy[0]:+.3f}, {block_xy[1]:+.3f}, {block_z:+.3f}) m")
        print(
            f"示教相对预抓取: 物块偏航={np.rad2deg(block_yaw):+.1f}°，"
            "掌心相对位置="
            f"{np.array2string(self.TUNED_PALM_POSITION_IN_OBJECT, precision=4)} m"
        )
        print(
            f"预抓取世界坐标={np.array2string(self.pregrasp, precision=4)} m，"
            f"到位后垂直下降={self.pregrasp_approach_distance * 1000:.1f} mm"
        )
        print(f"识别接口: {estimate.object_name}, confidence={estimate.confidence:.2f}")
        print(
            f"预抓取 IK={ik_pre.error_m * 1000:.2f} mm, "
            f"下降 IK={ik_grasp.error_m * 1000:.2f} mm, "
            f"抬升 IK={ik_lift.error_m * 1000:.2f} mm；"
            f"下降/抬升姿态误差={np.rad2deg(ik_grasp.orientation_error_rad):.2f}°/"
            f"{np.rad2deg(ik_lift.orientation_error_rad):.2f}°；"
            f"预抓取最小关节限位余量={pregrasp_joint_margin * 100:.1f}%"
        )

    def _find_finger_q_indices(self) -> dict[str, int]:
        indices = {}
        starts = self.env.model.joint_q_start.numpy()
        for joint_index, label in enumerate(self.env.model.joint_label):
            name = label.split("/")[-1]
            if name.startswith("right_") and any(
                finger in name for finger in ("thumb_", "index_", "middle_", "ring_", "little_")
            ) and name.endswith("_joint"):
                indices[name] = int(starts[joint_index])
        return indices

    def _finger_targets(self, *, closed: bool) -> dict[int, float]:
        """生成示教预张手型或稳定闭合手型。"""

        closed_values = {
            # 与独立调节器“闭合手”按钮使用相同的关节限位比例：第一
            # 屈曲关节 72%，其余关节 35%。
            "right_thumb_1_joint": 0.8382,
            "right_thumb_2_joint": 0.2052,
            "right_thumb_3_joint": 0.1750,
            "right_thumb_4_joint": 1.0990,
            "right_index_1_joint": 1.0354,
            "right_index_2_joint": 1.0990,
            "right_middle_1_joint": 1.0354,
            "right_middle_2_joint": 1.0990,
            "right_ring_1_joint": 1.0354,
            "right_ring_2_joint": 1.0990,
            "right_little_1_joint": 1.0354,
            "right_little_2_joint": 1.0990,
        }
        targets = {}
        for name, index in self.finger_q_indices.items():
            if closed:
                targets[index] = closed_values.get(name, 0.0)
            else:
                targets[index] = self.TUNED_PREGRASP_FINGERS.get(name, 0.0)
        return targets

    def _assign_finger_targets(self, targets: dict[int, float]) -> None:
        q_target = self.env.control.joint_target_q.numpy()
        for index, value in targets.items():
            if 0 <= index < len(q_target):
                q_target[index] = value
        self.env.control.joint_target_q.assign(q_target)

    def _assign_finger_closure(self, phase: float) -> None:
        """使用 smoothstep 在 CLOSE 阶段缓慢、连续地合拢手指。"""

        s = float(np.clip(phase, 0.0, 1.0))
        blend = s * s * (3.0 - 2.0 * s)
        targets = {
            index: (1.0 - blend) * self.open_fingers[index] + blend * self.closed_fingers[index]
            for index in self.open_fingers
        }
        self._assign_finger_targets(targets)

    def _update_grasp_contacts(self) -> None:
        """要求五根手指分别在物块两侧形成连续真实接触。"""

        contacts = self.env.block_hand_contacts()
        digits = ("thumb", "index", "middle", "ring", "little")
        half_extents = np.asarray(self.config.block_size, dtype=np.float64) * 0.5
        # 按物块局部接触点识别具体平面。归一化后绝对值最大的坐标决定
        # 最近表面；Z 面（顶/底面）以及相邻面接触均不能代替对向夹持面。
        face_samples: dict[str, dict[tuple[int, int], list]] = {
            digit: {} for digit in digits
        }
        for contact in contacts:
            digit = next((name for name in digits if f"{name}_" in contact.body_name), None)
            if digit is None:
                continue
            normalized = np.abs(contact.block_local_point) / half_extents
            axis = int(np.argmax(normalized))
            if axis == 2:
                continue
            sign = 1 if contact.block_local_point[axis] >= 0.0 else -1
            face_samples[digit].setdefault((axis, sign), []).append(contact)

        self.digit_contacts = {digit: bool(face_samples[digit]) for digit in digits}
        self.thumb_contact_count = int(self.digit_contacts["thumb"])
        self.finger_contact_count = sum(
            int(self.digit_contacts[digit]) for digit in ("index", "middle", "ring", "little")
        )

        # 本任务固定要求拇指在物块局部 -X 面、四根长指在严格正对的 +X
        # 面。不要接受反过来的 +X/-X 组合，更不能用相邻的 ±Y 面代替。
        self.contact_side_separation = 0.0
        self.opposing_contact_face = "none"
        thumb_face = (0, -1)
        finger_face = (0, 1)
        opposite_sides = thumb_face in face_samples["thumb"] and all(
            finger_face in face_samples[digit] for digit in digits[1:]
        )
        if opposite_sides:
            thumb_points = face_samples["thumb"][thumb_face]
            finger_points = [
                contact
                for digit in digits[1:]
                for contact in face_samples[digit][finger_face]
            ]
            thumb_side = float(np.mean([c.block_local_point[0] for c in thumb_points]))
            finger_side = float(np.mean([c.block_local_point[0] for c in finger_points]))
            self.contact_side_separation = abs(thumb_side - finger_side)
            self.opposing_contact_face = "X:-1/+1"
            opposite_sides = self.contact_side_separation >= 0.025

        self.opposing_contact_ready = (
            all(self.digit_contacts.values()) and opposite_sides
        )
        if self.opposing_contact_ready:
            self.contact_stable_frames += 1
        else:
            self.contact_stable_frames = 0

    def _wrist_motion_from_close_start(self) -> float:
        if self.close_wrist_reference is None:
            return np.inf
        current = self.env.state_0.joint_q.numpy()[self.controller.q_indices]
        return float(
            np.max(
                np.abs(
                    current[self.wrist_compact_indices]
                    - self.close_wrist_reference[self.wrist_compact_indices]
                )
            )
        )

    def _next_phase(self) -> None:
        if self.phase is GraspPhase.PREGRASP:
            # PREGRASP 只能由 step() 在确认位置和姿态都到位后触发。
            self.phase = GraspPhase.APPROACH
            self.phase_goal = self.grasp_q
            self.controller.set_goal(self.phase_goal, self.env.state_0.joint_q.numpy())
        elif self.phase is GraspPhase.APPROACH:
            # APPROACH 的切换由 step() 中的 TCP 门控完成；这里不再允许
            # “超时后直接闭合”，避免手指在物块旁边合上。
            tcp_error = self._tcp_grasp_error()
            joint_error = self._arm_joint_error()
            if tcp_error <= self.grasp_position_tolerance and joint_error <= self.grasp_joint_tolerance:
                self.grasp_confirmed = True
                self.phase = GraspPhase.CLOSE
                self.phase_goal = self.grasp_q
                current_q = self.env.state_0.joint_q.numpy()
                self.controller.set_goal(self.phase_goal, current_q)
                self.close_wrist_reference = current_q[self.controller.q_indices].copy()
                self.contact_stable_frames = 0
                self._reported_contact_wait = False
                self._assign_finger_targets(self.open_fingers)
            else:
                return
        elif self.phase is GraspPhase.CLOSE:
            wrist_motion = self._wrist_motion_from_close_start()
            contact_ready = self.contact_stable_frames >= self.required_contact_stable_frames
            if (
                self.grasp_confirmed
                and contact_ready
                and wrist_motion <= np.deg2rad(5.0)
            ):
                self.phase = GraspPhase.LIFT
                self.phase_goal = self.lift_q
                self.controller.set_goal(self.phase_goal, self.env.state_0.joint_q.numpy())
                print(
                    "接触确认完成：五指=拇指/食指/中指/无名指/小指全部接触，"
                    f"稳定={self.contact_stable_frames} 帧，"
                    f"对立面={self.opposing_contact_face}，"
                    f"对向间距={self.contact_side_separation * 1000:.1f} mm，"
                    f"合指期间腕部最大变化={np.rad2deg(wrist_motion):.1f}°；开始抬升"
                )
            else:
                if not self._reported_contact_wait:
                    print(
                        "手指已闭合但五指接触尚不完整："
                        f"拇={int(self.digit_contacts['thumb'])}/"
                        f"食={int(self.digit_contacts['index'])}/"
                        f"中={int(self.digit_contacts['middle'])}/"
                        f"无名={int(self.digit_contacts['ring'])}/"
                        f"小={int(self.digit_contacts['little'])}，"
                        f"对立面={self.opposing_contact_face}，"
                        f"对向间距={self.contact_side_separation * 1000:.1f} mm，"
                        f"腕部变化={np.rad2deg(wrist_motion):.1f}°；"
                        "继续稳定保持，不抬升"
                    )
                    self._reported_contact_wait = True
                return
        elif self.phase is GraspPhase.LIFT:
            if not self.opposing_contact_ready:
                # 抬升途中失去夹持时，回到原抓取高度重新稳定闭合；绝不让
                # 手臂继续空抬，也绝不把物块绑定到手上。
                self.phase = GraspPhase.CLOSE
                self.phase_goal = self.grasp_q
                self.controller.set_goal(self.phase_goal, self.env.state_0.joint_q.numpy())
                self.phase_time = self.phase_durations[GraspPhase.CLOSE]
                self.contact_stable_frames = 0
                self.lift_contact_loss_frames = 0
                self._reported_contact_wait = False
                print("抬升中对向接触丢失：停止抬升，回到抓取位重新稳定夹持")
                return
            # 成功判定使用“当前”高度而不是历史最大值，避免把碰撞中短暂
            # 弹起又落回桌面的物块误判为已经抓稳。
            achieved_lift = self.current_object_z - self.object_initial_z
            if achieved_lift < self.required_lift_height:
                if not self._reported_lift_wait:
                    print(
                        f"物块已离桌但高度尚不足：当前={achieved_lift * 1000:.1f} mm，"
                        f"要求={self.required_lift_height * 1000:.1f} mm；继续保持抬升目标"
                    )
                    self._reported_lift_wait = True
                return
            self.phase = GraspPhase.DONE
            self.finished = True
            self.success = True
            print(f"抓取结果: {'成功' if self.success else '未成功'}，物块最大高度={self.max_lift_z:.3f} m")
        self.phase_time = 0.0

    def _tcp_grasp_error(self) -> float:
        """读取 Newton 中实际 TCP 与抓取目标的距离。"""

        return self._tcp_target_error(self.grasp)

    def _tcp_target_error(self, target: np.ndarray) -> float:
        """读取 Newton 中实际 TCP 与指定目标的距离。"""

        tcp = self.env.tcp_position(self.ee_body, self.tcp_offset)
        return float(np.linalg.norm(tcp - target))

    def _arm_joint_error(self) -> float:
        """用关节目标误差确认实际手掌姿态已跟上 6D IK 目标。"""

        current = self.env.state_0.joint_q.numpy()[self.controller.q_indices]
        return float(np.max(np.abs(current - self.controller.goal_q)))

    def step(self) -> None:
        if self.phase is not GraspPhase.DONE:
            duration = self.phase_durations[self.phase]
            phase = min(self.phase_time / max(duration, 1.0e-6), 1.0)
            # Newton 每个子步会交换 state_0/state_1 缓冲区；控制器必须
            # 在每一帧重新绑定当前状态，否则第一帧之后 PD 读到的是旧状态，
            # 表现为手指还能开合、手臂却不再向目标移动。
            self.controller.sync_state(self.env.state_0)
            self.controller.update(phase, self.env.sim_dt)
            self.left_controller.sync_state(self.env.state_0)
            self.left_controller.update(0.0, self.env.sim_dt)
            if not self._reported_gravity_compensation:
                right_gravity_torque = self.controller.gravity_compensation_torque()
                left_gravity_torque = self.left_controller.gravity_compensation_torque()
                print(
                    "双臂重力补偿已启用:\n"
                    f"  右臂 g(q)={np.array2string(right_gravity_torque, precision=2)} N·m\n"
                    f"  左臂 g(q)={np.array2string(left_gravity_torque, precision=2)} N·m"
                )
                self._reported_gravity_compensation = True
            if self.phase is GraspPhase.CLOSE:
                self._assign_finger_closure(phase)
            elif self.phase is GraspPhase.LIFT:
                # 抬升时持续维持闭合目标，依靠关节力和摩擦承载物块。
                self._assign_finger_targets(self.closed_fingers)
            self.env.step_physics()
            if self.phase in (GraspPhase.CLOSE, GraspPhase.LIFT):
                self._update_grasp_contacts()
            if self.phase is GraspPhase.LIFT:
                if self.opposing_contact_ready:
                    self.lift_contact_loss_frames = 0
                else:
                    self.lift_contact_loss_frames += 1
                    if self.lift_contact_loss_frames > self.allowed_lift_contact_loss_frames:
                        # 连续若干帧无对向接触才回退，滤掉碰撞检测的单帧抖动。
                        self._next_phase()
            block_pose = self.env.state_0.body_q.numpy()[self.env.block_body]
            self.current_object_z = float(block_pose[2])
            self.max_lift_z = max(self.max_lift_z, float(block_pose[2]))
            self.block_point.assign([wp.vec3(float(block_pose[0]), float(block_pose[1]), float(block_pose[2]))])
            self.phase_time += self.frame_dt
            if self.phase_time >= duration:
                # 预抓取未到位时绝不下降；抓取位未到位时绝不闭合。
                if self.phase is GraspPhase.PREGRASP:
                    tcp_error = self._tcp_target_error(self.pregrasp)
                    joint_error = self._arm_joint_error()
                    if (
                        tcp_error <= self.pregrasp_position_tolerance
                        and joint_error <= self.grasp_joint_tolerance
                    ):
                        print(
                            f"预抓取已到位，TCP误差={tcp_error * 1000:.1f} mm，"
                            f"最大关节误差={np.rad2deg(joint_error):.1f}°，开始垂直下降"
                        )
                        self._next_phase()
                    else:
                        if not self._reported_pregrasp_wait:
                            print(
                                f"预抓取尚未到位，继续保持目标：TCP误差={tcp_error * 1000:.1f} mm，"
                                f"最大关节误差={np.rad2deg(joint_error):.1f}°"
                            )
                            self._reported_pregrasp_wait = True
                        self.phase_time = duration
                elif self.phase is GraspPhase.APPROACH:
                    tcp_error = self._tcp_grasp_error()
                    joint_error = self._arm_joint_error()
                    if (
                        tcp_error <= self.grasp_position_tolerance
                        and joint_error <= self.grasp_joint_tolerance
                    ):
                        print(
                            f"末端已对准物块，TCP误差={tcp_error * 1000:.1f} mm，"
                            f"最大关节误差={np.rad2deg(joint_error):.1f}°，开始闭合"
                        )
                        self._next_phase()
                    else:
                        # 继续追踪抓取关节目标，但保持手指张开；
                        # 绝不因为时间到了就闭合或抬升。
                        self.phase_time = duration
                else:
                    self._next_phase()
        else:
            self.env.step_physics()
        self.sim_time = self.env.sim_time

    def render(self) -> None:
        self.env.begin_render()
        self.viewer.log_scalar("grasp/phase", float(self.phase.value))
        self.viewer.log_scalar("grasp/object_height_m", self.current_object_z)
        if self.phase is GraspPhase.PREGRASP:
            target = self.pregrasp
        elif self.phase in (GraspPhase.LIFT, GraspPhase.DONE):
            target = self.lift
        else:
            target = self.grasp
        self.viewer.log_scalar("grasp/tcp_target_error_m", self._tcp_target_error(target))
        self.viewer.log_scalar("grasp/max_joint_error_deg", np.rad2deg(self._arm_joint_error()))
        self.viewer.log_scalar("grasp/thumb_contacts", self.thumb_contact_count)
        self.viewer.log_scalar("grasp/finger_contacts", self.finger_contact_count)
        for digit, detected in self.digit_contacts.items():
            self.viewer.log_scalar(f"grasp/contact_{digit}", float(detected))
        self.viewer.log_scalar("grasp/contact_stable_frames", self.contact_stable_frames)
        self.viewer.log_scalar("grasp/opposing_contact", float(self.opposing_contact_ready))
        self.viewer.log_scalar("grasp/contact_side_separation_m", self.contact_side_separation)
        self.viewer.log_scalar("grasp/lift_height_m", self.current_object_z - self.object_initial_z)
        self.env.end_render()

    def test_final(self) -> None:
        assert self.finished

    @staticmethod
    def create_parser():
        parser = newton.examples.create_parser()
        parser.add_argument("--seed", type=int, default=21, help="随机物块位置种子。")
        parser.add_argument(
            "--block-yaw-range-deg",
            type=float,
            default=20.0,
            help="物块绕桌面法向的随机偏航范围（±角度）。",
        )
        parser.add_argument("--sim-substeps", type=int, default=8, help="每显示帧的物理子步数。")
        parser.set_defaults(num_frames=650, enable_contacts=True)
        return parser


if __name__ == "__main__":
    parser = GraspExperiment.create_parser()
    viewer, args = newton.examples.init(parser)
    newton.examples.run(GraspExperiment(viewer, args), args)
