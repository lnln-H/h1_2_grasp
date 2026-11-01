"""Contact-gated Newton grasp state machine, independent of experiment UI."""

from __future__ import annotations

from enum import Enum, auto

import numpy as np
import warp as wp

from h1_2_wbc.controllers.ftp_constants import POSITION_IK_SEEDS, RIGHT_ARM_JOINTS, RIGHT_HAND_TCP_OFFSET
from h1_2_wbc.perception.object_pose import GroundTruthObjectPose
from h1_2_wbc.poses import quaternion_multiply, yaw_quaternion, yaw_rotation


class GraspPhase(Enum):
    PREGRASP = auto()
    APPROACH = auto()
    CLOSE = auto()
    LIFT = auto()
    HOLD = auto()
    DONE = auto()


class NewtonGraspTask:
    """随机单物块抓取实验。"""

    # 抓姿是项目数据，不再把相对位置和手型散落硬编码在状态机里。

    # 下面三组确定性初值覆盖当前桌面工作区的主要肘/腕构型，求解后按
    # 关节限位余量选择最稳健的一组。
    POSITION_IK_SEEDS = POSITION_IK_SEEDS

    def _solve_pose_target(self, target: np.ndarray, quaternion: np.ndarray):
        """多初值求解完整 6D 示教腕姿，并选取限位余量最大的解。"""

        candidates = []
        span = self.ik.upper - self.ik.lower
        for values in self.POSITION_IK_SEEDS:
            seed = dict(zip(RIGHT_ARM_JOINTS, values, strict=True))
            result = self.ik.solve(
                target,
                seed=seed,
                target_quaternion_wxyz=quaternion,
            )
            if not result.success:
                continue
            joints = np.array([result.joint_positions[name] for name in RIGHT_ARM_JOINTS])
            margin = float(np.min(np.minimum(joints - self.ik.lower, self.ik.upper - joints) / span))
            candidates.append((margin, result))
        if not candidates:
            raise RuntimeError("示教相对预抓取位置的多初值 IK 全部失败")
        margin, selected = max(candidates, key=lambda item: item[0])
        selected = self.ik.solve(
            target,
            seed=selected.joint_positions,
            target_quaternion_wxyz=quaternion,
        )
        return margin, selected

    def __init__(self, env, ik, controller, left_controller, saved_grasp, perception=None):
        self.env = env
        self.config = env.config
        self.saved_grasp = saved_grasp
        self.frame_dt = env.frame_dt
        self.sim_time = 0.0
        self.ik = ik
        self.controller = controller
        self.left_controller = left_controller
        block_xy, block_yaw = self.config.block_xy, self.config.block_yaw
        # Newton 在合并固定刚体时可能把掌心力传感器合并到 right_base_link；
        # 此时使用掌心在手掌基座坐标系中的近似偏移。
        try:
            self.ee_body = self.env.find_body("right_palm_force_sensor")
            self.tcp_offset = wp.vec3(*RIGHT_HAND_TCP_OFFSET.astype(np.float32))
        except StopIteration:
            # Newton 的 fixed-joint 合并会省略 palm_force_sensor 和 right_base_link，
            # 因此回退到 wrist_yaw_link，并使用 MuJoCo 中测得的掌心相对偏移。
            self.ee_body = self.env.find_body("right_wrist_yaw_link")
            wrist = self.ik.model.body("right_wrist_yaw_link").id
            palm = self.ik.model.body("right_palm_force_sensor").id
            rotation = self.ik.data.xmat[wrist].reshape(3, 3)
            offset = rotation.T @ (self.ik.data.xpos[palm] - self.ik.data.xpos[wrist])
            self.tcp_offset = wp.vec3(*offset.astype(np.float32))
        self.perception = perception if perception is not None else GroundTruthObjectPose()

        # 与环境中的物块中心高度保持一致：底面正好落在桌面上。
        block_z = self.config.table_top_height + self.config.block_size[2] * 0.5
        object_quaternion = yaw_quaternion(block_yaw)
        estimate = self.perception.estimate(
            (block_xy[0], block_xy[1], block_z),
            object_quaternion,
        )
        self.object_pose = estimate
        self.object_initial_z = block_z
        p = estimate.position.astype(np.float64)
        object_rotation = yaw_rotation(block_yaw)
        self.grasp_quaternion = quaternion_multiply(object_quaternion, self.saved_grasp.wrist_quaternion_in_object)
        # JSON 中的 wrist_in_object 就是用户确认过的抓取位，不是预抓取位。
        # 预抓取沿“掌心指向手基座”的方向退出，随后直线接近该完整 6D 腕姿。
        self.grasp = p + object_rotation @ self.saved_grasp.wrist_position_in_object
        retreat_in_object = self.saved_grasp.hand_base_position_in_object - self.saved_grasp.wrist_position_in_object
        retreat_in_object /= np.linalg.norm(retreat_in_object)
        self.pregrasp_approach_distance = self.saved_grasp.pregrasp_clearance_m
        self.pregrasp = self.grasp + object_rotation @ (retreat_in_object * self.pregrasp_approach_distance)
        # 按老师给出的动态方案让腕部目标上升 10 cm。完整机器人首个
        # 验收要求物块至少离桌 2 cm 并持续保持 1.5 秒；独立动态手的
        # 完整手臂采用保守的 5 cm 带载规划；10 cm 极限验证由
        # scripts/mujoco_mocap_grasp.py 的独立动态手场景保留。
        self.requested_lift_height = 0.050
        self.required_lift_height = 0.020
        self.lift = self.grasp + np.array([0.0, 0.0, self.requested_lift_height])
        pregrasp_joint_margin, ik_pre = self._solve_pose_target(self.pregrasp, self.grasp_quaternion)
        if not ik_pre.success:
            raise RuntimeError(f"示教预抓取 IK 失败，位置误差={ik_pre.error_m:.4f} m")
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
        self.finger_effort_indices = self._find_finger_effort_indices()
        self.open_fingers = self._finger_targets(closed=False)
        self.closed_fingers = self._finger_targets(closed=True)
        # Small angular preload adds grip after geometric contact. Actual motor
        # torque is still bounded by the official 10 N m limit on every joint.
        self.grip_preload_by_index = {
            index: (0.06 if "thumb" in name else 0.03) for name, index in self.finger_q_indices.items()
        }
        self.grip_preload_duration = 0.3
        self.grip_fingers = {
            index: value + self.grip_preload_by_index[index] for index, value in self.closed_fingers.items()
        }
        self._assign_finger_targets(self.open_fingers)

        self.phase = GraspPhase.PREGRASP
        self.phase_time = 0.0
        self.phase_durations = {
            GraspPhase.PREGRASP: 2.0,
            GraspPhase.APPROACH: 2.5,
            GraspPhase.CLOSE: 3.0,
            GraspPhase.LIFT: 2.0,
            GraspPhase.HOLD: 1.5,
        }
        self.finger_close_duration = 1.5
        # 只有 TCP 真正到达抓取位姿，才允许手指闭合；不再用超时强行闭合。
        self.pregrasp_position_tolerance = 0.025
        self.grasp_position_tolerance = 0.025
        self.grasp_joint_tolerance = np.deg2rad(5.0)
        self.close_wrist_motion_limit = np.deg2rad(6.0)
        self.grasp_confirmed = False
        self.contact_stable_frames = 0
        # 两项都按真实时间定义，避免修改控制频率后门控时长改变。
        self.required_contact_stable_frames = max(1, round(0.2 / self.frame_dt))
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
        self.lift_contact_ready = False
        self.lift_contact_loss_frames = 0
        self.allowed_lift_contact_loss_frames = max(1, round(0.2 / self.frame_dt))
        self._reported_contact_wait = False
        self._reported_lift_wait = False
        self._reported_done_drop = False
        self._reported_done_stability = False
        self.done_low_lift_frames = 0
        # 接触求解会让物块高度在门限附近有毫米级瞬时振荡。只有连续
        # 0.5 秒低于门限才视为真正滑落，避免用单帧采样推翻保持结果。
        self.allowed_done_low_lift_frames = max(1, round(0.5 / self.frame_dt))
        self.done_min_lift = float("inf")
        self.close_wrist_reference = None
        self.wrist_compact_indices = np.array(
            [self.controller.compact_index_by_name[name] for name in RIGHT_ARM_JOINTS if "wrist_" in name],
            dtype=np.int32,
        )
        self.phase_goal = self.pregrasp_q
        self.controller.set_goal(self.phase_goal, self.env.state_0.joint_q.numpy())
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
            f"{np.array2string(self.saved_grasp.wrist_position_in_object, precision=4)} m"
        )
        print(
            f"预抓取世界坐标={np.array2string(self.pregrasp, precision=4)} m，"
            f"沿示教接近方向移动={self.pregrasp_approach_distance * 1000:.1f} mm"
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
        active_names = {
            "right_thumb_1_joint",
            "right_thumb_2_joint",
            "right_index_1_joint",
            "right_middle_1_joint",
            "right_ring_1_joint",
            "right_little_1_joint",
        }
        indices = {}
        starts = self.env.model.joint_q_start.numpy()
        for joint_index, label in enumerate(self.env.model.joint_label):
            name = label.split("/")[-1]
            if name in active_names:
                indices[name] = int(starts[joint_index])
        return indices

    def _find_finger_effort_indices(self) -> dict[str, int]:
        """返回六个主动指关节在 joint_f 中的单自由度索引。"""

        active_names = set(self.finger_q_indices)
        indices = {}
        starts = self.env.model.joint_qd_start.numpy()
        for joint_index, label in enumerate(self.env.model.joint_label):
            name = label.split("/")[-1]
            if name in active_names:
                indices[name] = int(starts[joint_index])
        return indices

    def _finger_targets(self, *, closed: bool) -> dict[int, float]:
        """生成示教预张手型或稳定闭合手型。"""

        targets = {}
        for name, index in self.finger_q_indices.items():
            if closed:
                targets[index] = self.saved_grasp.closed_fingers.get(name, 0.0)
            else:
                targets[index] = self.saved_grasp.open_fingers.get(name, 0.0)
        return targets

    def _assign_finger_targets(self, targets: dict[int, float]) -> None:
        q_target = self.env.control.joint_target_q.numpy()
        for index, value in targets.items():
            if 0 <= index < len(q_target):
                q_target[index] = value
        self.env.control.joint_target_q.assign(q_target)

    def _assign_finger_grip_effort(self, scale: float) -> None:
        """施加平衡的小屈曲力矩，接触变化后仍维持法向夹持力。"""

        scale = float(np.clip(scale, 0.0, 1.0))
        joint_f = self.env.control.joint_f.numpy()
        for name, index in self.finger_effort_indices.items():
            joint_f[index] = scale * (2.0 if "thumb" in name else 1.0)
        self.env.control.joint_f.assign(joint_f)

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
        face_samples: dict[str, dict[tuple[int, int], list]] = {digit: {} for digit in digits}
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

        # 示教抓姿可能绕物块 Z 轴旋转，因此夹持轴不能写死为 X。自动在
        # 物块局部 X/Y 两个轴上寻找“拇指一侧、四根长指严格相反一侧”。
        # 顶底面、同侧面和相邻面仍然不能通过门控。
        self.contact_side_separation = 0.0
        self.opposing_contact_face = "none"
        opposite_sides = False
        load_bearing_sides = False
        for axis, axis_name in ((0, "X"), (1, "Y")):
            for thumb_sign in (-1, 1):
                thumb_face = (axis, thumb_sign)
                finger_face = (axis, -thumb_sign)
                if thumb_face not in face_samples["thumb"]:
                    continue
                contacting_fingers = [digit for digit in digits[1:] if finger_face in face_samples[digit]]
                if len(contacting_fingers) < 3:
                    continue
                thumb_points = face_samples["thumb"][thumb_face]
                finger_points = [
                    contact for digit in contacting_fingers for contact in face_samples[digit][finger_face]
                ]
                thumb_side = float(np.mean([c.block_local_point[axis] for c in thumb_points]))
                finger_side = float(np.mean([c.block_local_point[axis] for c in finger_points]))
                separation = abs(thumb_side - finger_side)
                if separation > self.contact_side_separation:
                    self.contact_side_separation = separation
                    self.opposing_contact_face = f"{axis_name}:{thumb_sign:+d}/{-thumb_sign:+d}"
                separated = separation >= 0.025
                load_bearing_sides = load_bearing_sides or separated
                opposite_sides = opposite_sides or (separated and len(contacting_fingers) == 4)

        self.opposing_contact_ready = all(self.digit_contacts.values()) and opposite_sides
        self.lift_contact_ready = self.digit_contacts["thumb"] and load_bearing_sides
        if self.opposing_contact_ready:
            self.contact_stable_frames += 1
        else:
            self.contact_stable_frames = 0

    def _wrist_motion_from_close_start(self) -> float:
        if self.close_wrist_reference is None:
            return np.inf
        current = self.env.state_0.joint_q.numpy()[self.controller.q_indices]
        return float(
            np.max(np.abs(current[self.wrist_compact_indices] - self.close_wrist_reference[self.wrist_compact_indices]))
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
            if self.grasp_confirmed and contact_ready and wrist_motion <= self.close_wrist_motion_limit:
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
            if not self.lift_contact_ready:
                lift_tcp_error = self._tcp_target_error(self.lift)
                lift_joint_error = self._arm_joint_error()
                max_achieved_lift = self.max_lift_z - self.object_initial_z
                # 抬升途中失去夹持时，回到原抓取高度重新稳定闭合；绝不让
                # 手臂继续空抬，也绝不把物块绑定到手上。
                self.phase = GraspPhase.CLOSE
                self.phase_goal = self.grasp_q
                self.controller.set_goal(self.phase_goal, self.env.state_0.joint_q.numpy())
                self.phase_time = self.phase_durations[GraspPhase.CLOSE]
                self.contact_stable_frames = 0
                self.lift_contact_loss_frames = 0
                self._reported_contact_wait = False
                print(
                    "抬升中对向接触丢失：停止抬升，回到抓取位重新稳定夹持；"
                    f"物块当前抬升={(self.current_object_z - self.object_initial_z) * 1000:.1f} mm，"
                    f"历史最大抬升={max_achieved_lift * 1000:.1f} mm，"
                    f"TCP抬升目标误差={lift_tcp_error * 1000:.1f} mm，"
                    f"最大关节误差={np.rad2deg(lift_joint_error):.1f}°"
                )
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
            self.phase = GraspPhase.HOLD
            self.phase_goal = self.lift_q
            self.controller.set_goal(self.phase_goal, self.env.state_0.joint_q.numpy())
            print(f"物块已离桌 {achieved_lift * 1000:.1f} mm，开始保持 1.5 秒")
        elif self.phase is GraspPhase.HOLD:
            achieved_lift = self.current_object_z - self.object_initial_z
            # 抬升 IK 是规划目标，带载后实际关节会存在小的稳态偏差。
            # 若 DONE 继续追赶理论 IK，残余误差会持续激励手臂摆动。切换
            # 瞬间把当前动态姿态锁为悬停目标，随后 PD 的速度项负责制动，
            # 重力补偿继续承载；这里仅更新控制目标，不改写任何 qpos。
            current_joint_q = self.env.state_0.joint_q.numpy()
            current_arm_q = current_joint_q[self.controller.q_indices].copy()
            lift_tracking_error = float(np.max(np.abs(current_arm_q - self.controller.goal_q)))
            hold_joint_positions = {
                name: float(current_arm_q[index]) for name, index in self.controller.compact_index_by_name.items()
            }
            self.controller.set_goal(hold_joint_positions, current_joint_q)
            self.phase = GraspPhase.DONE
            self.finished = True
            self.success = achieved_lift >= self.required_lift_height
            print(
                f"抓取结果: {'成功' if self.success else '未成功'}，"
                f"保持后抬升={achieved_lift * 1000:.1f} mm，"
                f"物块最大高度={self.max_lift_z:.3f} m；"
                f"锁定当前关节姿态（切换前最大跟踪误差="
                f"{np.rad2deg(lift_tracking_error):.1f}°）"
            )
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
            self.controller.update(phase, self.frame_dt)
            self.left_controller.sync_state(self.env.state_0)
            self.left_controller.update(0.0, self.frame_dt)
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
                self._assign_finger_grip_effort(0.0)
                close_phase = min(self.phase_time / max(self.finger_close_duration, 1.0e-6), 1.0)
                self._assign_finger_closure(close_phase)
            elif self.phase is GraspPhase.LIFT:
                effort_phase = min(self.phase_time / 0.5, 1.0)
                effort_blend = effort_phase * effort_phase * (3.0 - 2.0 * effort_phase)
                self._assign_finger_grip_effort(effort_blend)
                # 抬升时持续维持闭合目标，依靠关节力和摩擦承载物块。
                preload_phase = min(self.phase_time / max(self.grip_preload_duration, 1.0e-6), 1.0)
                preload_blend = preload_phase * preload_phase * (3.0 - 2.0 * preload_phase)
                self._assign_finger_targets(
                    {
                        index: self.closed_fingers[index] + preload_blend * self.grip_preload_by_index[index]
                        for index in self.closed_fingers
                    }
                )
            elif self.phase is GraspPhase.HOLD:
                self._assign_finger_grip_effort(1.0)
                self._assign_finger_targets(self.grip_fingers)
            else:
                self._assign_finger_grip_effort(0.0)
            self.env.step_physics()
            if self.phase in (GraspPhase.CLOSE, GraspPhase.LIFT, GraspPhase.HOLD):
                self._update_grasp_contacts()
            if self.phase is GraspPhase.LIFT:
                if self.lift_contact_ready:
                    self.lift_contact_loss_frames = 0
                else:
                    self.lift_contact_loss_frames += 1
                    if self.lift_contact_loss_frames > self.allowed_lift_contact_loss_frames:
                        # 连续若干帧无对向接触才回退，滤掉碰撞检测的单帧抖动。
                        self._next_phase()
            block_pose = self.env.state_0.body_q.numpy()[self.env.block_body]
            self.current_object_z = float(block_pose[2])
            self.max_lift_z = max(self.max_lift_z, float(block_pose[2]))
            self.phase_time += self.frame_dt
            if self.phase_time >= duration:
                # 预抓取未到位时绝不下降；抓取位未到位时绝不闭合。
                if self.phase is GraspPhase.PREGRASP:
                    tcp_error = self._tcp_target_error(self.pregrasp)
                    joint_error = self._arm_joint_error()
                    if tcp_error <= self.pregrasp_position_tolerance and joint_error <= self.grasp_joint_tolerance:
                        print(
                            f"预抓取已到位，TCP误差={tcp_error * 1000:.1f} mm，"
                            f"最大关节误差={np.rad2deg(joint_error):.1f}°，开始沿示教方向接近"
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
                    if tcp_error <= self.grasp_position_tolerance and joint_error <= self.grasp_joint_tolerance:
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
            # DONE 不是“停止控制”：持续计算抬升位姿的阻抗力矩、双臂
            # 重力补偿并维持闭指。否则上一帧的固定力矩会随姿态变化而
            # 失配，表现为手臂在空中摆动甚至把物块甩落。
            self.controller.sync_state(self.env.state_0)
            self.controller.update(1.0, self.frame_dt)
            self.left_controller.sync_state(self.env.state_0)
            self.left_controller.update(0.0, self.frame_dt)
            self._assign_finger_grip_effort(1.0)
            self._assign_finger_targets(self.grip_fingers)
            self.env.step_physics()
            self._update_grasp_contacts()
            block_pose = self.env.state_0.body_q.numpy()[self.env.block_body]
            self.current_object_z = float(block_pose[2])
            self.max_lift_z = max(self.max_lift_z, self.current_object_z)
            done_lift = self.current_object_z - self.object_initial_z
            self.done_min_lift = min(self.done_min_lift, done_lift)
            if done_lift < self.required_lift_height:
                self.done_low_lift_frames += 1
            else:
                self.done_low_lift_frames = 0
            if self.success and self.done_low_lift_frames >= self.allowed_done_low_lift_frames:
                self.success = False
                if not self._reported_done_drop:
                    print(
                        "DONE 持续悬停失败："
                        f"物块连续 {self.done_low_lift_frames * self.frame_dt:.2f} 秒"
                        f"低于 {self.required_lift_height * 1000:.1f} mm，"
                        f"当前高度={done_lift * 1000:.1f} mm"
                    )
                    self._reported_done_drop = True
            self.phase_time += self.frame_dt
            if self.phase_time >= 2.0 and not self._reported_done_stability:
                print(
                    "DONE 悬停 2.0 秒："
                    f"当前抬升={done_lift * 1000:.1f} mm，"
                    f"最低抬升={self.done_min_lift * 1000:.1f} mm，"
                    f"对向承载接触={'有' if self.lift_contact_ready else '无'}，"
                    f"结果={'成功' if self.success else '失败'}"
                )
                self._reported_done_stability = True
        self.sim_time = self.env.sim_time
