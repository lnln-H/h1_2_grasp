"""FTP grasp experiment: scene sampling, dependency wiring, and metrics UI."""

from __future__ import annotations

import newton.examples
import numpy as np

from h1_2_scene.controllers.ftp_constants import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS
from h1_2_scene.controllers.ik import MuJoCoRightArmIK
from h1_2_scene.controllers.newton_arm import NewtonArmController
from h1_2_scene.envs.newton_grasp import H12_MJCF_PATH, GraspSceneConfig, H12GraspEnv
from h1_2_scene.paths import DEFAULT_GRASP_POSE
from h1_2_scene.poses import load_grasp_pose
from h1_2_scene.runtime.newton_view import NewtonSceneView
from h1_2_scene.tasks.newton_grasp import GraspPhase, NewtonGraspTask


class GraspExperiment:
    def __init__(self, viewer, args):
        self.viewer = viewer
        saved_grasp = load_grasp_pose(args.grasp_pose)
        self.rng = np.random.default_rng(args.seed)
        # 默认使用经过完整 6D IK 验证的桌面布置。显式要求随机化时，才在
        # 它附近加入小扰动；不能回到旧版只保证三维位置可达的区域。
        nominal_xy = saved_grasp.recommended_block_xy
        nominal_yaw = saved_grasp.recommended_block_yaw_rad
        if args.randomize_block:
            jitter = args.block_position_jitter_m
            block_xy = (
                float(nominal_xy[0] + self.rng.uniform(-jitter, jitter)),
                float(nominal_xy[1] + self.rng.uniform(-jitter, jitter)),
            )
            block_yaw = float(
                nominal_yaw + np.deg2rad(self.rng.uniform(-args.block_yaw_range_deg, args.block_yaw_range_deg))
            )
        else:
            block_xy = nominal_xy
            block_yaw = nominal_yaw
        # 抓取实验使用更接近真实小物块的尺寸；旧桌面场景的尺寸不改。
        # 物块尺寸与当前 H1_2 灵巧手的指间距匹配，先验证稳定抓取。
        self.config = GraspSceneConfig(
            block_xy=block_xy,
            block_size=tuple(float(value) for value in saved_grasp.object_size),
            block_yaw=block_yaw,
        )
        self.env = H12GraspEnv(
            RIGHT_ARM_JOINTS + LEFT_ARM_JOINTS,
            config=self.config,
            enable_contacts=True,
            sim_substeps=args.sim_substeps,
        )
        self.scene_view = NewtonSceneView(self.env, viewer)
        self.frame_dt = self.env.frame_dt
        self.sim_time = 0.0
        self.ik = MuJoCoRightArmIK(H12_MJCF_PATH, self.config.robot_position)
        self.controller = NewtonArmController(
            self.env.model,
            self.env.control,
            self.env.state_0,
            # 50 Hz 下实测 100/25 阻尼过大且存在明显稳态误差；150/15
            # 能在不直接改写关节位置的前提下稳定进入 6D 抓取位。
            kp=150.0,
            kd=15.0,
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
        self.task = NewtonGraspTask(self.env, self.ik, self.controller, self.left_controller, saved_grasp)

    def step(self):
        self.task.step()
        self.sim_time = self.task.sim_time

    def render(self) -> None:
        task = self.task
        self.scene_view.begin()
        self.viewer.log_scalar("grasp/phase", float(task.phase.value))
        self.viewer.log_scalar("grasp/object_height_m", task.current_object_z)
        if task.phase is GraspPhase.PREGRASP:
            target = task.pregrasp
        elif task.phase in (GraspPhase.LIFT, GraspPhase.HOLD, GraspPhase.DONE):
            target = task.lift
        else:
            target = task.grasp
        self.viewer.log_scalar("grasp/tcp_target_error_m", task._tcp_target_error(target))
        self.viewer.log_scalar("grasp/max_joint_error_deg", np.rad2deg(task._arm_joint_error()))
        self.viewer.log_scalar("grasp/thumb_contacts", task.thumb_contact_count)
        self.viewer.log_scalar("grasp/finger_contacts", task.finger_contact_count)
        for digit, detected in task.digit_contacts.items():
            self.viewer.log_scalar(f"grasp/contact_{digit}", float(detected))
        self.viewer.log_scalar("grasp/contact_stable_frames", task.contact_stable_frames)
        self.viewer.log_scalar("grasp/opposing_contact", float(task.opposing_contact_ready))
        self.viewer.log_scalar("grasp/lift_contact", float(task.lift_contact_ready))
        self.viewer.log_scalar("grasp/contact_side_separation_m", task.contact_side_separation)
        self.viewer.log_scalar("grasp/lift_height_m", task.current_object_z - task.object_initial_z)
        self.scene_view.end()

    def test_final(self):
        assert self.task.finished and self.task.success

    @staticmethod
    def create_parser():
        parser = newton.examples.create_parser()
        parser.add_argument("--seed", type=int, default=21, help="随机物块位置种子。")
        parser.add_argument(
            "--block-yaw-range-deg",
            type=float,
            default=5.0,
            help="启用随机化后，物块相对已验证偏航的扰动范围（±角度）。",
        )
        parser.add_argument(
            "--randomize-block",
            action="store_true",
            help="在已验证的 6D 可达布置附近随机化物块。",
        )
        parser.add_argument(
            "--block-position-jitter-m",
            type=float,
            default=0.01,
            help="启用随机化后，物块 XY 位置的最大扰动。",
        )
        parser.add_argument(
            "--sim-substeps",
            type=int,
            default=10,
            help="每个 50 Hz 控制周期的物理子步数；默认 10，即 500 Hz 物理。",
        )
        parser.add_argument("--grasp-pose", type=str, default=str(DEFAULT_GRASP_POSE), help="FTP grasp JSON path")
        # 预留足够帧数给到位门控；CPU 上只是运行更慢，不改变仿真时间尺度。
        parser.set_defaults(num_frames=1000, enable_contacts=True)
        return parser


def main():
    viewer, args = newton.examples.init(GraspExperiment.create_parser())
    newton.examples.run(GraspExperiment(viewer, args), args)


if __name__ == "__main__":
    main()
