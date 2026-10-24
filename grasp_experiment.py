"""MuJoCo IK + Newton 仿真的随机目标实验入口。"""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np
import warp as wp

import newton.examples

from grasp_env import GraspSceneConfig, H12GraspEnv, H12_MJCF_PATH
from robot_controller import (
    RIGHT_ARM_JOINTS,
    RIGHT_HAND_TCP_OFFSET,
    MuJoCoRightArmIK,
    NewtonArmController,
)


class ReachExperiment:
    """组织环境、MuJoCo IK、Newton 控制器和精度统计。"""

    def __init__(self, viewer, args) -> None:
        self.config = GraspSceneConfig()
        self.env = H12GraspEnv(
            viewer,
            RIGHT_ARM_JOINTS,
            config=self.config,
            enable_contacts=args.enable_contacts,
        )
        self.viewer = viewer
        self.frame_dt = self.env.frame_dt
        self.sim_time = 0.0
        self.hold_time = args.target_hold
        self.metrics_path = Path(args.metrics_path)
        self.rng = np.random.default_rng(args.seed)

        # MuJoCo IK：这个求解器完全独立于 Newton。
        self.ik = MuJoCoRightArmIK(H12_MJCF_PATH, self.config.robot_position)
        # Newton 只接收 IK 给出的关节目标，负责动力学和控制跟踪。
        self.arm_controller = NewtonArmController(
            self.env.model,
            self.env.control,
            self.env.state_0,
        )

        self.ee_body = self.env.find_body("right_wrist_yaw_link")
        self.tcp_offset_wp = wp.vec3(*RIGHT_HAND_TCP_OFFSET.astype(np.float32))
        initial_tcp = self.env.tcp_position(self.ee_body, self.tcp_offset_wp)

        self.targets = self._generate_targets(args.target_count)
        if not self.targets:
            raise RuntimeError("MuJoCo IK 没有生成可达目标")

        self.all_target_points = wp.array(
            [wp.vec3(*item["target"]) for item in self.targets], dtype=wp.vec3, device=self.env.model.device
        )
        # Newton 1.7 的 OpenGL viewer 在更新 GPU 缓冲区时要求颜色也是 Warp 数组。
        # 显式创建颜色数组可以兼容默认 gl viewer 和无界面 viewer。
        self.all_target_colors = wp.full(
            len(self.targets), wp.vec3(0.2, 0.8, 0.2), dtype=wp.vec3, device=self.env.model.device
        )
        self.active_target_colors = wp.full(
            1, wp.vec3(1.0, 0.15, 0.05), dtype=wp.vec3, device=self.env.model.device
        )
        self.tcp_colors = wp.full(
            1, wp.vec3(0.1, 0.4, 1.0), dtype=wp.vec3, device=self.env.model.device
        )
        self.error_line_colors = wp.full(
            1, wp.vec3(1.0, 0.8, 0.1), dtype=wp.vec3, device=self.env.model.device
        )
        self.active_target_point = wp.array(
            [wp.vec3(*self.targets[0]["target"])], dtype=wp.vec3, device=self.env.model.device
        )
        self.actual_tcp_point = wp.array([wp.vec3(*initial_tcp)], dtype=wp.vec3, device=self.env.model.device)

        self.current_target = 0
        self.target_elapsed = 0.0
        self.errors = []
        self.results = []
        self.last_error = 0.0
        self.completed = False
        self.arm_controller.set_goal(
            self.targets[0]["joint_positions"], self.env.state_0.joint_q.numpy()
        )

    def _generate_targets(self, count: int) -> list[dict]:
        """随机采样点，用 MuJoCo IK 过滤不可达目标。"""

        targets = []
        seed = None
        max_attempts = max(50, count * 20)
        for _ in range(max_attempts):
            if len(targets) >= count:
                break
            target = np.array(
                [
                    self.rng.uniform(-0.18, 0.10),
                    self.rng.uniform(-0.30, -0.03),
                    self.rng.uniform(1.08, 1.34),
                ],
                dtype=np.float64,
            )
            result = self.ik.solve(target, seed=seed)
            if result.success:
                targets.append(
                    {
                        "target": target.astype(np.float32),
                        "joint_positions": result.joint_positions,
                        "mujoco_ik_error_m": result.error_m,
                        "ik_iterations": result.iterations,
                    }
                )
                seed = result.joint_positions

        print(f"MuJoCo IK 生成 {len(targets)}/{count} 个可达目标")
        for index, item in enumerate(targets):
            p = item["target"]
            print(
                f"  目标 {index}: ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m, "
                f"MuJoCo IK 误差={item['mujoco_ik_error_m']*1000:.2f} mm"
            )
        return targets

    def step(self) -> None:
        if not self.completed:
            # 前一半时间平滑移动，后一半保持目标并测量稳态误差。
            move_time = max(1.0e-6, 0.50 * self.hold_time)
            phase = min(self.target_elapsed / move_time, 1.0)
            self.arm_controller.update(phase, self.env.sim_dt)

        self.env.step_physics()

        if not self.completed:
            actual = self.env.tcp_position(self.ee_body, self.tcp_offset_wp)
            target = self.targets[self.current_target]["target"]
            self.last_error = float(np.linalg.norm(actual - target))
            self.errors.append(self.last_error)
            self.actual_tcp_point.assign([wp.vec3(*actual)])
            self.target_elapsed += self.frame_dt
            if self.target_elapsed + 1.0e-9 >= self.hold_time:
                self._finish_target()

        self.sim_time = self.env.sim_time

    def _finish_target(self) -> None:
        errors = np.asarray(self.errors, dtype=np.float64)
        settled = errors[max(0, int(0.75 * len(errors))) :]
        item = self.targets[self.current_target]
        target = item["target"]
        result = {
            "target_index": self.current_target,
            "target_x": float(target[0]),
            "target_y": float(target[1]),
            "target_z": float(target[2]),
            "mujoco_ik_error_m": float(item["mujoco_ik_error_m"]),
            "ik_iterations": int(item["ik_iterations"]),
            "whole_motion_rms_m": float(np.sqrt(np.mean(errors**2))),
            "settled_rms_m": float(np.sqrt(np.mean(settled**2))),
            "final_error_m": float(errors[-1]),
            "max_error_m": float(errors.max()),
            "samples": len(errors),
        }
        self.results.append(result)
        self._write_metrics()
        print(
            f"目标 {self.current_target}: 最终误差={result['final_error_m']*1000:.1f} mm, "
            f"稳定 RMS={result['settled_rms_m']*1000:.1f} mm"
        )

        self.current_target += 1
        self.target_elapsed = 0.0
        self.errors = []
        if self.current_target >= len(self.targets):
            self.completed = True
            print(f"实验完成，结果保存到：{self.metrics_path.resolve()}")
            return

        item = self.targets[self.current_target]
        self.arm_controller.set_goal(item["joint_positions"], self.env.state_0.joint_q.numpy())
        self.active_target_point.assign([wp.vec3(*item["target"])])

    def _write_metrics(self) -> None:
        self.metrics_path.parent.mkdir(parents=True, exist_ok=True)
        with self.metrics_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(self.results[0].keys()))
            writer.writeheader()
            writer.writerows(self.results)

    def render(self) -> None:
        self.env.begin_render()
        self.viewer.log_points(
            "experiment/all_targets", self.all_target_points, radii=0.018, colors=self.all_target_colors
        )
        self.viewer.log_points(
            "experiment/active_target", self.active_target_point, radii=0.032, colors=self.active_target_colors
        )
        self.viewer.log_points(
            "experiment/right_hand_tcp", self.actual_tcp_point, radii=0.022, colors=self.tcp_colors
        )
        self.viewer.log_lines(
            "experiment/tracking_error",
            self.actual_tcp_point,
            self.active_target_point,
            colors=self.error_line_colors,
            width=0.006,
        )
        self.viewer.log_scalar("tracking/position_error_m", self.last_error)
        self.viewer.log_scalar("tracking/target_index", self.current_target)
        self.env.end_render()

    def test_final(self) -> None:
        if self.results:
            assert all(np.isfinite(row["final_error_m"]) for row in self.results)

    @staticmethod
    def create_parser():
        parser = newton.examples.create_parser()
        parser.add_argument("--target-count", type=int, default=5, help="随机可达目标数量。")
        parser.add_argument("--target-hold", type=float, default=2.0, help="每个目标的跟踪时间（秒）。")
        parser.add_argument("--seed", type=int, default=7, help="随机种子。")
        parser.add_argument("--metrics-path", default="tracking_results.csv", help="实验结果 CSV 路径。")
        parser.add_argument(
            "--enable-contacts",
            action="store_true",
            help="启用桌面/物块接触并让物块成为动态刚体；自由空间测试默认关闭。",
        )
        parser.set_defaults(num_frames=600)
        return parser


if __name__ == "__main__":
    experiment_parser = ReachExperiment.create_parser()
    experiment_viewer, experiment_args = newton.examples.init(experiment_parser)
    newton.examples.run(ReachExperiment(experiment_viewer, experiment_args), experiment_args)
