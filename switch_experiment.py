"""墙面开关场景实验入口。

MuJoCo 负责随机目标的右臂位置 IK，Newton 负责 H1_2 动力学和 PD 跟踪。
当前阶段只验证“手能到达墙前随机点”，暂不执行拨动开关。
"""

from __future__ import annotations

import csv
from pathlib import Path

import numpy as np
import warp as wp

import newton.examples

from robot_controller import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, RIGHT_HAND_TCP_OFFSET, MuJoCoRightArmIK, NewtonArmController
from wall_switch_env import H12WallSwitchEnv, H12_MJCF_PATH, WallSwitchSceneConfig


class WallSwitchExperiment:
    """组织墙面开关环境、MuJoCo IK 和 Newton PD 控制。"""

    def __init__(self, viewer, args) -> None:
        self.config = WallSwitchSceneConfig()
        self.env = H12WallSwitchEnv(
            viewer,
            RIGHT_ARM_JOINTS + LEFT_ARM_JOINTS,
            config=self.config,
            enable_contacts=args.enable_contacts,
        )
        self.viewer = viewer
        self.frame_dt = self.env.frame_dt
        self.sim_time = 0.0
        self.hold_time = args.target_hold
        self.metrics_path = Path(args.metrics_path)
        self.rng = np.random.default_rng(args.seed)

        self.ik = MuJoCoRightArmIK(H12_MJCF_PATH, self.config.robot_position)
        self.arm_controller = NewtonArmController(self.env.model, self.env.control, self.env.state_0)
        self.left_controller = NewtonArmController(
            self.env.model, self.env.control, self.env.state_0, joint_names=LEFT_ARM_JOINTS, kp=60.0, kd=18.0
        )
        self.ee_body = self.env.find_body("right_wrist_yaw_link")
        self.tcp_offset_wp = wp.vec3(*RIGHT_HAND_TCP_OFFSET.astype(np.float32))

        self.targets = self._generate_targets(args.target_count)
        if not self.targets:
            raise RuntimeError("MuJoCo IK 没有生成可达墙前目标")

        device = self.env.model.device
        self.all_target_points = wp.array(
            [wp.vec3(*item["target"]) for item in self.targets], dtype=wp.vec3, device=device
        )
        self.all_target_colors = wp.full(len(self.targets), wp.vec3(0.2, 0.8, 0.2), dtype=wp.vec3, device=device)
        self.active_target_colors = wp.full(1, wp.vec3(1.0, 0.15, 0.05), dtype=wp.vec3, device=device)
        self.tcp_colors = wp.full(1, wp.vec3(0.1, 0.4, 1.0), dtype=wp.vec3, device=device)
        self.error_line_colors = wp.full(1, wp.vec3(1.0, 0.8, 0.1), dtype=wp.vec3, device=device)
        self.active_target_point = wp.array([wp.vec3(*self.targets[0]["target"])], dtype=wp.vec3, device=device)
        initial_tcp = self.env.tcp_position(self.ee_body, self.tcp_offset_wp)
        self.actual_tcp_point = wp.array([wp.vec3(*initial_tcp)], dtype=wp.vec3, device=device)

        self.current_target = 0
        self.target_elapsed = 0.0
        self.errors: list[float] = []
        self.results: list[dict] = []
        self.last_error = 0.0
        self.completed = False
        self.arm_controller.set_goal(self.targets[0]["joint_positions"], self.env.state_0.joint_q.numpy())

    def _generate_targets(self, count: int) -> list[dict]:
        """在墙前空间随机采样，并用 MuJoCo IK 过滤不可达目标。"""

        targets = []
        seed = None
        for _ in range(max(50, count * 20)):
            if len(targets) >= count:
                break
            target = np.array(
                [
                    self.rng.uniform(-0.20, 0.25),
                    self.rng.uniform(-0.38, -0.04),
                    self.rng.uniform(1.05, 1.40),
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

        print(f"墙前 MuJoCo IK 生成 {len(targets)}/{count} 个可达目标")
        for index, item in enumerate(targets):
            p = item["target"]
            print(f"  目标 {index}: ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m, IK={item['mujoco_ik_error_m']*1000:.2f} mm")
        return targets

    def step(self) -> None:
        if not self.completed:
            move_time = max(1.0e-6, 0.50 * self.hold_time)
            phase = min(self.target_elapsed / move_time, 1.0)
            self.arm_controller.update(phase, self.env.sim_dt)
            self.left_controller.sync_state(self.env.state_0)
            self.left_controller.update(0.0, self.env.sim_dt)

        self.env.step_physics()
        # Newton 会在每个显示帧交换 state_0/state_1；控制器必须重新绑定
        # 当前状态，否则第二帧开始会一直读取上一帧的关节状态，表现为
        # 手臂不再向随机目标移动。
        self.arm_controller.sync_state(self.env.state_0)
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
        target_info = self.targets[self.current_target]
        target = target_info["target"]
        result = {
            "target_index": self.current_target,
            "target_x": float(target[0]),
            "target_y": float(target[1]),
            "target_z": float(target[2]),
            "mujoco_ik_error_m": float(target_info["mujoco_ik_error_m"]),
            "settled_rms_m": float(np.sqrt(np.mean(settled**2))),
            "final_error_m": float(errors[-1]),
            "max_error_m": float(errors.max()),
            "samples": len(errors),
        }
        self.results.append(result)
        self._write_metrics()
        print(f"目标 {self.current_target}: 最终误差={result['final_error_m']*1000:.1f} mm, 稳定 RMS={result['settled_rms_m']*1000:.1f} mm")

        self.current_target += 1
        self.target_elapsed = 0.0
        self.errors = []
        if self.current_target >= len(self.targets):
            self.completed = True
            print(f"墙面开关场景实验完成，结果保存到：{self.metrics_path.resolve()}")
            return
        next_target = self.targets[self.current_target]
        self.arm_controller.set_goal(next_target["joint_positions"], self.env.state_0.joint_q.numpy())
        self.active_target_point.assign([wp.vec3(*next_target["target"])])

    def _write_metrics(self) -> None:
        self.metrics_path.parent.mkdir(parents=True, exist_ok=True)
        with self.metrics_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(self.results[0].keys()))
            writer.writeheader()
            writer.writerows(self.results)

    def render(self) -> None:
        self.env.begin_render()
        self.viewer.log_points("switch/all_targets", self.all_target_points, radii=0.018, colors=self.all_target_colors)
        self.viewer.log_points("switch/active_target", self.active_target_point, radii=0.032, colors=self.active_target_colors)
        self.viewer.log_points("switch/right_hand_tcp", self.actual_tcp_point, radii=0.022, colors=self.tcp_colors)
        self.viewer.log_lines(
            "switch/tracking_error", self.actual_tcp_point, self.active_target_point, colors=self.error_line_colors
        )
        self.viewer.log_scalar("switch/tracking_error_m", self.last_error)
        self.viewer.log_scalar("switch/target_index", self.current_target)
        self.env.end_render()

    def test_final(self) -> None:
        if self.results:
            assert all(np.isfinite(row["final_error_m"]) for row in self.results)

    @staticmethod
    def create_parser():
        parser = newton.examples.create_parser()
        parser.add_argument("--target-count", type=int, default=5, help="墙前随机可达目标数量。")
        parser.add_argument("--target-hold", type=float, default=2.0, help="每个目标的跟踪时间（秒）。")
        parser.add_argument("--seed", type=int, default=11, help="随机种子。")
        parser.add_argument("--metrics-path", default="switch_tracking_results.csv", help="结果 CSV 路径。")
        parser.add_argument("--enable-contacts", action="store_true", help="启用墙体和机器人接触。")
        parser.set_defaults(num_frames=600)
        return parser


if __name__ == "__main__":
    parser = WallSwitchExperiment.create_parser()
    viewer, args = newton.examples.init(parser)
    newton.examples.run(WallSwitchExperiment(viewer, args), args)
