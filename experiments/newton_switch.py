"""墙面开关场景实验入口。

MuJoCo 负责随机目标的右臂位置 IK，Newton 负责 H1_2 动力学和 PD 跟踪。
当前阶段只验证“手能到达墙前随机点”，暂不执行拨动开关。
"""

from __future__ import annotations

import csv
from pathlib import Path

import newton.examples
import numpy as np
import warp as wp

from h1_2_scene.controllers.ftp_constants import LEFT_ARM_JOINTS, RIGHT_ARM_JOINTS, RIGHT_HAND_TCP_OFFSET
from h1_2_scene.controllers.ik import MuJoCoRightArmIK
from h1_2_scene.controllers.newton_arm import NewtonArmController
from h1_2_scene.envs.newton_switch import H12_MJCF_PATH, H12WallSwitchEnv, WallSwitchSceneConfig
from h1_2_scene.runtime.newton_view import NewtonSceneView
from h1_2_scene.tasks.newton_reach import NewtonReachTask


class WallSwitchExperiment:
    def __init__(self, viewer, args) -> None:
        self.config = WallSwitchSceneConfig()
        self.env = H12WallSwitchEnv(
            RIGHT_ARM_JOINTS + LEFT_ARM_JOINTS,
            config=self.config,
            enable_contacts=args.enable_contacts,
        )
        self.viewer = viewer
        self.scene_view = NewtonSceneView(self.env, viewer, position=(2.5, -3.8, 2.2), pitch=-10.0)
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

        self.task = NewtonReachTask(
            self.env,
            self.arm_controller,
            self.left_controller,
            self.targets,
            self.ee_body,
            self.tcp_offset_wp,
            self.hold_time,
        )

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
            print(
                f"  目标 {index}: ({p[0]:+.3f}, {p[1]:+.3f}, {p[2]:+.3f}) m, IK={item['mujoco_ik_error_m'] * 1000:.2f} mm"
            )
        return targets

    def step(self):
        previous_results = len(self.task.results)
        self.task.step()
        self.sim_time = self.task.sim_time
        self.actual_tcp_point.assign([wp.vec3(*self.task.actual_tcp)])
        index = min(self.task.current_target, len(self.targets) - 1)
        self.active_target_point.assign([wp.vec3(*self.targets[index]["target"])])
        if len(self.task.results) != previous_results:
            self._write_metrics()
            if self.task.completed:
                print(f"Experiment complete: {self.metrics_path.resolve()}")

    def _write_metrics(self) -> None:
        self.metrics_path.parent.mkdir(parents=True, exist_ok=True)
        with self.metrics_path.open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(self.task.results[0].keys()))
            writer.writeheader()
            writer.writerows(self.task.results)

    def render(self) -> None:
        self.scene_view.begin()
        self.viewer.log_points("switch/all_targets", self.all_target_points, radii=0.018, colors=self.all_target_colors)
        self.viewer.log_points(
            "switch/active_target", self.active_target_point, radii=0.032, colors=self.active_target_colors
        )
        self.viewer.log_points("switch/right_hand_tcp", self.actual_tcp_point, radii=0.022, colors=self.tcp_colors)
        self.viewer.log_lines(
            "switch/tracking_error", self.actual_tcp_point, self.active_target_point, colors=self.error_line_colors
        )
        self.viewer.log_scalar("switch/tracking_error_m", self.task.last_error)
        self.viewer.log_scalar("switch/target_index", self.task.current_target)
        self.scene_view.end()

    def test_final(self) -> None:
        if self.task.results:
            assert all(np.isfinite(row["final_error_m"]) for row in self.task.results)

    @staticmethod
    def create_parser():
        parser = newton.examples.create_parser()
        parser.add_argument("--target-count", type=int, default=5, help="墙前随机可达目标数量。")
        parser.add_argument("--target-hold", type=float, default=2.0, help="每个目标的跟踪时间（秒）。")
        parser.add_argument("--seed", type=int, default=11, help="随机种子。")
        parser.add_argument("--metrics-path", default="outputs/switch_tracking.csv", help="结果 CSV 路径。")
        parser.add_argument("--enable-contacts", action="store_true", help="启用墙体和机器人接触。")
        parser.set_defaults(num_frames=600)
        return parser


if __name__ == "__main__":
    parser = WallSwitchExperiment.create_parser()
    viewer, args = newton.examples.init(parser)
    newton.examples.run(WallSwitchExperiment(viewer, args), args)
