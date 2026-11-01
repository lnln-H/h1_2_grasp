"""Track a sequence of reachable targets without rendering or CSV output."""

import numpy as np


class NewtonReachTask:
    def __init__(self, env, controller, left_controller, targets, ee_body, tcp_offset, hold_time):
        if not targets:
            raise ValueError("At least one reach target is required")
        self.env = env
        self.arm_controller = controller
        self.left_controller = left_controller
        self.targets = targets
        self.ee_body, self.tcp_offset_wp = ee_body, tcp_offset
        self.hold_time, self.frame_dt = hold_time, env.frame_dt
        self.sim_time = env.sim_time
        self.actual_tcp = env.tcp_position(ee_body, tcp_offset)
        self.current_target = 0
        self.target_elapsed = 0.0
        self.errors: list[float] = []
        self.results: list[dict] = []
        self.last_error = 0.0
        self.completed = False
        self.arm_controller.set_goal(self.targets[0]["joint_positions"], self.env.state_0.joint_q.numpy())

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
            self.actual_tcp = actual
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
        print(
            f"目标 {self.current_target}: 最终误差={result['final_error_m'] * 1000:.1f} mm, 稳定 RMS={result['settled_rms_m'] * 1000:.1f} mm"
        )

        self.current_target += 1
        self.target_elapsed = 0.0
        self.errors = []
        if self.current_target >= len(self.targets):
            self.completed = True
            return
        next_target = self.targets[self.current_target]
        self.arm_controller.set_goal(next_target["joint_positions"], self.env.state_0.joint_q.numpy())
