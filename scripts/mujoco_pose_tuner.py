"""通用 MuJoCo 手/物块姿态调试器。

功能：
1. 导入任意 MJCF/XML；
2. 用滑条调 freejoint 的 XYZ/RPY；
3. 用滑条调所有 hinge/slide 关节；
4. 暂停编辑或运行物理，运行时固定手基座并用 PD 驱动手指；
5. 保存/载入 JSON 姿态，便于把调好的抓取姿态带回整机实验。
"""

from __future__ import annotations

import argparse
import json
import math
import threading
import time
import tkinter as tk
from pathlib import Path
from tkinter import filedialog, messagebox, ttk

import mujoco
import mujoco.viewer
import numpy as np

from h1_2_wbc.paths import ASSET_DIR, PROJECT_DIR

DEFAULT_XML = ASSET_DIR / "hand_grasp" / "right_debug_scene.xml"


def euler_xyz_to_quaternion(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """XYZ 欧拉角（弧度）转 MuJoCo wxyz 四元数。"""

    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    return np.array(
        (
            cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
        ),
        dtype=np.float64,
    )


def quaternion_to_euler_xyz(quaternion: np.ndarray) -> np.ndarray:
    """MuJoCo wxyz 四元数转 XYZ 欧拉角（弧度）。"""

    w, x, y, z = np.asarray(quaternion, dtype=np.float64)
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    sin_pitch = float(np.clip(2.0 * (w * y - z * x), -1.0, 1.0))
    pitch = math.asin(sin_pitch)
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return np.array((roll, pitch, yaw), dtype=np.float64)


def joint_name(model: mujoco.MjModel, joint_id: int) -> str:
    return mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_JOINT, joint_id) or f"joint_{joint_id}"


def relative_body_pose(
    model: mujoco.MjModel, data: mujoco.MjData, reference_body: int, body: int
) -> dict[str, list[float]]:
    """返回 body 在 reference_body 坐标系中的位置和四元数。"""

    reference_rotation = data.xmat[reference_body].reshape(3, 3)
    body_rotation = data.xmat[body].reshape(3, 3)
    relative_position = reference_rotation.T @ (data.xpos[body] - data.xpos[reference_body])
    relative_rotation = reference_rotation.T @ body_rotation
    relative_quaternion = np.empty(4, dtype=np.float64)
    mujoco.mju_mat2Quat(relative_quaternion, relative_rotation.reshape(9))
    return {
        "position": relative_position.tolist(),
        "quaternion_wxyz": relative_quaternion.tolist(),
    }


def find_joint(model: mujoco.MjModel, requested: str, keyword: str) -> int:
    """按显式名称或关键词寻找 freejoint。"""

    if requested:
        joint_id = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_JOINT, requested)
        if joint_id < 0:
            raise ValueError(f"XML 中没有关节：{requested}")
        if model.jnt_type[joint_id] != mujoco.mjtJoint.mjJNT_FREE:
            raise ValueError(f"{requested} 不是 freejoint")
        return joint_id
    candidates = [
        joint_id
        for joint_id in range(model.njnt)
        if model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_FREE and keyword in joint_name(model, joint_id).lower()
    ]
    if not candidates:
        raise ValueError(f"找不到名称包含 {keyword!r} 的 freejoint，请用命令行参数指定")
    return candidates[0]


class TunerState:
    """GUI 与 MuJoCo Viewer 线程之间的共享状态。"""

    def __init__(self, model: mujoco.MjModel, hand_joint: int, object_joint: int) -> None:
        self.model = model
        self.data = mujoco.MjData(model)
        pregrasp_key = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_KEY, "tuned_pregrasp")
        if pregrasp_key >= 0:
            mujoco.mj_resetDataKeyframe(model, self.data, pregrasp_key)
        mujoco.mj_forward(model, self.data)
        self.hand_joint = hand_joint
        self.object_joint = object_joint
        self.hand_qpos = int(model.jnt_qposadr[hand_joint])
        self.object_qpos = int(model.jnt_qposadr[object_joint])
        self.hand_dof = int(model.jnt_dofadr[hand_joint])
        self.object_dof = int(model.jnt_dofadr[object_joint])
        target_body = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "hand_target")
        self.hand_target_mocap = int(model.body_mocapid[target_body]) if target_body >= 0 else -1
        self.initial_qpos = self.data.qpos.copy()
        self.target_qpos = self.data.qpos.copy()
        self.mimics = [
            (int(model.eq_obj1id[e]), int(model.eq_obj2id[e]), model.eq_data[e, :5].copy())
            for e in range(model.neq)
            if model.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT
        ]
        followers = {slave for slave, _, _ in self.mimics}
        self.scalar_joint_ids = [
            joint_id
            for joint_id in range(model.njnt)
            if int(model.jnt_type[joint_id]) in (int(mujoco.mjtJoint.mjJNT_HINGE), int(mujoco.mjtJoint.mjJNT_SLIDE))
            and joint_id not in followers
        ]
        self.lock = threading.RLock()
        self.running = False
        self.stop_requested = False
        self.target_revision = 0
        self.object_revision = 0
        self.contacts = 0
        self.object_height = float(self.target_qpos[self.object_qpos + 2])
        self.sim_time = 0.0

    def update_target(self, qpos: np.ndarray, *, object_changed: bool = False) -> None:
        with self.lock:
            self.target_qpos[:] = qpos
            for slave, master, coefficients in self.mimics:
                value = self.target_qpos[self.model.jnt_qposadr[master]]
                self.target_qpos[self.model.jnt_qposadr[slave]] = sum(c * value**k for k, c in enumerate(coefficients))
            self.target_revision += 1
            if object_changed:
                self.object_revision += 1

    def reset(self) -> np.ndarray:
        with self.lock:
            self.target_qpos[:] = self.initial_qpos
            self.target_revision += 1
            self.object_revision += 1
            self.running = False
            return self.target_qpos.copy()


class PoseTunerGUI:
    def __init__(self, root: tk.Tk, state: TunerState, xml_path: Path, pose_path: Path) -> None:
        self.root = root
        self.state = state
        self.model = state.model
        self.xml_path = xml_path
        self.pose_path = pose_path
        self.scales: dict[str, tk.Scale] = {}
        self.status_var = tk.StringVar()
        self.run_var = tk.StringVar(value="运行物理")

        root.title("MuJoCo 手-物块姿态调试器")
        root.geometry("620x900")
        root.protocol("WM_DELETE_WINDOW", self.close)

        toolbar = ttk.Frame(root, padding=6)
        toolbar.pack(fill="x")
        ttk.Button(toolbar, textvariable=self.run_var, command=self.toggle_running).pack(side="left", padx=2)
        ttk.Button(toolbar, text="复位", command=self.reset).pack(side="left", padx=2)
        ttk.Button(toolbar, text="张开手", command=self.open_hand).pack(side="left", padx=2)
        ttk.Button(toolbar, text="闭合手", command=self.close_hand).pack(side="left", padx=2)
        ttk.Button(toolbar, text="保存姿态", command=self.save_pose).pack(side="left", padx=2)
        ttk.Button(toolbar, text="载入姿态", command=self.load_pose).pack(side="left", padx=2)

        ttk.Label(root, text=f"XML: {xml_path}", padding=(8, 2)).pack(fill="x")
        ttk.Label(root, textvariable=self.status_var, padding=(8, 2)).pack(fill="x")

        canvas = tk.Canvas(root, highlightthickness=0)
        scrollbar = ttk.Scrollbar(root, orient="vertical", command=canvas.yview)
        self.content = ttk.Frame(canvas, padding=8)
        self.content.bind("<Configure>", lambda _: canvas.configure(scrollregion=canvas.bbox("all")))
        canvas.create_window((0, 0), window=self.content, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)
        canvas.pack(side="left", fill="both", expand=True)
        scrollbar.pack(side="right", fill="y")
        canvas.bind_all("<MouseWheel>", lambda event: canvas.yview_scroll(-event.delta // 120, "units"))

        self._add_freejoint_controls("手基座位姿", state.hand_joint, "hand")
        self._add_freejoint_controls("物块位姿", state.object_joint, "object")
        self._add_scalar_joint_controls()
        self.root.after(100, self.refresh_status)

    def _add_scale(
        self,
        parent: ttk.Frame,
        key: str,
        label: str,
        value: float,
        lower: float,
        upper: float,
        resolution: float,
        callback,
    ) -> None:
        row = ttk.Frame(parent)
        row.pack(fill="x", pady=1)
        ttk.Label(row, text=label, width=24).pack(side="left")
        scale = tk.Scale(
            row,
            from_=lower,
            to=upper,
            resolution=resolution,
            orient="horizontal",
            length=340,
            showvalue=True,
        )
        scale.set(value)
        scale.configure(command=lambda raw: callback(float(raw)))
        scale.pack(side="left", fill="x", expand=True)
        self.scales[key] = scale

    def _add_freejoint_controls(self, title: str, joint_id: int, prefix: str) -> None:
        frame = ttk.LabelFrame(self.content, text=title, padding=6)
        frame.pack(fill="x", pady=5)
        qadr = int(self.model.jnt_qposadr[joint_id])
        with self.state.lock:
            position = self.state.target_qpos[qadr : qadr + 3].copy()
            rpy_deg = np.rad2deg(quaternion_to_euler_xyz(self.state.target_qpos[qadr + 3 : qadr + 7]))
        ranges = ((-0.6, 0.6), (-0.6, 0.6), (0.3, 1.6))
        for axis, value, limits in zip("xyz", position, ranges, strict=True):
            self._add_scale(
                frame,
                f"{prefix}_{axis}",
                f"{axis.upper()} (m)",
                float(value),
                limits[0],
                limits[1],
                0.001,
                lambda raw, p=prefix, a=axis: self.update_freejoint(p, a, raw),
            )
        for axis, value in zip(("roll", "pitch", "yaw"), rpy_deg, strict=True):
            self._add_scale(
                frame,
                f"{prefix}_{axis}",
                f"{axis} (deg)",
                float(value),
                -180.0,
                180.0,
                0.5,
                lambda raw, p=prefix, a=axis: self.update_freejoint(p, a, raw),
            )

    def _add_scalar_joint_controls(self) -> None:
        frame = ttk.LabelFrame(self.content, text="手指/标量关节", padding=6)
        frame.pack(fill="x", pady=5)
        for joint_id in self.state.scalar_joint_ids:
            name = joint_name(self.model, joint_id)
            qadr = int(self.model.jnt_qposadr[joint_id])
            limited = bool(self.model.jnt_limited[joint_id])
            lower, upper = self.model.jnt_range[joint_id] if limited else (-math.pi, math.pi)
            self._add_scale(
                frame,
                f"joint:{name}",
                name,
                float(self.state.target_qpos[qadr]),
                float(lower),
                float(upper),
                0.001,
                lambda raw, jid=joint_id: self.update_scalar_joint(jid, raw),
            )

    def _current_free_pose(self, prefix: str) -> tuple[np.ndarray, np.ndarray]:
        xyz = np.array([self.scales[f"{prefix}_{axis}"].get() for axis in "xyz"], dtype=np.float64)
        rpy = np.deg2rad([self.scales[f"{prefix}_{axis}"].get() for axis in ("roll", "pitch", "yaw")])
        return xyz, rpy

    def update_freejoint(self, prefix: str, _axis: str, _value: float) -> None:
        joint_id = self.state.hand_joint if prefix == "hand" else self.state.object_joint
        qadr = int(self.model.jnt_qposadr[joint_id])
        xyz, rpy = self._current_free_pose(prefix)
        with self.state.lock:
            qpos = self.state.target_qpos.copy()
        qpos[qadr : qadr + 3] = xyz
        qpos[qadr + 3 : qadr + 7] = euler_xyz_to_quaternion(*rpy)
        self.state.update_target(qpos, object_changed=prefix == "object")

    def update_scalar_joint(self, joint_id: int, value: float) -> None:
        qadr = int(self.model.jnt_qposadr[joint_id])
        with self.state.lock:
            qpos = self.state.target_qpos.copy()
        qpos[qadr] = value
        self.state.update_target(qpos)

    def _set_gui_from_qpos(self, qpos: np.ndarray) -> None:
        for prefix, joint_id in (("hand", self.state.hand_joint), ("object", self.state.object_joint)):
            qadr = int(self.model.jnt_qposadr[joint_id])
            for axis, value in zip("xyz", qpos[qadr : qadr + 3], strict=True):
                self.scales[f"{prefix}_{axis}"].set(float(value))
            rpy = np.rad2deg(quaternion_to_euler_xyz(qpos[qadr + 3 : qadr + 7]))
            for axis, value in zip(("roll", "pitch", "yaw"), rpy, strict=True):
                self.scales[f"{prefix}_{axis}"].set(float(value))
        for joint_id in self.state.scalar_joint_ids:
            name = joint_name(self.model, joint_id)
            self.scales[f"joint:{name}"].set(float(qpos[self.model.jnt_qposadr[joint_id]]))

    def toggle_running(self) -> None:
        with self.state.lock:
            self.state.running = not self.state.running
            running = self.state.running
        self.run_var.set("暂停物理" if running else "运行物理")

    def reset(self) -> None:
        qpos = self.state.reset()
        self._set_gui_from_qpos(qpos)
        self.run_var.set("运行物理")

    def open_hand(self) -> None:
        for joint_id in self.state.scalar_joint_ids:
            name = joint_name(self.model, joint_id)
            if any(finger in name for finger in ("thumb", "index", "middle", "ring", "little")):
                self.scales[f"joint:{name}"].set(0.0)

    def close_hand(self) -> None:
        for joint_id in self.state.scalar_joint_ids:
            name = joint_name(self.model, joint_id)
            if not any(finger in name for finger in ("thumb", "index", "middle", "ring", "little")):
                continue
            upper = float(self.model.jnt_range[joint_id, 1])
            ratio = 0.72 if "_1_joint" in name else 0.35
            self.scales[f"joint:{name}"].set(ratio * upper)

    def pose_document(self) -> dict:
        with self.state.lock:
            qpos = self.state.target_qpos.copy()
        document = {"xml": str(self.xml_path), "freejoints": {}, "joints": {}}
        for joint_id in (self.state.hand_joint, self.state.object_joint):
            name = joint_name(self.model, joint_id)
            qadr = int(self.model.jnt_qposadr[joint_id])
            document["freejoints"][name] = qpos[qadr : qadr + 7].tolist()
        for joint_id in self.state.scalar_joint_ids:
            name = joint_name(self.model, joint_id)
            document["joints"][name] = float(qpos[self.model.jnt_qposadr[joint_id]])
        # 保存时自动计算相对物块位姿，避免以后依赖截图抄写世界坐标。
        pose_data = mujoco.MjData(self.model)
        pose_data.qpos[:] = qpos
        mujoco.mj_forward(self.model, pose_data)
        hand_body = int(self.model.jnt_bodyid[self.state.hand_joint])
        object_body = int(self.model.jnt_bodyid[self.state.object_joint])
        document["relative_to_object"] = {
            "hand_base": relative_body_pose(self.model, pose_data, object_body, hand_body)
        }
        palm_body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "right_palm_force_sensor")
        if palm_body >= 0:
            document["relative_to_object"]["palm_force_sensor"] = relative_body_pose(
                self.model, pose_data, object_body, palm_body
            )
        return document

    def save_pose(self) -> None:
        selected = filedialog.asksaveasfilename(
            title="保存调试姿态",
            initialfile=self.pose_path.name,
            initialdir=str(self.pose_path.parent),
            defaultextension=".json",
            filetypes=(("JSON", "*.json"),),
        )
        if not selected:
            return
        Path(selected).write_text(json.dumps(self.pose_document(), indent=2, ensure_ascii=False) + "\n")

    def load_pose(self) -> None:
        selected = filedialog.askopenfilename(
            title="载入调试姿态",
            initialdir=str(self.pose_path.parent),
            filetypes=(("JSON", "*.json"),),
        )
        if not selected:
            return
        try:
            document = json.loads(Path(selected).read_text())
            with self.state.lock:
                qpos = self.state.target_qpos.copy()
            for name, values in document.get("freejoints", {}).items():
                joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
                if joint_id >= 0 and self.model.jnt_type[joint_id] == mujoco.mjtJoint.mjJNT_FREE:
                    qadr = int(self.model.jnt_qposadr[joint_id])
                    qpos[qadr : qadr + 7] = np.asarray(values, dtype=np.float64)
            for name, value in document.get("joints", {}).items():
                joint_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, name)
                if joint_id >= 0:
                    qpos[self.model.jnt_qposadr[joint_id]] = float(value)
            self.state.update_target(qpos, object_changed=True)
            self._set_gui_from_qpos(qpos)
        except Exception as error:  # GUI 中给出可读错误，不让主线程直接退出。
            messagebox.showerror("载入失败", str(error))

    def refresh_status(self) -> None:
        with self.state.lock:
            running = self.state.running
            contacts = self.state.contacts
            height = self.state.object_height
            sim_time = self.state.sim_time
        self.status_var.set(
            f"状态: {'物理运行中' if running else '暂停编辑'} | "
            f"接触点: {contacts} | 物块中心高度: {height:.4f} m | 仿真时间: {sim_time:.2f} s"
        )
        if not self.state.stop_requested:
            self.root.after(100, self.refresh_status)

    def close(self) -> None:
        with self.state.lock:
            self.state.stop_requested = True
        self.root.destroy()


def run_viewer(state: TunerState) -> None:
    """运行 MuJoCo 视窗与可选动力学。"""

    model, data = state.model, state.data
    applied_revision = -1
    applied_object_revision = -1
    controlled_actuators = []
    controlled_qpos = []
    controlled_dofs = []
    for actuator_id in range(model.nu):
        name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_ACTUATOR, actuator_id) or ""
        if not name.startswith(("left_", "right_")):
            continue
        joint_id = int(model.actuator_trnid[actuator_id, 0])
        controlled_actuators.append(actuator_id)
        controlled_qpos.append(int(model.jnt_qposadr[joint_id]))
        controlled_dofs.append(int(model.jnt_dofadr[joint_id]))
    controlled_actuators = np.asarray(controlled_actuators, dtype=np.int32)
    controlled_qpos = np.asarray(controlled_qpos, dtype=np.int32)
    controlled_dofs = np.asarray(controlled_dofs, dtype=np.int32)
    control_decimation = max(1, round((1.0 / 200.0) / float(model.opt.timestep)))
    physics_steps_per_render = max(1, round((1.0 / 60.0) / float(model.opt.timestep)))
    physics_step = 0

    def set_mocap_target(target_qpos: np.ndarray) -> None:
        if state.hand_target_mocap < 0:
            raise RuntimeError("场景缺少 hand_target mocap body")
        data.mocap_pos[state.hand_target_mocap] = target_qpos[state.hand_qpos : state.hand_qpos + 3]
        data.mocap_quat[state.hand_target_mocap] = target_qpos[state.hand_qpos + 3 : state.hand_qpos + 7]

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            with state.lock:
                if state.stop_requested:
                    break
                target = state.target_qpos.copy()
                revision = state.target_revision
                object_revision = state.object_revision
                running = state.running

            if not running:
                if revision != applied_revision:
                    data.qpos[:] = target
                    data.qvel[:] = 0.0
                    set_mocap_target(target)
                    mujoco.mj_forward(model, data)
                    applied_revision = revision
                    applied_object_revision = object_revision
            else:
                # 只移动 mocap 目标。hand_mount 的 freejoint 由 weld、惯性和
                # 接触共同决定，绝不在物理运行时直接写 qpos/qvel。
                set_mocap_target(target)
                if object_revision != applied_object_revision:
                    data.qpos[state.object_qpos : state.object_qpos + 7] = target[
                        state.object_qpos : state.object_qpos + 7
                    ]
                    data.qvel[state.object_dof : state.object_dof + 6] = 0.0
                    applied_object_revision = object_revision

                for _ in range(physics_steps_per_render):
                    if physics_step % control_decimation == 0:
                        error = target[controlled_qpos] - data.qpos[controlled_qpos]
                        velocity = data.qvel[controlled_dofs]
                        data.ctrl[controlled_actuators] = np.clip(
                            45.0 * error - 3.0 * velocity,
                            model.actuator_ctrlrange[controlled_actuators, 0],
                            model.actuator_ctrlrange[controlled_actuators, 1],
                        )
                    mujoco.mj_step(model, data)
                    physics_step += 1
                applied_revision = revision

            with state.lock:
                state.contacts = int(data.ncon)
                state.object_height = float(data.qpos[state.object_qpos + 2])
                state.sim_time = float(data.time)
            viewer.sync()
            time.sleep(1.0 / 60.0)

    with state.lock:
        state.stop_requested = True


def create_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("xml", nargs="?", default=str(DEFAULT_XML), help="要载入的 MJCF/XML 文件")
    parser.add_argument("--hand-freejoint", default="", help="手基座 freejoint 名称")
    parser.add_argument("--object-freejoint", default="", help="物块 freejoint 名称")
    parser.add_argument(
        "--pose-file",
        default=str(PROJECT_DIR / "grasp_poses/ftp_debug_pose.json"),
        help="保存姿态时的默认 JSON 路径",
    )
    return parser


def main() -> None:
    args = create_parser().parse_args()
    xml_path = Path(args.xml).expanduser().resolve()
    if not xml_path.is_file():
        raise FileNotFoundError(xml_path)
    model = mujoco.MjModel.from_xml_path(str(xml_path))
    # 手只与物块碰撞；物块仍与桌面碰撞。
    for geom_id in range(model.ngeom):
        body_id = int(model.geom_bodyid[geom_id])
        body_name = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_BODY, body_id) or ""
        if body_name.startswith("right_") and model.geom_contype[geom_id]:
            model.geom_contype[geom_id] = 2
            model.geom_conaffinity[geom_id] = 0
        elif body_name == "debug_block":
            model.geom_conaffinity[geom_id] = 2
    hand_joint = find_joint(model, args.hand_freejoint, "hand")
    object_joint = find_joint(model, args.object_freejoint, "block")
    state = TunerState(model, hand_joint, object_joint)

    viewer_thread = threading.Thread(target=run_viewer, args=(state,), daemon=True)
    viewer_thread.start()
    root = tk.Tk()
    PoseTunerGUI(root, state, xml_path, Path(args.pose_file).expanduser().resolve())
    root.mainloop()
    viewer_thread.join(timeout=2.0)


if __name__ == "__main__":
    main()
