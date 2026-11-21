"""Fixed-pelvis right-arm IK benchmark; no policy, dynamics, or robot commands.

Run with a Python containing mujoco, numpy, scipy, hydra-core and matplotlib.
Targets describe grasp_site relative to pelvis, quaternions in wxyz order.
"""

import argparse
import csv
import json
import os
from pathlib import Path
import sys
import time

WORKSPACE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(WORKSPACE), str(WORKSPACE / "src")]
os.environ.setdefault("MPLCONFIGDIR", "/tmp/pelvis_ik_matplotlib")

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import mujoco
import numpy as np
from omegaconf import OmegaConf
from scipy.spatial.transform import Rotation

from h1_2_wbc.configuration import load_config
from h1_2_wbc.envs.build_scene import build_scene
from h1_2_wbc.kinematics.ik import ArmIK

TARGETS = [
    {"name": "pose_1", "xyz_m": [0.60717, -0.10608, -0.20392],
     "quaternion_wxyz": [-0.637225, -0.169605, 0.178346, 0.730323]},
    {"name": "pose_2", "xyz_m": [0.62742, -0.11929, -0.20206],
     "quaternion_wxyz": [0.742052, 0.121256, 0.095163, 0.65238]},
    {"name": "pose_3", "xyz_m": [0.64076, -0.10777, -0.21331],
     "quaternion_wxyz": [-0.582444, -0.30916, 0.338704, 0.671163]},
    {"name": "pose_4", "xyz_m": [0.59623, -0.11744, -0.21764],
     "quaternion_wxyz": [0.695485, 0.285739, 0.240066, 0.614022]},
]


def world_target(data, target):
    xyz = np.asarray(target["xyz_m"], dtype=float)
    quat = np.asarray(target["quaternion_wxyz"], dtype=float)
    if (xyz.shape != (3,) or quat.shape != (4,) or not np.isfinite(xyz).all()
            or not np.isfinite(quat).all() or np.linalg.norm(quat) < 1e-12):
        raise ValueError("Targets require finite xyz_m[3] and nonzero quaternion_wxyz[4]")
    base = data.body("pelvis")
    rotation = base.xmat.reshape(3, 3).copy()
    local_rotation = Rotation.from_quat((quat / np.linalg.norm(quat))[[1, 2, 3, 0]]).as_matrix()
    return base.xpos + rotation @ xyz, rotation @ local_rotation


def solve_trace(ik, initial, target, site_name):
    """Instrument the real solve/step calls without replacing the algorithm."""
    model, probe = ik.model, mujoco.MjData(ik.model)
    probe.qpos[:] = initial
    mujoco.mj_forward(model, probe)
    position, rotation = world_target(probe, target)
    base = probe.body("pelvis").xmat.reshape(3, 3).copy()
    weight = float(ik.settings.solve_step_orientation_weight)
    rows = []
    joints = [model.joint(int(jid)).name for jid in ik.joint_ids]
    low = model.jnt_range[ik.joint_ids, 0] + ik.settings.joint_margin
    high = model.jnt_range[ik.joint_ids, 1] - ik.settings.joint_margin

    def record(qpos, dq):
        probe.qpos[:] = qpos
        mujoco.mj_forward(model, probe)
        dp, dr = ik._pose_error(probe, position, rotation, site_name, True)
        dp, dr = base.T @ dp, base.T @ dr
        q = qpos[ik.qadr]
        row = dict(iteration=len(rows), loss=float(dp @ dp + weight**2 * (dr @ dr)),
                   position_loss=float(dp @ dp), orientation_loss=float(weight**2 * (dr @ dr)),
                   position_error_m=float(np.linalg.norm(dp)),
                   rotation_error_deg=float(np.rad2deg(np.linalg.norm(dr))),
                   step_l2_rad=float(np.linalg.norm(dq)),
                   joint_margin_rad=float(np.min(np.minimum(q - low, high - q))))
        row.update({f"position_{axis}_m": float(v) for axis, v in zip("xyz", dp)})
        row.update({f"rotvec_{axis}_deg": float(v) for axis, v in zip("xyz", np.rad2deg(dr))})
        row.update({name: float(v) for name, v in zip(joints, q)})
        rows.append(row)

    record(initial, np.zeros(len(ik.qadr)))
    original_step = ik.step

    def traced_step(qpos, *args, **kwargs):
        candidate = original_step(qpos, *args, **kwargs)
        after = qpos.copy()
        after[ik.qadr] = candidate
        record(after, candidate - qpos[ik.qadr])
        return candidate

    ik.step = traced_step
    started = time.perf_counter()
    try:
        solution = ik.solve(initial.copy(), position, rotation, site_name, True,
                            posture_reference=initial[ik.qadr].copy())
    finally:
        ik.step = original_step
    elapsed = time.perf_counter() - started
    final = initial.copy()
    final[ik.qadr] = solution
    probe.qpos[:] = final
    mujoco.mj_forward(model, probe)
    final_row = rows[-1]
    reached = (final_row["position_error_m"] <= ik.settings.solve_endpoint_position_tolerance
               and np.deg2rad(final_row["rotation_error_deg"])
               <= ik.settings.solve_endpoint_orientation_tolerance)
    status = ("converged" if reached else "stalled" if ik.last_solve_iterations
              < ik.settings.solve_max_iterations else "max_iterations")
    result = dict(name=target["name"], target=target, status=status,
                  iterations=ik.last_solve_iterations, elapsed_s=elapsed,
                  initial=rows[0], final=final_row,
                  loss_nonincreasing=bool(np.all(np.diff([r["loss"] for r in rows]) <= 1.1e-14)),
                  solution_rad=dict(zip(joints, solution.tolist())),
                  achieved_xyz_pelvis_m=(base.T @ (probe.site(site_name).xpos
                                                - probe.body("pelvis").xpos)).tolist(),
                  achieved_quaternion_pelvis_wxyz=Rotation.from_matrix(
                      base.T @ probe.site(site_name).xmat.reshape(3, 3)).as_quat()[[3, 0, 1, 2]].tolist())
    return rows, result


def plot_results(traces, results, cfg, output):
    plt.rcParams.update({"font.size": 10, "axes.grid": True, "grid.alpha": .25})
    fig, axes = plt.subplots(2, 3, figsize=(17, 9), constrained_layout=True)
    fields = [("loss", "Total loss: ||dp||² + w² ||dr||²"),
              ("position_error_m", "Position error (m)"),
              ("rotation_error_deg", "Rotation error (deg)"),
              ("position_loss", "Position loss (m²)"),
              ("orientation_loss", "Weighted rotation loss (w² rad²)"),
              ("step_l2_rad", "Joint step L2 (rad)")]
    for ax, (key, title) in zip(axes.flat, fields):
        for trace, result in zip(traces, results):
            ax.plot([r["iteration"] for r in trace], [r[key] for r in trace],
                    label=f'{result["name"]}: {result["status"]}')
        ax.set(title=title, xlabel="IK step (0 = initial)")
        if key in ("loss", "position_loss", "orientation_loss"):
            ax.set_yscale("symlog", linthresh=1e-12)
        if key == "position_error_m":
            ax.axhline(cfg.solve_endpoint_position_tolerance, color="k", ls="--", label="tolerance")
        if key == "rotation_error_deg":
            ax.axhline(np.rad2deg(cfg.solve_endpoint_orientation_tolerance), color="k", ls="--", label="tolerance")
        ax.legend(fontsize=8)
    fig.suptitle(f"Fixed pelvis / grasp_site / ArmIK.solve (w={cfg.solve_step_orientation_weight:.6g})")
    fig.savefig(output / "ik_comparison.png", dpi=180)
    fig.savefig(output / "ik_comparison.pdf")
    plt.close(fig)

    fig, axes = plt.subplots(len(traces), 3, figsize=(17, 3 * len(traces)),
                             constrained_layout=True, squeeze=False)
    for row_axes, trace, result in zip(axes, traces, results):
        it = [r["iteration"] for r in trace]
        for axis in "xyz":
            row_axes[0].plot(it, [r[f"position_{axis}_m"] * 1000 for r in trace], label=axis)
            row_axes[1].plot(it, [r[f"rotvec_{axis}_deg"] for r in trace], label=axis)
        for name in result["solution_rad"]:
            row_axes[2].plot(it, [r[name] for r in trace], label=name.replace("right_", "").replace("_joint", ""))
        for ax, title in zip(row_axes, ("Position residual, pelvis (mm)",
                                       "SO(3) rotvec residual, pelvis (deg)", "Arm joint angles (rad)")):
            ax.set(title=f'{result["name"]}: {title}', xlabel="IK step")
            ax.legend(fontsize=7)
    fig.savefig(output / "ik_components.png", dpi=180)
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--targets", type=Path, help="JSON array: name, xyz_m, quaternion_wxyz")
    parser.add_argument("--initial-qpos", type=Path, help="Full fixed-base model qpos as .npy")
    parser.add_argument("--max-iterations", type=int, default=1000)
    parser.add_argument("--position-tolerance", type=float, default=.025, help="metres")
    parser.add_argument("--rotation-tolerance-deg", type=float, default=30.)
    parser.add_argument("--output-dir", type=Path, default=WORKSPACE / "outputs/pelvis_ik")
    args = parser.parse_args()
    if (args.max_iterations < 1 or not np.isfinite([args.position_tolerance, args.rotation_tolerance_deg]).all()
            or min(args.position_tolerance, args.rotation_tolerance_deg) <= 0):
        parser.error("Iteration count and tolerances must be positive and finite")
    output = args.output_dir.resolve()
    output.mkdir(parents=True, exist_ok=True)
    cfg = load_config(config_name="paperbox_two_grasps", overrides=(
        "controller.standing.enabled=false", "simulation.robot.floating_base=false",
        "scene.robot_position=[0,0,1]", "scene.robot_quaternion=[1,0,0,0]"))
    settings = cfg.controller.ik
    # Match the real grasp candidate selector: pose + bounds, no elbow path gates.
    settings.elbow_clearance_enabled = settings.elbow_outward_enabled = False
    settings.solve_max_iterations = args.max_iterations
    settings.solve_endpoint_position_tolerance = args.position_tolerance
    settings.solve_endpoint_orientation_tolerance = float(np.deg2rad(args.rotation_tolerance_deg))
    scene, metadata = build_scene(cfg, output / "model")
    model = mujoco.MjModel.from_xml_path(str(scene))
    joint_names = [a["joint"] for a in metadata["actuators"] if a["joint"].startswith("right_")
                   and any(part in a["joint"] for part in ("shoulder", "elbow", "wrist"))]
    ik = ArmIK(model, [model.joint(n).id for n in joint_names], settings)
    initial = model.qpos0.copy()
    for name, value in cfg.controller.initial_arm.items():
        joint = model.joint(name)
        initial[joint.qposadr[0]] = np.clip(value, *joint.range)
    if args.initial_qpos:
        initial = np.load(args.initial_qpos, allow_pickle=False)
    if initial.shape != (model.nq,) or not np.isfinite(initial).all():
        parser.error(f"Initial qpos must have shape ({model.nq},) and contain finite values")
    limits = model.jnt_range[ik.joint_ids]
    if np.any(initial[ik.qadr] < limits[:, 0] + settings.joint_margin) or np.any(
            initial[ik.qadr] > limits[:, 1] - settings.joint_margin):
        parser.error("Initial arm qpos violates joint bounds including joint_margin")
    targets = json.loads(args.targets.read_text()) if args.targets else TARGETS
    if not isinstance(targets, list) or not targets:
        parser.error("Targets must be a nonempty JSON array")
    traces, results = [], []
    for index, target in enumerate(targets, 1):
        trace, result = solve_trace(ik, initial, target, "grasp_site")
        traces.append(trace)
        results.append(result)
        with (output / f"pose_{index}_trace.csv").open("w", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(trace[0]))
            writer.writeheader()
            writer.writerows(trace)
        print(f'{result["name"]}: {result["status"]}, iterations={result["iterations"]}, '
              f'loss={result["final"]["loss"]:.8g}, '
              f'position={result["final"]["position_error_m"] * 1000:.3f} mm, '
              f'rotation={result["final"]["rotation_error_deg"]:.3f} deg', flush=True)
    np.save(output / "initial_qpos.npy", initial)
    payload = dict(solver="h1_2_wbc.kinematics.ik.ArmIK.solve", site="grasp_site", frame="pelvis",
                   pelvis_fixed=True, initial_source=str(args.initial_qpos or "controller.initial_arm + model.qpos0"),
                   loss_definition="||position residual (m)||^2 + orientation_weight^2 * ||SO(3) rotvec (rad)||^2",
                   settings=OmegaConf.to_container(settings, resolve=True), results=results)
    (output / "summary.json").write_text(json.dumps(payload, indent=2) + "\n")
    plot_results(traces, results, settings, output)
    print(f"Outputs: {output}")


if __name__ == "__main__":
    main()
