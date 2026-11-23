"""Simulation candidate selector adapted to measured pelvis-frame data.

Checks end-effector pose convergence and joint bounds only. No collision
constraints, physics simulation, or robot commands.
"""
from __future__ import annotations

import signal
import tempfile
import threading
import time
from contextlib import contextmanager
from types import SimpleNamespace

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.configuration import load_config
from h1_2_wbc.joints import JOINT_NAMES
from h1_2_wbc.envs.build_scene import build_scene
from h1_2_wbc.tasks.grasp.task import GraspTask

_warm_resources = None


class MujocoIKWorker:
    """Run the project's CPU ArmIK on private kinematic data, without CUDA."""

    def __init__(self, arm_ik, task_config):
        self.ik = arm_ik
        self.position_tolerance = float(task_config.pose_selection_ik_position_tolerance)
        self.rotation_tolerance = np.deg2rad(task_config.pose_selection_ik_orientation_tolerance_deg)

    def start(self):
        pass

    def close(self):
        pass

    def solve(self, qpos, positions, rotations, *, return_seeds=1, posture_reference=None):
        rows = []
        self.ik.data.qpos[:] = qpos
        mujoco.mj_forward(self.ik.model, self.ik.data)
        # Snapshot the measured base frames before solve() changes private data.
        base_frames = {
            name: (self.ik.data.body(name).xpos.copy(),
                   self.ik.data.body(name).xmat.reshape(3, 3).copy())
            for name in ('pelvis', 'torso_link')
        }
        if np.asarray(rotations).shape == (3, 3):
            rotations = np.broadcast_to(rotations, (len(positions), 3, 3))
        for index, (position, rotation) in enumerate(zip(positions, rotations)):
            for base_name, (base_position, base_rotation) in base_frames.items():
                local = base_rotation.T @ (np.asarray(position) - base_position)
                local_rotation = base_rotation.T @ np.asarray(rotation)
                xyzw = Rotation.from_matrix(local_rotation).as_quat()
                quaternion = xyzw[[3, 0, 1, 2]]
                print(f'MuJoCo IK target={index}: site=grasp_site, base={base_name}, '
                      f'target_xyz_m=[{local[0]:.5f}, {local[1]:.5f}, {local[2]:.5f}], '
                      f'target_quaternion_wxyz={np.array2string(quaternion, precision=6)}',
                      flush=True)
            started = time.perf_counter()
            try:
                reference = (qpos[self.ik.qadr].copy() if posture_reference is None
                             else np.asarray(posture_reference, dtype=float).copy())
                solution = self.ik.solve(qpos.copy(), position, rotation, 'grasp_site', True,
                                         posture_reference=reference)
                self.ik.data.qpos[:] = qpos
                self.ik.data.qpos[self.ik.qadr] = solution
                mujoco.mj_forward(self.ik.model, self.ik.data)
                dp, dr = self.ik._pose_error(self.ik.data, position, rotation, 'grasp_site', True)
                pe, re = float(np.linalg.norm(dp)), float(np.linalg.norm(dr))
                errors = getattr(self.ik, 'last_solve_errors', [])
                if errors:
                    monotonic = bool(np.all(np.diff(np.square(errors)) <= 1.1e-14))
                    limits_used = getattr(self.ik, 'last_solve_step_limits', [])
                    limit_text = (f'{limits_used[0]:.4f}->{limits_used[-1]:.4f}'
                                  if limits_used else 'no_step')
                    print(f'MuJoCo IK target={index}: weighted_error_start={errors[0]:.6f}, '
                          f'weighted_error_end={errors[-1]:.6f}, error_nonincreasing={monotonic}, '
                          f'iterations={self.ik.last_solve_iterations}, step_cap_rad={limit_text}', flush=True)
                limits = self.ik.model.jnt_range[self.ik.joint_ids]
                margin = self.ik.settings.joint_margin
                valid = (np.isfinite(solution).all() and np.isfinite([pe, re]).all()
                         and (solution >= limits[:, 0] + margin - 1e-6).all()
                         and (solution <= limits[:, 1] - margin + 1e-6).all()
                         and pe <= self.position_tolerance and re <= self.rotation_tolerance)
                rows.append(solution[None, :].copy() if valid else np.empty((0, len(self.ik.qadr))))
                print(f'MuJoCo IK target={index}: valid={valid}, position_error_m={pe:.4f}, '
                      f'rotation_error_deg={np.degrees(re):.2f}, '
                      f'elapsed_s={time.perf_counter() - started:.3f}', flush=True)
            except RuntimeError as error:
                rows.append(np.empty((0, len(self.ik.qadr))))
                print(f'MuJoCo IK target={index}: failed={error}, '
                      f'elapsed_s={time.perf_counter() - started:.3f}', flush=True)
        return rows


class SelectorResources:
    """A scene and CPU MuJoCo IK solver retained in the selector process."""
    def __init__(self):
        self.directory = tempfile.TemporaryDirectory(prefix='real_grasp_selector_')
        self.worker = None
        self.task = None
        try:
            self.cfg = load_config(config_name='paperbox_two_grasps')
            self.cfg.task.execution_obstacle_clearance = None
            self.cfg.task.curobo_elbow_path = False
            self.cfg.task.enforce_initial_rotation_gate = False
            self.cfg.controller.ik.elbow_outward_enabled = False
            self.cfg.controller.ik.elbow_clearance_enabled = False
            self.cfg.controller.ik.elbow_clearance_weight = 0.0
            self.cfg.controller.ik.elbow_outward_weight = 0.0
            self.cfg.controller.ik.shoulder_roll_weight = 0.0
            self.cfg.controller.ik.solve_endpoint_position_tolerance = float(
                self.cfg.task.pose_selection_ik_position_tolerance)
            self.cfg.controller.ik.solve_endpoint_orientation_tolerance = float(np.deg2rad(
                self.cfg.task.pose_selection_ik_orientation_tolerance_deg))
            self.scene, metadata = build_scene(self.cfg, self.directory.name)
            self.model = mujoco.MjModel.from_xml_path(str(self.scene))
            self.task = GraspTask(self.model, metadata, self.cfg)
            self.worker = MujocoIKWorker(self.task.motion.ik, self.cfg.task)
        except BaseException:
            self.close()
            raise

    def start(self):
        self.worker.start()
        # Exercise CPU IK during startup, outside the control process.
        data = self.task.motion.data
        data.qpos[:] = self.model.qpos0
        mujoco.mj_forward(self.model, data)
        site = data.site('grasp_site')
        positions = np.repeat(site.xpos[None, :], 4, axis=0)
        rotations = np.repeat(site.xmat.reshape(1, 3, 3), 4, axis=0)
        self.worker.solve(data.qpos.copy(), positions, rotations, return_seeds=1)

    def close(self, *, force=False):
        if self.worker is not None:
            process = getattr(self.worker, 'process', None)
            if force and process is not None and process.poll() is None:
                process.kill()
            self.worker.close()
            self.worker = None
        if self.task is not None:
            self.task.close()
            self.task = None
        self.directory.cleanup()


def warm_selector():
    """Initialize the model and CPU MuJoCo IK solver once in the selector process."""
    global _warm_resources
    if _warm_resources is None:
        resources = SelectorResources()
        try:
            resources.start()
        except BaseException:
            resources.close(force=True)
            raise
        _warm_resources = resources


def close_selector(*, force=False):
    global _warm_resources
    resources, _warm_resources = _warm_resources, None
    if resources is not None:
        resources.close(force=force)


@contextmanager
def selector_resources():
    if _warm_resources is not None:
        yield _warm_resources
        return
    resources = SelectorResources()
    try:
        yield resources
    finally:
        resources.close()


def select_grasp(q, hands, object_pelvis, up_pelvis, grasp_height_offset_m=0.0,
                 posture_reference=None, grasp_object_offset_m=(0., 0., 0.)):
    """Return a grasp selected by Jacobian IK with joint bounds only."""
    q, hands = np.asarray(q, float), np.asarray(hands, float)
    if posture_reference is not None:
        posture_reference = np.asarray(posture_reference, dtype=float)
        if posture_reference.shape != (7,) or not np.isfinite(posture_reference).all():
            raise ValueError('Invalid observation arm posture reference')
    grasp_height_offset_m = float(grasp_height_offset_m)
    if not np.isfinite(grasp_height_offset_m):
        raise ValueError('grasp_height_offset_m must be finite')
    object_offset = np.asarray(grasp_object_offset_m, dtype=float)
    if object_offset.shape != (3,) or not np.isfinite(object_offset).all():
        raise ValueError('grasp_object_offset_m must be a finite 3-vector')
    obj, up = np.asarray(object_pelvis, float), np.asarray(up_pelvis, float)
    if (q.shape != (27,) or hands.shape != (12,) or obj.shape != (4, 4) or up.shape != (3,)
            or not np.isfinite(np.r_[q, hands, obj.ravel(), up]).all()):
        raise ValueError('Invalid real robot or object state for grasp selection')
    if np.any((hands < 0) | (hands > 1)):
        raise ValueError('Invalid hand feedback for grasp selection')
    up_norm = np.linalg.norm(up)
    if up_norm < 1e-8:
        raise ValueError('Invalid gravity direction for grasp selection')
    z = up / up_norm
    x = np.array([1., 0., 0.]) - z[0] * z
    if np.linalg.norm(x) < 1e-6:
        raise ValueError('Pelvis forward direction is parallel to gravity')
    x /= np.linalg.norm(x)
    gravity_from_pelvis = np.stack((x, np.cross(z, x), z))
    object_rotation = gravity_from_pelvis @ obj[:3, :3]
    object_position = gravity_from_pelvis @ obj[:3, 3]
    xyzw = Rotation.from_matrix(object_rotation).as_quat()
    obj_quat = xyzw[[3, 0, 1, 2]]
    base_xyzw = Rotation.from_matrix(gravity_from_pelvis).as_quat()
    with selector_resources() as resources:
        cfg, scene, model, task, worker = (resources.cfg, resources.scene, resources.model,
                                            resources.task, resources.worker)
        try:
            data = task.motion.data
            data.qpos[:] = model.qpos0
            addr = model.joint('floating_base_joint').qposadr[0]
            data.qpos[addr:addr + 7] = np.r_[[0., 0., 0.], base_xyzw[[3, 0, 1, 2]]]
            for name, value in zip(JOINT_NAMES, q):
                data.qpos[model.joint(name).qposadr[0]] = value
            for side, values in zip(('right', 'left'), (hands[:6], hands[6:])):
                names = [f'{side}_{finger}_1_joint' for finger in ('little', 'ring', 'middle', 'index')]
                names += [f'{side}_thumb_2_joint', f'{side}_thumb_1_joint']
                for name, value in zip(names, values):
                    j = model.joint(name)
                    lo, hi = model.jnt_range[j.id]
                    data.qpos[j.qposadr[0]] = hi - value * (hi - lo)
            addr = model.joint('object_free').qposadr[0]
            data.qpos[addr:addr + 7] = np.r_[object_position, obj_quat]
            mujoco.mj_forward(model, data)
            # Gravity-aligned world Z: apply before IK and retain the same
            # corrected templates for selection and the returned execution goal.
            height_offset = np.array([0., 0., grasp_height_offset_m])
            # Use the observed object's axes, unchanged by which symmetric
            # grasp is selected. Do not move the perceived object itself.
            target_offset = height_offset + object_rotation @ object_offset
            task.saved_pose_candidates = [
                (path, pose, limit, offset + target_offset, bias, thumb)
                for path, pose, limit, offset, bias, thumb in task._load_pose_candidates()
            ]
            task.failed_grasp_rotation = None
            task.vision_localization = True
            task.vision_retry_events = []
            task.grasp_candidate_diagnostics = []
            task.curobo_fallback_events = []
            state = SimpleNamespace(object_position=object_position, object_quaternion=obj_quat, time=0.0)
            candidates = [(position, rotation) for _, pose, _, offset, _, _ in task.saved_pose_candidates
                          for _, position, rotation in task._candidate_grasps(state, pose, offset)]
            if len(candidates) != 4:
                raise ValueError(f'Expected four grasp candidates, got {len(candidates)}')
            positions = np.stack([value[0] for value in candidates])
            rotations = np.stack([value[1] for value in candidates])
            previous_term = None
            if threading.current_thread() is threading.main_thread():
                previous_term = signal.getsignal(signal.SIGTERM)
                def terminate_worker(_signum, _frame):
                    process = getattr(worker, 'process', None)
                    if process is not None and process.poll() is None:
                        process.kill()
                    raise SystemExit('Grasp selection cancelled')
                signal.signal(signal.SIGTERM, terminate_worker)
            try:
                solutions = worker.solve(data.qpos.copy(), positions, rotations, return_seeds=1,
                                         posture_reference=posture_reference)
            finally:
                if previous_term is not None:
                    signal.signal(signal.SIGTERM, previous_term)
            counts = [len(rows) for rows in solutions]
            print(
                f'MuJoCo IK candidates: targets={len(candidates)}, '
                f'valid_solutions_per_target={counts}, total_valid={sum(counts)}, '
                'returned_limit_per_target=1',
                flush=True,
            )
            task.curobo_ik = None
            task.cfg.curobo_preflight_fallback = False
            ik, probe = task.motion.ik, task.motion.ik.data
            current_arm = data.qpos[ik.qadr].copy()
            ordered = sorted(
                ((float(np.linalg.norm(solution - current_arm)), index, solution)
                 for index, rows in enumerate(solutions) for solution in rows),
                key=lambda item: item[0],
            )
            selected = None
            candidate_metrics = {}
            candidate_reasons = [set() for _ in candidates]
            rejected_pose = checked = 0
            for distance, index, solution in ordered:
                checked += 1
                position, rotation = candidates[index]
                qpos = data.qpos.copy()
                qpos[ik.qadr] = solution
                probe.qpos[:] = qpos
                mujoco.mj_forward(model, probe)
                dp, dr = ik._pose_error(probe, position, rotation, 'grasp_site', True)
                pos_error, rot_error = float(np.linalg.norm(dp)), float(np.linalg.norm(dr))
                if not np.isfinite([pos_error, rot_error]).all():
                    rejected_pose += 1
                    candidate_reasons[index].add('nonfinite_fk_error')
                    continue
                previous = candidate_metrics.get(index)
                if previous is None or pos_error + rot_error < sum(previous):
                    candidate_metrics[index] = (pos_error, rot_error)
                if (pos_error > cfg.task.pose_selection_ik_position_tolerance
                        or rot_error > np.deg2rad(cfg.task.pose_selection_ik_orientation_tolerance_deg)):
                    rejected_pose += 1
                    candidate_reasons[index].add('mujoco_pose_error')
                    continue
                selected = (index, pos_error, rot_error)
                print(f'grasp solution selected: candidate={index}, joint_distance={distance:.4f} rad', flush=True)
                break
            for index, count in enumerate(counts):
                errors = candidate_metrics.get(index)
                error_text = ('not_evaluated' if errors is None else
                              f'{errors[0]:.4f}m/{np.degrees(errors[1]):.2f}deg')
                status = ('selected' if selected is not None and index == selected[0] else
                          'no_valid_ik' if count == 0 else
                          ','.join(sorted(candidate_reasons[index])) or 'not_checked_after_selection')
                print(f'MuJoCo candidate={index}: valid_solutions={count}, '
                      f'fk_error={error_text}, status={status}', flush=True)
            print(
                f'MuJoCo candidate filter: available={len(ordered)}, checked={checked}, '
                f'pose_rejected={rejected_pose}, '
                f'selected={None if selected is None else selected[0]}, '
                f'unchecked={len(ordered) - checked}',
                flush=True,
            )
            def candidate_result(position, rotation, thumb, state, *, use_curobo):
                index = next((i for i, (p, r) in enumerate(candidates)
                              if np.allclose(p, position, atol=1e-8) and np.allclose(r, rotation, atol=1e-8)), None)
                if index is None:
                    raise ValueError('Candidate does not belong to the MuJoCo batch')
                if selected is None or index != selected[0]:
                    errors = candidate_metrics.get(index, (float('inf'), float('inf')))
                    return False, *errors, 0., float('inf'), float('inf'), None
                return True, selected[1], selected[2], 0., float('inf'), float('inf'), None
            task._candidate_ik_reachable = candidate_result
            # Evaluate the four batched orientations only; do not generate yaw retries.
            task.outward_hand_yaw_rotations = None
            if selected is None:
                raise RuntimeError(
                    f'No feasible MuJoCo candidate: valid_per_target={counts}, '
                    f'pose_rejected={rejected_pose}, '
                )
            # Generic simulation logs use inf for unavailable errors and
            # unchecked hand/object clearance. The real selector checks only
            # joint bounds and pose convergence; report explicit statuses above.
            task._select_saved_pose(state, verbose=False)
            goal = np.eye(4)
            goal[:3, :3] = gravity_from_pelvis.T @ task.grasp_rotation
            goal[:3, 3] = gravity_from_pelvis.T @ task.grasp
            def hand_angles(values):
                names = [f'right_{finger}_1_joint' for finger in ('little', 'ring', 'middle', 'index')]
                names += ['right_thumb_2_joint', 'right_thumb_1_joint']
                result = []
                for name in names:
                    lo, hi = model.jnt_range[model.joint(name).id]
                    result.append(float(np.clip((hi - values[name]) / (hi - lo), 0, 1)))
                return np.asarray(result)
            return {'goal': goal, 'open': hand_angles(task.approach_fingers),
                    'closed': hand_angles(task.closed_fingers), 'template': task.pose_path.name,
                    'symmetry_deg': task.symmetry_angle, 'yaw_offset_deg': task.grasp_hand_yaw_offset_deg}
        finally:
            pass  # selector_resources owns model and worker lifetime.
