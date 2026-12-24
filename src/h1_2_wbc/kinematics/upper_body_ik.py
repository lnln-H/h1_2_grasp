"""Pose IK for the H1-2 arms and optional torso yaw using Jacobian transpose."""

from dataclasses import dataclass
from time import perf_counter

import mujoco
import numpy as np


ARM_JOINTS = (
    "shoulder_pitch", "shoulder_roll", "shoulder_yaw", "elbow",
    "wrist_roll", "wrist_pitch", "wrist_yaw",
)
# Upper-arm and forearm link directions align in the hinge plane at about
# 1.447 rad. Stay on the flexion side of that alignment.
ELBOW_MAX_RAD = 1.44
# Right shoulder abduction is positive outward, opposite MuJoCo roll.
RIGHT_SHOULDER_ROLL_RANGE_RAD = tuple(np.deg2rad([-90.0, 5.0]))
WAIST_YAW_LIMIT_RAD = np.deg2rad(60.0)
MAX_STEP_RAD = 0.12
NULLSPACE_GAIN = 0.04
POSITION_TOL_M = 0.02
ORIENTATION_TOL_DEG = 15.0
ORIENTATION_SCALE_M_PER_RAD = 0.08


@dataclass(frozen=True)
class IKResult:
    """One solve result, including its wall-clock time in seconds."""

    qpos: np.ndarray
    position_error_m: np.ndarray
    orientation_error_rad: np.ndarray
    iterations: int
    status: str
    nullspace_steps: int = 0
    solve_time_s: float = 0.0

    @property
    def converged(self):
        return self.status == "converged"


class UpperBodyIK:
    """Solve palm poses in the requested world or pelvis frame, in side order.

    The requested seven-joint arm chains and optionally the shared torso yaw
    can move. The root, legs, fingers, and any unrequested arm keep their seed qpos.
    """

    def __init__(self, model, sides=("right",), *, allow_waist=False):
        if not sides or len(set(sides)) != len(sides) or set(sides) - {"left", "right"}:
            raise ValueError("Choose one or both distinct sides: left, right")
        self.model = model
        self.data = mujoco.MjData(model)
        self.body_ids = [model.body(f"{side}_palm_force_sensor").id for side in sides]
        self.joint_names = tuple(f"{side}_{joint}_joint" for side in sides for joint in ARM_JOINTS)
        if allow_waist:
            self.joint_names = ("torso_joint",) + self.joint_names
        ids = [model.joint(name).id for name in self.joint_names]
        self.qpos_ids = model.jnt_qposadr[ids]
        self.dof_ids = model.jnt_dofadr[ids]
        self.low, self.high = model.jnt_range[ids].T
        if allow_waist:
            self.low[0] = max(self.low[0], -WAIST_YAW_LIMIT_RAD)
            self.high[0] = min(self.high[0], WAIST_YAW_LIMIT_RAD)
        if "right" in sides:
            roll = self.joint_names.index("right_shoulder_roll_joint")
            minimum, maximum = RIGHT_SHOULDER_ROLL_RANGE_RAD
            self.low[roll] = max(self.low[roll], minimum)
            self.high[roll] = min(self.high[roll], maximum)
        for side in sides:
            elbow = self.joint_names.index(f"{side}_elbow_joint")
            self.high[elbow] = min(self.high[elbow], ELBOW_MAX_RAD)

    def _nullspace_step(self, jacobian, q, reference):
        """Project a posture correction into the Jacobian's free-joint nullspace."""
        free = (q > self.low + 1e-8) & (q < self.high - 1e-8)
        step = np.zeros_like(q)
        if not np.any(free):
            return step
        _, singular_values, vh = np.linalg.svd(jacobian[:, free], full_matrices=False)
        rows = vh[singular_values > 1e-8]
        error = reference[free] - q[free]
        step[free] = NULLSPACE_GAIN * (error - rows.T @ (rows @ error))
        return step

    def solve(
        self, seed_qpos, positions, quaternions_wxyz, *,
        position_tol_m=POSITION_TOL_M, orientation_tol_rad=np.deg2rad(ORIENTATION_TOL_DEG),
        orientation_scale_m=ORIENTATION_SCALE_M_PER_RAD, max_iterations=2500, posture_qpos=None,
        target_frame="world", max_step_rad=MAX_STEP_RAD, max_gain=100.0,
    ):
        """Minimize weighted pose error, optionally biasing posture in its nullspace.

        posture_qpos is a full-model reference configuration. Only the selected
        arm joints take part in the secondary task.
        target_frame selects the axes and origin of positions/quaternions.
        The common grasp adapter always selects pelvis; world is retained for
        standalone callers. Seed and returned qpos keep the model's root pose.
        """
        started_at = perf_counter()
        if target_frame not in ("world", "pelvis"):
            raise ValueError("target_frame must be world or pelvis")
        qpos = np.asarray(seed_qpos, dtype=float)
        positions = np.asarray(positions, dtype=float)
        quaternions = np.asarray(quaternions_wxyz, dtype=float)
        count = len(self.body_ids)
        if qpos.shape != (self.model.nq,) or not np.isfinite(qpos).all():
            raise ValueError("seed_qpos must be a finite full-model configuration")
        reference = None
        if posture_qpos is not None:
            posture = np.asarray(posture_qpos, dtype=float)
            if posture.shape != qpos.shape or not np.isfinite(posture).all():
                raise ValueError("posture_qpos must be a finite full-model configuration")
            reference = np.clip(posture[self.qpos_ids], self.low, self.high)
        if positions.shape != (count, 3) or not np.isfinite(positions).all():
            raise ValueError("Specify one finite world position per requested palm")
        if quaternions.shape != (count, 4) or not np.isfinite(quaternions).all():
            raise ValueError("Specify one finite wxyz quaternion per requested palm")
        norms = np.linalg.norm(quaternions, axis=1)
        if np.any(norms < 1e-12):
            raise ValueError("Target quaternions must be nonzero")
        quaternions = quaternions / norms[:, None]
        scales = [position_tol_m, orientation_tol_rad, orientation_scale_m, max_step_rad, max_gain]
        if not np.isfinite(scales).all() or min(scales) <= 0 or max_iterations < 1:
            raise ValueError("Tolerances, orientation scale, and iteration budget must be positive")

        model, data = self.model, self.data
        data.qpos[:] = qpos
        mujoco.mj_kinematics(model, data)
        pelvis = model.body("pelvis").id
        # The selected arm/waist DOFs do not move the pelvis. Express both
        # residuals and Jacobians in this fixed frame throughout the solve.
        frame_rotation = (data.xmat[pelvis].reshape(3, 3).copy()
                          if target_frame == "pelvis" else np.eye(3))
        frame_position = data.xpos[pelvis].copy() if target_frame == "pelvis" else np.zeros(3)
        q = np.clip(qpos[self.qpos_ids], self.low, self.high)
        weights = np.array([1.0, orientation_scale_m])[None, :, None]
        jacobian = np.empty((count, 2, 3, model.nv))
        rotation_error = np.empty(3)

        def evaluate(joints):
            data.qpos[self.qpos_ids] = joints
            mujoco.mj_kinematics(model, data)
            error = np.empty((count, 2, 3))
            for i, body in enumerate(self.body_ids):
                error[i, 0] = positions[i] - frame_rotation.T @ (data.xpos[body] - frame_position)
                # mju_subQuat returns the local logarithm. mj_jacBody uses world axes.
                body_rotation = frame_rotation.T @ data.xmat[body].reshape(3, 3)
                body_quaternion = np.empty(4)
                mujoco.mju_mat2Quat(body_quaternion, body_rotation.ravel())
                mujoco.mju_subQuat(rotation_error, quaternions[i], body_quaternion)
                error[i, 1] = body_rotation @ rotation_error
            return error, (error * weights).ravel()

        error, residual = evaluate(q)
        status = "iteration_limit"
        nullspace_steps = 0
        for iteration in range(max_iterations + 1):
            position_error, orientation_error = np.linalg.norm(error, axis=2).T
            if np.all(position_error <= position_tol_m) and np.all(orientation_error <= orientation_tol_rad):
                status = "converged"
                break
            if iteration == max_iterations:
                break

            mujoco.mj_comPos(model, data)
            for i, body in enumerate(self.body_ids):
                mujoco.mj_jacBody(model, data, jacobian[i, 0], jacobian[i, 1], body)
                jacobian[i] = np.einsum('ab,kbn->kan', frame_rotation.T, jacobian[i])
            weighted_jacobian = (jacobian[..., self.dof_ids] * weights[..., None]).reshape(6 * count, -1)
            direction = weighted_jacobian.T @ residual
            # Remove gradient components pointing out of an active joint limit.
            direction[(q <= self.low) & (direction < 0)] = 0
            direction[(q >= self.high) & (direction > 0)] = 0
            largest_step = np.max(np.abs(direction))
            effect = weighted_jacobian @ direction
            # Minimize the linearized residual along J.T @ e before projection.
            gain = min(max_gain, max_step_rad / max(largest_step, 1e-10),
                       (direction @ direction) / max(effect @ effect, 1e-16))
            primary = gain * direction
            steps = [(primary, False)]
            if reference is not None:
                secondary = self._nullspace_step(weighted_jacobian, q, reference)
                if np.max(np.abs(secondary)) > 1e-10:
                    combined = primary + secondary
                    combined *= min(1.0, max_step_rad / max(np.max(np.abs(combined)), 1e-10))
                    steps.insert(0, (combined, True))
            cost = residual @ residual
            accepted = False
            for step, uses_nullspace in steps:
                # Recheck the nonlinear pose error after projection onto limits.
                # Fall back to the primary task if the combined step cannot descend.
                if np.max(np.abs(step)) < 1e-10:
                    continue
                for _ in range(16):
                    trial = np.clip(q + step, self.low, self.high)
                    trial_error, trial_residual = evaluate(trial)
                    if trial_residual @ trial_residual < cost - 1e-16:
                        q, error, residual = trial, trial_error, trial_residual
                        nullspace_steps += int(uses_nullspace)
                        accepted = True
                        break
                    step = 0.5 * step
                if accepted:
                    break
            if not accepted:
                status = "stalled"
                break

        # A rejected line search leaves data at its last trial. Return the accepted iterate.
        result_qpos = qpos.copy()
        result_qpos[self.qpos_ids] = q
        return IKResult(
            result_qpos, position_error, orientation_error, iteration, status, nullspace_steps,
            solve_time_s=perf_counter() - started_at,
        )
