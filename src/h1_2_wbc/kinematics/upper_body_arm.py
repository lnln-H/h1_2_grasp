"""Adapt task sites to UpperBodyIK without imposing legacy IK constraints."""

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

from .ik import ArmIK
from .upper_body_ik import UpperBodyIK, RIGHT_SHOULDER_ROLL_RANGE_RAD


class UpperBodyArmIK(ArmIK):
    native_constraints_only = True

    def __init__(self, model, joint_ids, settings):
        # Reuse ArmIK's pose/geometry diagnostics, never its solver or limits.
        self.model, self.settings = model, settings
        self.joint_ids = np.asarray(joint_ids, dtype=int)
        self.qadr = model.jnt_qposadr[self.joint_ids]
        self.dofs = model.jnt_dofadr[self.joint_ids]
        self.data = mujoco.MjData(model)
        side = model.joint(int(self.joint_ids[-1])).name.split("_", 1)[0]
        self.hand_body = model.body(f"{side}_base_link").id
        self.torso_geom = model.geom("torso_collision").id
        self.elbow_geom = model.geom(f"{side}_elbow_link_collision_0").id
        self.elbow_body = model.geom_bodyid[self.elbow_geom]
        self.torso_body = model.geom_bodyid[self.torso_geom]
        self.shoulder_body = model.body(f"{side}_shoulder_pitch_link").id
        self.elbow_clearance_enabled = self.elbow_outward_enabled = False
        self.allow_waist = bool(settings.get("allow_waist", False))
        self.solver = UpperBodyIK(model, sides=(side,), allow_waist=self.allow_waist)
        if side == "left":
            roll = self.solver.joint_names.index("left_shoulder_roll_joint")
            low, high = RIGHT_SHOULDER_ROLL_RANGE_RAD
            self.solver.low[roll] = max(self.solver.low[roll], -high)
            self.solver.high[roll] = min(self.solver.high[roll], -low)
        if not np.array_equal(self.qadr, self.solver.qpos_ids):
            raise ValueError("UpperBodyArmIK requires optional torso_joint followed by seven active arm joints")
        self.palm_body = model.body(f"{side}_palm_force_sensor").id
        self.solve_calls = 0
        self.solve_history = []
        # Explicit platform opt-in; numerical validity and joint bounds remain mandatory.
        self.execute_unconverged = False
        self.accept_unconverged_cartesian = False

    def _validate_interpolation_path(self, current_qpos, solution):
        """Validate numerical values and native bounds, without geometry gates."""
        current = np.asarray(current_qpos)
        goal = np.asarray(solution)
        if (current.shape != (self.model.nq,) or not np.all(np.isfinite(current))
                or goal.shape != self.qadr.shape or not np.all(np.isfinite(goal))):
            raise RuntimeError("UpperBodyIK requires finite qpos and arm joint values")
        if np.any(goal < self.solver.low - 1e-9) or np.any(goal > self.solver.high + 1e-9):
            raise RuntimeError("Arm target exceeds UpperBodyIK joint bounds")

    def interpolate(self, current_qpos, solution, commanded=None):
        self._validate_interpolation_path(current_qpos, solution)
        start = np.asarray(current_qpos)[self.qadr] if commanded is None else np.asarray(commanded)
        if start.shape != self.qadr.shape or not np.all(np.isfinite(start)):
            raise RuntimeError("Arm command must contain finite joint values")
        step = float(self.settings.interpolation_max_step)
        delta = np.asarray(solution) - start
        largest = float(np.max(np.abs(delta)))
        scale = min(1.0, step / largest) if largest > 0 else 1.0
        return np.clip(start + scale * delta,
                       self.solver.low, self.solver.high)

    def _solve(self, current_qpos, position, rotation, site_name, orientation_site,
               posture_reference, max_iterations, require_convergence, tolerance_stage=None,
               accept_unconverged_override=None, max_step_rad=None, max_gain=None):
        if tolerance_stage not in (None, "approach", "grasp", "test_lift", "cartesian"):
            raise ValueError(f"Unknown UpperBodyIK tolerance stage: {tolerance_stage}")
        position_tolerance = float(self.settings.solve_endpoint_position_tolerance)
        orientation_tolerance = float(self.settings.solve_endpoint_orientation_tolerance)
        if tolerance_stage == "approach":
            position_tolerance = float(self.settings.get("solve_approach_position_tolerance", position_tolerance))
            orientation_tolerance = float(self.settings.get("solve_approach_orientation_tolerance", orientation_tolerance))
        elif tolerance_stage == "test_lift":
            position_tolerance = float(self.settings.get("solve_test_lift_position_tolerance", 0.002))
        elif tolerance_stage == "cartesian":
            position_tolerance = float(self.settings.cartesian_position_tolerance)
            orientation_tolerance = float(self.settings.cartesian_orientation_tolerance)
        allow_unconverged = self.execute_unconverged and (
            tolerance_stage != "cartesian" or self.accept_unconverged_cartesian)
        if accept_unconverged_override is not None:
            allow_unconverged = bool(accept_unconverged_override)
        if not all(np.isfinite(v) and v > 0 for v in (position_tolerance, orientation_tolerance)):
            raise ValueError("UpperBodyIK endpoint tolerances must be finite and positive")
        self.data.qpos[:] = current_qpos
        mujoco.mj_forward(self.model, self.data)
        palm_rotation = self.data.xmat[self.palm_body].reshape(3, 3)
        site = self.data.site(site_name)
        source_rotation = (site.xmat.reshape(3, 3) if orientation_site
                           else self.data.xmat[self.hand_body].reshape(3, 3))
        palm_from_source = palm_rotation.T @ source_rotation
        offset = palm_rotation.T @ (site.xpos - self.data.xpos[self.palm_body])
        goal_rotation = np.asarray(rotation) @ palm_from_source.T
        goal_position = np.asarray(position) - goal_rotation @ offset
        pelvis = self.data.body("pelvis")
        world_pelvis_rotation = pelvis.xmat.reshape(3, 3)
        goal_position = world_pelvis_rotation.T @ (goal_position - pelvis.xpos)
        goal_rotation = world_pelvis_rotation.T @ goal_rotation
        quaternion = Rotation.from_matrix(goal_rotation).as_quat()[[3, 0, 1, 2]]
        posture = None
        if posture_reference is not None:
            posture = np.asarray(current_qpos).copy()
            posture[self.qadr] = posture_reference
        step_options = {} if max_step_rad is None else {"max_step_rad": float(max_step_rad)}
        if max_gain is not None:
            step_options["max_gain"] = float(max_gain)
        result = self.solver.solve(
            current_qpos, goal_position[None], quaternion[None],
            max_iterations=max_iterations,
            position_tol_m=position_tolerance,
            orientation_tol_rad=orientation_tolerance,
            orientation_scale_m=float(self.settings.solve_step_orientation_weight),
            posture_qpos=posture,
            target_frame="pelvis",
            **step_options,
        )
        self.solve_calls += 1
        self.solve_history.append({
            "status": result.status, "iterations": result.iterations,
            "target_frame": "pelvis",
            "tolerance_stage": tolerance_stage,
            "position_tolerance_m": position_tolerance,
            "orientation_tolerance_deg": float(np.degrees(orientation_tolerance)),
            "position_error_m": float(result.position_error_m[0]),
            "orientation_error_deg": float(np.degrees(result.orientation_error_rad[0])),
            "solve_time_s": result.solve_time_s,
            "converged": bool(result.converged),
            "accepted_unconverged": bool(require_convergence and not result.converged
                                          and allow_unconverged),
        })
        self.last_solve_iterations = result.iterations
        self.last_solve_converged = bool(result.converged)
        self.data.qpos[:] = result.qpos
        mujoco.mj_forward(self.model, self.data)
        if require_convergence and not result.converged and not allow_unconverged:
            raise RuntimeError(f"UpperBodyIK {result.status}: "
                               f"position={result.position_error_m[0]:.4f} m, "
                               f"rotation={np.degrees(result.orientation_error_rad[0]):.2f} deg")
        solution = result.qpos[self.qadr].copy()
        self._validate_interpolation_path(current_qpos, solution)
        if require_convergence and not result.converged and allow_unconverged and accept_unconverged_override is None:
            print(f"[IK] Continuing with unconverged UpperBodyIK result: {result.status}, "
                  f"position={result.position_error_m[0]:.4f} m, "
                  f"rotation={np.degrees(result.orientation_error_rad[0]):.2f} deg", flush=True)
        return solution

    def solve(self, current_qpos, position, rotation, site_name, orientation_site,
              *, posture_reference=None, tolerance_stage=None):
        return self._solve(current_qpos, position, rotation, site_name, orientation_site,
                           posture_reference, int(self.settings.solve_max_iterations), True, tolerance_stage)

    def solve_cartesian(self, current_qpos, position, rotation, site_name, orientation_site, *, posture_reference=None, max_iterations=None, accept_unconverged=None, max_step_rad=None, max_gain=None):
        """Waypoint solve; simulation remains strict, real opt-in accepts final iterates."""
        return self._solve(current_qpos, position, rotation, site_name, orientation_site,
                           posture_reference, int(self.settings.solve_max_iterations if max_iterations is None else max_iterations), True, "cartesian", accept_unconverged, max_step_rad, max_gain)

    def step(self, current_qpos, position, rotation, site_name, orientation_site,
             orientation_weight=None, *, posture_reference=None, tolerance_stage=None):
        return self._solve(current_qpos, position, rotation, site_name, orientation_site,
                           posture_reference, 1, False, tolerance_stage)
