"""Incremental Jacobian-transpose control for the H1-2 right arm."""

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


class ArmIK:
    """End-effector Jacobian IK with joint-space null-space posture control."""

    def __init__(self, model, joint_ids, settings):
        self.model = model
        self.joint_ids = np.asarray(joint_ids, dtype=int)
        self.qadr = model.jnt_qposadr[self.joint_ids]
        self.dofs = model.jnt_dofadr[self.joint_ids]
        self.settings = settings
        self.elbow_outward_enabled = bool(settings.get("elbow_outward_enabled", True))
        self.elbow_clearance_enabled = bool(settings.get("elbow_clearance_enabled", True))
        self.posture_reference_weight = float(settings.get("posture_reference_weight", 0.25))
        self.tracking_damping = settings.get("tracking_damping")
        if self.tracking_damping is not None and (
            not np.isfinite(self.tracking_damping) or self.tracking_damping <= 0
        ):
            raise ValueError("controller.ik.tracking_damping must be positive")
        self.data = mujoco.MjData(model)
        self.hand_body = model.body("right_base_link").id
        self.torso_geom = model.geom("torso_collision").id
        self.elbow_geom = model.geom("right_elbow_link_collision_0").id
        self.elbow_body = model.geom_bodyid[self.elbow_geom]
        self.torso_body = model.geom_bodyid[self.torso_geom]
        self.shoulder_body = model.body("right_shoulder_pitch_link").id
        self.shoulder_roll = list(self.joint_ids).index(model.joint("right_shoulder_roll_joint").id)

    def elbow_clearance(self, data):
        """Signed distance between the simplified torso and the elbow mesh."""
        return mujoco.mj_geomDistance(
            self.model, data, self.torso_geom, self.elbow_geom,
            max(0.2, float(self.settings.elbow_clearance)), None,
        )

    def elbow_outward_offset(self, data):
        """Signed right-elbow offset from the shoulder-to-hand line.

        The robot faces world -X in the workbench and its right side is -Y.
        Positive values therefore mean the elbow bows outward; negative values
        are the visually undesirable elbow-in posture.
        """
        shoulder = data.xpos[self.shoulder_body]
        elbow = data.xpos[self.elbow_body]
        hand = data.xpos[self.hand_body]
        span = hand - shoulder
        denominator = float(span @ span)
        if denominator < 1e-12:
            return 0.0
        fraction = float(np.clip((elbow - shoulder) @ span / denominator, 0.0, 1.0))
        line_y = shoulder[1] + fraction * span[1]
        return float(line_y - elbow[1])

    def _elbow_outward_gradient(self, data):
        """Approximate gradient of outward offset with the line fraction fixed."""
        m = self.model
        shoulder = data.xpos[self.shoulder_body]
        elbow = data.xpos[self.elbow_body]
        hand = data.xpos[self.hand_body]
        span = hand - shoulder
        denominator = float(span @ span)
        if denominator < 1e-12:
            return np.zeros(len(self.dofs))
        fraction = float(np.clip((elbow - shoulder) @ span / denominator, 0.0, 1.0))
        shoulder_jac = np.zeros((3, m.nv))
        elbow_jac = np.zeros((3, m.nv))
        hand_jac = np.zeros((3, m.nv))
        mujoco.mj_jacBody(m, data, shoulder_jac, None, self.shoulder_body)
        mujoco.mj_jacBody(m, data, elbow_jac, None, self.elbow_body)
        mujoco.mj_jacBody(m, data, hand_jac, None, self.hand_body)
        line_jac = (1.0 - fraction) * shoulder_jac + fraction * hand_jac
        return line_jac[1, self.dofs] - elbow_jac[1, self.dofs]

    def _pose_error(self, data, position, rotation, site_name, orientation_site):
        """Return translational and rotational errors for one Cartesian goal."""
        sid = self.model.site(site_name).id
        dp = np.asarray(position) - data.site_xpos[sid]
        current_rotation = (
            data.site_xmat[sid].reshape(3, 3)
            if orientation_site
            else data.xmat[self.hand_body].reshape(3, 3)
        )
        dr = Rotation.from_matrix(rotation @ current_rotation.T).as_rotvec()
        return dp, dr

    def _elbow_gradient(self, data):
        """Gradient of signed clearance using closest-point Jacobians."""
        m = self.model
        segment = np.zeros(6)
        distance = mujoco.mj_geomDistance(
            m, data, self.torso_geom, self.elbow_geom,
            max(0.2, float(self.settings.elbow_clearance)), segment,
        )
        if distance >= self.settings.elbow_clearance:
            return np.zeros(len(self.dofs))
        direction = segment[3:] - segment[:3]
        length = np.linalg.norm(direction)
        if length < 1e-9:
            return np.zeros(len(self.dofs))
        direction *= (1.0 if distance >= 0 else -1.0) / length
        elbow_jac = np.zeros((3, m.nv))
        torso_jac = np.zeros((3, m.nv))
        mujoco.mj_jac(m, data, elbow_jac, None, segment[3:], self.elbow_body)
        mujoco.mj_jac(m, data, torso_jac, None, segment[:3], self.torso_body)
        return direction @ (elbow_jac[:, self.dofs] - torso_jac[:, self.dofs])

    def step(
        self, current_qpos, position, rotation, site_name, orientation_site,
        orientation_weight=None, *, posture_reference=None,
    ):
        """End-effector Jacobian update plus joint-space null-space posture.

        Only joint bounds are enforced. Backtracking accepts a step only when
        the weighted Cartesian error does not increase (within roundoff).
        """
        m, d, cfg = self.model, self.data, self.settings
        d.qpos[:] = current_qpos
        low = m.jnt_range[self.joint_ids, 0] + cfg.joint_margin
        high = m.jnt_range[self.joint_ids, 1] - cfg.joint_margin
        q = np.clip(d.qpos[self.qadr], low, high)
        d.qpos[self.qadr] = q
        mujoco.mj_forward(m, d)
        sid = m.site(site_name).id
        dp, dr = self._pose_error(d, position, rotation, site_name, orientation_site)
        weight = float(cfg.orientation_weight if orientation_weight is None else orientation_weight)
        step_limit = float(cfg.max_step)
        error = np.r_[dp, weight * dr]
        initial_cost = float(error @ error)
        jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
        mujoco.mj_jacSite(m, d, jp, jr, sid)
        if not orientation_site:
            mujoco.mj_jacBody(m, d, None, jr, self.hand_body)
        jac = np.vstack((jp[:, self.dofs], weight * jr[:, self.dofs]))
        direction = jac.T @ error
        # Freeze primary-task directions that point out of active joint bounds.
        active = ~(((q <= low + 1e-9) & (direction < 0))
                   | ((q >= high - 1e-9) & (direction > 0)))
        direction[~active] = 0.
        image = jac @ direction
        denominator = float(image @ image)
        gain = min(float(cfg.transpose_gain), float(direction @ direction) / denominator) if denominator > 1e-15 else 0.
        primary = gain * direction
        null_step = np.zeros_like(q)
        if posture_reference is not None:
            reference = np.asarray(posture_reference, dtype=float)
            if reference.shape != q.shape or not np.isfinite(reference).all():
                raise ValueError("IK posture reference must contain finite arm joint angles")
            active_jac = jac[:, active]
            _, singular, vh = np.linalg.svd(active_jac, full_matrices=False)
            rank = np.count_nonzero(singular > cfg.singular_tolerance)
            projector = np.eye(np.count_nonzero(active)) - vh[:rank].T @ vh[:rank]
            null_step[active] = projector @ (
                self.posture_reference_weight * (np.clip(reference, low, high) - q)
            )[active]

        # Retry the primary task alone if nonlinear null-space motion prevents
        # descent. A null-space preference must not block Cartesian progress.
        for direction in (primary + null_step, primary):
            joint_norm = float(np.linalg.norm(direction))
            delta = direction * min(1., step_limit / joint_norm) if joint_norm > 0 else direction
            for backtracks in range(int(getattr(cfg, 'solve_backtracks', 12))):
                candidate = np.clip(q + delta, low, high)
                d.qpos[self.qadr] = candidate
                mujoco.mj_forward(m, d)
                cdp, cdr = self._pose_error(d, position, rotation, site_name, orientation_site)
                candidate_error = np.r_[cdp, weight * cdr]
                cost = float(candidate_error @ candidate_error)
                moving = float(np.max(np.abs(candidate - q))) > 1e-12
                if np.isfinite(cost) and moving and cost <= initial_cost + 1e-14:
                    self.last_step_error = (np.sqrt(initial_cost), np.sqrt(cost))
                    self.last_step_limit = step_limit
                    return candidate
                delta *= .5
        d.qpos[self.qadr] = q
        mujoco.mj_forward(m, d)
        self.last_step_error = (np.sqrt(initial_cost), np.sqrt(initial_cost))
        self.last_step_limit = step_limit
        return q.copy()

    def solve(self, current_qpos, position, rotation, site_name, orientation_site, *, posture_reference=None):
        """Solve one Cartesian goal completely, without advancing simulation time.

        ``step`` remains the observed-state incremental controller.  This method
        repeatedly applies that same bounded update to a private kinematic state,
        then returns one final joint configuration for joint-space interpolation.
        No further IK work is needed until the Cartesian goal changes.
        """
        m, d, cfg = self.model, self.data, self.settings
        working_qpos = np.asarray(current_qpos, dtype=float).copy()
        position = np.asarray(position, dtype=float)
        rotation = np.asarray(rotation, dtype=float)
        self.last_solve_errors = []
        self.last_solve_iterations = 0
        self.last_solve_step_limits = []
        for _ in range(int(cfg.solve_max_iterations)):
            d.qpos[:] = working_qpos
            mujoco.mj_forward(m, d)
            dp, dr = self._pose_error(d, position, rotation, site_name, orientation_site)
            self.last_solve_errors.append(float(np.linalg.norm(
                np.r_[dp, cfg.solve_step_orientation_weight * dr])))
            if (np.linalg.norm(dp) <= cfg.solve_endpoint_position_tolerance
                    and np.linalg.norm(dr) <= cfg.solve_endpoint_orientation_tolerance):
                break
            candidate = self.step(
                working_qpos,
                position,
                rotation,
                site_name,
                orientation_site,
                orientation_weight=cfg.solve_step_orientation_weight,
                posture_reference=posture_reference,
            )
            if np.max(np.abs(candidate - working_qpos[self.qadr])) <= cfg.solve_stall_tolerance:
                break
            working_qpos[self.qadr] = candidate
            self.last_solve_step_limits.append(getattr(self, 'last_step_limit', getattr(cfg, 'max_step', 0.)))
            self.last_solve_iterations += 1

        # Keep only the Jacobian iterate. Callers check its endpoint residual;
        # a stalled or exhausted iteration never invokes another optimizer.
        solution = working_qpos[self.qadr].copy()
        d.qpos[:] = working_qpos
        mujoco.mj_forward(m, d)
        dp, dr = self._pose_error(d, position, rotation, site_name, orientation_site)
        self.last_solve_errors.append(float(np.linalg.norm(
            np.r_[dp, cfg.solve_step_orientation_weight * dr])))
        self._validate_interpolation_path(current_qpos, solution)
        return solution

    def interpolate(self, current_qpos, solution, commanded=None):
        """Take one collision-checked joint-space step toward a cached solution."""
        m, d, cfg = self.model, self.data, self.settings
        d.qpos[:] = current_qpos
        mujoco.mj_forward(m, d)
        measured_clearance = self.elbow_clearance(d)
        measured_outward = self.elbow_outward_offset(d)
        q = (
            d.qpos[self.qadr].copy()
            if commanded is None
            else np.asarray(commanded, dtype=float).copy()
        )
        delta = np.asarray(solution, dtype=float) - q
        largest = float(np.max(np.abs(delta)))
        scale = min(1.0, cfg.interpolation_max_step / largest) if largest > 0.0 else 1.0
        dq = scale * delta
        low = m.jnt_range[self.joint_ids, 0] + cfg.joint_margin
        high = m.jnt_range[self.joint_ids, 1] - cfg.joint_margin
        required = min(measured_clearance, cfg.min_elbow_clearance)
        required_outward = min(measured_outward, cfg.min_elbow_outward_offset)

        for _ in range(int(cfg.clearance_backtracks)):
            candidate = np.clip(q + dq, low, high)
            d.qpos[self.qadr] = candidate
            mujoco.mj_forward(m, d)
            if (
                (not self.elbow_clearance_enabled or self.elbow_clearance(d) >= required - 1e-6)
                and (not self.elbow_outward_enabled
                     or self.elbow_outward_offset(d) >= required_outward - 1e-6)
            ):
                return candidate
            dq *= 0.5
        return q

    def _validate_interpolation_path(self, current_qpos, solution):
        """Reject a direct joint interpolation that violates elbow clearance."""
        if not self.elbow_clearance_enabled and not self.elbow_outward_enabled:
            return
        m, d, cfg = self.model, self.data, self.settings
        start_qpos = np.asarray(current_qpos, dtype=float).copy()
        start = start_qpos[self.qadr].copy()
        d.qpos[:] = start_qpos
        mujoco.mj_forward(m, d)
        required = min(self.elbow_clearance(d), cfg.min_elbow_clearance)
        required_outward = min(
            self.elbow_outward_offset(d), cfg.min_elbow_outward_offset
        )
        segments = max(
            1,
            int(np.ceil(np.max(np.abs(solution - start)) / cfg.interpolation_max_step)),
        )
        for fraction in np.linspace(0.0, 1.0, segments + 1)[1:]:
            d.qpos[:] = start_qpos
            d.qpos[self.qadr] = start + fraction * (solution - start)
            mujoco.mj_forward(m, d)
            if (
                (self.elbow_clearance_enabled and self.elbow_clearance(d) < required - 1e-6)
                or (self.elbow_outward_enabled
                    and self.elbow_outward_offset(d) < required_outward - 1e-6)
            ):
                raise RuntimeError(
                    "One-shot IK found a pose, but its direct joint-space interpolation "
                    "violates an elbow clearance or outward-posture constraint"
                )
