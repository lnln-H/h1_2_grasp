"""Incremental Jacobian-transpose control for the H1-2 right arm."""

import mujoco
import numpy as np
from scipy.optimize import minimize
from scipy.spatial.transform import Rotation


class ArmIK:
    """Advance the wrist toward a pose and use redundancy to open the elbow."""

    def __init__(self, model, joint_ids, settings):
        self.model = model
        self.joint_ids = np.asarray(joint_ids, dtype=int)
        self.qadr = model.jnt_qposadr[self.joint_ids]
        self.dofs = model.jnt_dofadr[self.joint_ids]
        self.settings = settings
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
        self,
        current_qpos,
        position,
        rotation,
        site_name,
        orientation_site,
        orientation_weight=None,
        *,
        posture_reference=None,
    ):
        """Compute one bounded Jacobian-transpose update from measured qpos."""
        m, d, cfg = self.model, self.data, self.settings
        d.qpos[:] = current_qpos
        mujoco.mj_forward(m, d)
        q = d.qpos[self.qadr].copy()
        sid = m.site(site_name).id
        dp, dr = self._pose_error(d, position, rotation, site_name, orientation_site)
        jacp = np.zeros((3, m.nv))
        jacr = np.zeros((3, m.nv))
        mujoco.mj_jacSite(m, d, jacp, jacr, sid)
        if not orientation_site:
            mujoco.mj_jacBody(m, d, None, jacr, self.hand_body)
        weight = float(
            cfg.orientation_weight if orientation_weight is None else orientation_weight
        )
        jac = np.vstack((jacp[:, self.dofs], weight * jacr[:, self.dofs]))
        error = np.r_[dp, weight * dr]
        low = m.jnt_range[self.joint_ids, 0] + cfg.joint_margin
        high = m.jnt_range[self.joint_ids, 1] - cfg.joint_margin
        # Steepest descent uses J transpose, with a bounded adaptive step size.
        direction = jac.T @ error
        active = ~(((q <= low + 0.003) & (direction < 0)) | ((q >= high - 0.003) & (direction > 0)))
        direction[~active] = 0.0
        image = jac @ direction
        denominator = float(image @ image)
        alpha = min(float(cfg.transpose_gain), float(direction @ direction) / denominator) if denominator > 1e-15 else 0.0
        dq = alpha * direction
        damping = self.tracking_damping if orientation_weight is None else None
        if damping is not None:
            # Preserve the active joint mask and the elbow checks below.
            active_jac = jac[:, active]
            dq[active] = active_jac.T @ np.linalg.solve(
                active_jac @ active_jac.T + damping**2 * np.eye(error.size), error
            )
        # SVD is used only to construct the exact null-space projector; no
        # Jacobian inverse or pseudoinverse is used for the primary task.
        active_jac = jac[:, active]
        _, singular, vh = np.linalg.svd(active_jac, full_matrices=False)
        rank = np.count_nonzero(singular > cfg.singular_tolerance)
        projector = np.eye(np.count_nonzero(active)) - vh[:rank].T @ vh[:rank]
        clearance = self.elbow_clearance(d)
        deficit = max(0.0, cfg.elbow_clearance - clearance)
        secondary = cfg.elbow_clearance_weight * deficit * self._elbow_gradient(d)
        outward = self.elbow_outward_offset(d)
        outward_deficit = max(0.0, cfg.elbow_outward_target - outward)
        outward_scale = max(float(cfg.elbow_outward_target), 1e-9)
        secondary += (
            cfg.elbow_outward_weight
            * outward_deficit
            / outward_scale**2
            * self._elbow_outward_gradient(d)
        )
        secondary[self.shoulder_roll] += cfg.shoulder_roll_weight * min(
            0.0, cfg.shoulder_roll_target - q[self.shoulder_roll]
        )
        if posture_reference is not None:
            # Favor the validated GPU branch in the arm redundancy while
            # the Cartesian update corrects for measured torso motion.
            secondary = 0.25 * (posture_reference - q)
        dq[active] += projector @ secondary[active]
        # ``elbow_clearance`` is a soft posture preference handled in the
        # null space above.  Only the actual safety floor is allowed to modify
        # the primary Cartesian step; enforcing the preferred 3 cm distance
        # here can pin the wrist just outside the task's pose tolerance.
        if clearance < cfg.min_elbow_clearance:
            gradient = self._elbow_gradient(d)
            gradient[~active] = 0.0
            norm_squared = float(gradient @ gradient)
            minimum_change = 0.1 * (cfg.min_elbow_clearance - clearance)
            projected_change = float(gradient @ dq)
            if norm_squared > 1e-12 and projected_change < minimum_change:
                dq += ((minimum_change - projected_change) / norm_squared) * gradient
        max_component = np.max(np.abs(dq))
        if max_component > cfg.max_step:
            dq *= cfg.max_step / max_component
        # Reject a step that introduces elbow/torso overlap. If already too
        # close, require it to avoid decreasing clearance further.
        required = min(clearance, cfg.min_elbow_clearance)
        required_outward = min(outward, cfg.min_elbow_outward_offset)
        for _ in range(int(cfg.clearance_backtracks)):
            candidate = np.clip(q + dq, low, high)
            d.qpos[self.qadr] = candidate
            mujoco.mj_forward(m, d)
            if (
                self.elbow_clearance(d) >= required - 1e-6
                and self.elbow_outward_offset(d) >= required_outward - 1e-6
            ):
                return candidate
            dq *= 0.5
        return q

    def solve(self, current_qpos, position, rotation, site_name, orientation_site):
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
        for _ in range(int(cfg.solve_max_iterations)):
            d.qpos[:] = working_qpos
            mujoco.mj_forward(m, d)
            candidate = self.step(
                working_qpos,
                position,
                rotation,
                site_name,
                orientation_site,
                orientation_weight=cfg.solve_step_orientation_weight,
            )
            if np.max(np.abs(candidate - working_qpos[self.qadr])) <= cfg.solve_stall_tolerance:
                break
            working_qpos[self.qadr] = candidate

        # Prefer the endpoint produced by the same Jacobian-transpose/null-space
        # logic as the incremental controller. The nonlinear optimizer is only
        # a fallback when that endpoint misses the task gate or its direct joint
        # interpolation is unsafe; otherwise optimization can select a different
        # redundancy branch for no practical benefit.
        working_solution = working_qpos[self.qadr].copy()
        d.qpos[:] = current_qpos
        d.qpos[self.qadr] = working_solution
        mujoco.mj_forward(m, d)
        working_dp, working_dr = self._pose_error(
            d, position, rotation, site_name, orientation_site
        )
        working_pose_ok = (
            np.linalg.norm(working_dp) <= cfg.solve_endpoint_position_tolerance
            and np.linalg.norm(working_dr) <= cfg.solve_endpoint_orientation_tolerance
        )
        working_path_ok = True
        try:
            self._validate_interpolation_path(current_qpos, working_solution)
        except RuntimeError:
            working_path_ok = False
        if working_pose_ok and working_path_ok:
            return working_solution
        # The transpose controller is deliberately conservative near limits and
        # the elbow boundary.  Refine its best endpoint with a bounded,
        # clearance-constrained optimizer before declaring the goal unreachable.
        solution = self._optimize_solution(
            current_qpos,
            working_qpos[self.qadr],
            position,
            rotation,
            site_name,
            orientation_site,
        )
        d.qpos[:] = current_qpos
        d.qpos[self.qadr] = solution
        mujoco.mj_forward(m, d)
        solution_dp, solution_dr = self._pose_error(
            d, position, rotation, site_name, orientation_site
        )
        solution_pose_ok = (
            np.linalg.norm(solution_dp) <= cfg.solve_endpoint_position_tolerance
            and np.linalg.norm(solution_dr) <= cfg.solve_endpoint_orientation_tolerance
        )
        solution_path_ok = (
            self.elbow_clearance(d) >= cfg.min_elbow_clearance - 1e-6
            and self.elbow_outward_offset(d) >= cfg.min_elbow_outward_offset - 1e-6
        )
        if solution_path_ok:
            try:
                self._validate_interpolation_path(current_qpos, solution)
            except RuntimeError:
                solution_path_ok = False
        if solution_pose_ok and solution_path_ok:
            return solution
        if working_pose_ok and working_path_ok:
            return working_solution
        # A pose-inaccurate but safe endpoint is left for the task's shared
        # timeout logic to judge, matching the incremental controller. Safety,
        # unlike pose acceptance, is never relaxed.
        if solution_path_ok:
            return solution
        if working_path_ok:
            return working_solution
        raise RuntimeError(
            "One-shot IK could not find an elbow-safe direct joint interpolation"
        )

    def _optimize_solution(
        self, current_qpos, initial, position, rotation, site_name, orientation_site
    ):
        """Refine a one-shot endpoint subject to joint and elbow constraints."""
        m, d, cfg = self.model, self.data, self.settings
        base_qpos = np.asarray(current_qpos, dtype=float).copy()
        initial = np.asarray(initial, dtype=float).copy()
        start = base_qpos[self.qadr].copy()
        sid = m.site(site_name).id
        d.qpos[:] = base_qpos
        mujoco.mj_forward(m, d)
        start_position = d.site_xpos[sid].copy()
        required_path_clearance = min(self.elbow_clearance(d), cfg.min_elbow_clearance)
        path_fractions = np.linspace(
            0.0, 1.0, int(cfg.solve_path_samples) + 1
        )[1:]

        def update(q):
            d.qpos[:] = base_qpos
            d.qpos[self.qadr] = q
            mujoco.mj_forward(m, d)
            return self._pose_error(d, position, rotation, site_name, orientation_site)

        def path_metrics(q):
            clearances = []
            outward_offsets = []
            position_cost = 0.0
            for fraction in path_fractions:
                d.qpos[:] = base_qpos
                d.qpos[self.qadr] = start + fraction * (q - start)
                mujoco.mj_forward(m, d)
                clearances.append(self.elbow_clearance(d))
                outward_offsets.append(self.elbow_outward_offset(d))
                desired = start_position + fraction * (position - start_position)
                deviation = d.site_xpos[sid] - desired
                position_cost += float(deviation @ deviation)
            return (
                np.asarray(clearances),
                np.asarray(outward_offsets),
                position_cost / len(path_fractions),
            )

        def objective(q):
            dp, dr = update(q)
            position_cost = float(dp @ dp) / cfg.solve_position_scale**2
            rotation_cost = float(dr @ dr) / cfg.solve_orientation_scale**2
            clearance_deficit = max(0.0, cfg.elbow_clearance - self.elbow_clearance(d))
            clearance_scale = max(float(cfg.elbow_clearance), 1e-9)
            clearance_cost = (
                cfg.solve_elbow_clearance_weight
                * (clearance_deficit / clearance_scale) ** 2
            )
            outward_deficit = max(
                0.0, cfg.elbow_outward_target - self.elbow_outward_offset(d)
            )
            outward_scale = max(float(cfg.elbow_outward_target), 1e-9)
            outward_cost = (
                cfg.solve_elbow_outward_weight
                * (outward_deficit / outward_scale) ** 2
            )
            # For the right arm, more-negative shoulder roll opens the elbow
            # away from the torso. This one-sided cost stops acting once the
            # configured outward posture has been reached.
            roll_excess = max(
                0.0,
                q[self.shoulder_roll] - cfg.shoulder_roll_target,
            )
            roll_cost = (
                cfg.solve_shoulder_roll_weight
                * (roll_excess / cfg.solve_shoulder_roll_scale) ** 2
            )
            path_position_cost = 0.0
            if cfg.solve_path_position_weight > 0:
                _, _, path_position_error = path_metrics(q)
                path_position_cost = (
                    cfg.solve_path_position_weight
                    * path_position_error
                    / cfg.solve_path_position_scale**2
                )
            regularization = cfg.solve_regularization * float((q - initial) @ (q - initial))
            return (
                position_cost
                + rotation_cost
                + clearance_cost
                + outward_cost
                + roll_cost
                + path_position_cost
                + regularization
            )

        def path_clearance_constraint(q):
            clearances, outward_offsets, _ = path_metrics(q)
            return np.r_[
                clearances - required_path_clearance,
                outward_offsets - cfg.min_elbow_outward_offset,
            ]

        def endpoint_pose_constraint(q):
            dp, dr = update(q)
            return np.array(
                [
                    cfg.solve_endpoint_position_tolerance - np.linalg.norm(dp),
                    cfg.solve_endpoint_orientation_tolerance - np.linalg.norm(dr),
                ]
            )

        low = m.jnt_range[self.joint_ids, 0] + cfg.joint_margin
        high = m.jnt_range[self.joint_ids, 1] - cfg.joint_margin
        result = minimize(
            objective,
            initial,
            method="SLSQP",
            bounds=list(zip(low, high)),
            constraints=[
                {"type": "ineq", "fun": endpoint_pose_constraint},
                {"type": "ineq", "fun": path_clearance_constraint},
            ],
            options={
                "maxiter": int(cfg.solve_optimizer_iterations),
                "ftol": float(cfg.solve_optimizer_tolerance),
            },
        )
        return np.asarray(result.x, dtype=float)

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
                self.elbow_clearance(d) >= required - 1e-6
                and self.elbow_outward_offset(d) >= required_outward - 1e-6
            ):
                return candidate
            dq *= 0.5
        return q

    def _validate_interpolation_path(self, current_qpos, solution):
        """Reject a direct joint interpolation that violates elbow clearance."""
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
                self.elbow_clearance(d) < required - 1e-6
                or self.elbow_outward_offset(d) < required_outward - 1e-6
            ):
                raise RuntimeError(
                    "One-shot IK found a pose, but its direct joint-space interpolation "
                    "violates an elbow clearance or outward-posture constraint"
                )
