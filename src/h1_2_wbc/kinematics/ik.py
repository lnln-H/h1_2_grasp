"""Incremental Jacobian-transpose control for the H1-2 right arm."""

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation


class ArmIK:
    """Advance the wrist toward a pose and use redundancy to open the elbow."""

    def __init__(self, model, joint_ids, settings):
        self.model = model
        self.joint_ids = np.asarray(joint_ids, dtype=int)
        self.qadr = model.jnt_qposadr[self.joint_ids]
        self.dofs = model.jnt_dofadr[self.joint_ids]
        self.settings = settings
        self.data = mujoco.MjData(model)
        self.hand_body = model.body("right_base_link").id
        self.torso_geom = model.geom("torso_collision").id
        self.elbow_geom = model.geom("right_elbow_link_collision_0").id
        self.elbow_body = model.geom_bodyid[self.elbow_geom]
        self.torso_body = model.geom_bodyid[self.torso_geom]
        self.shoulder_roll = list(self.joint_ids).index(model.joint("right_shoulder_roll_joint").id)

    def elbow_clearance(self, data):
        """Signed distance between the simplified torso and the elbow mesh."""
        return mujoco.mj_geomDistance(
            self.model, data, self.torso_geom, self.elbow_geom,
            max(0.2, float(self.settings.elbow_clearance)), None,
        )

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

    def step(self, current_qpos, position, rotation, site_name, orientation_site):
        """Compute one bounded Jacobian-transpose update from measured qpos."""
        m, d, cfg = self.model, self.data, self.settings
        d.qpos[:] = current_qpos
        mujoco.mj_forward(m, d)
        q = d.qpos[self.qadr].copy()
        sid = m.site(site_name).id
        dp = np.asarray(position) - d.site_xpos[sid]
        current_rotation = d.site_xmat[sid].reshape(3, 3) if orientation_site else d.xmat[self.hand_body].reshape(3, 3)
        dr = Rotation.from_matrix(rotation @ current_rotation.T).as_rotvec()
        jacp = np.zeros((3, m.nv))
        jacr = np.zeros((3, m.nv))
        mujoco.mj_jacSite(m, d, jacp, jacr, sid)
        if not orientation_site:
            mujoco.mj_jacBody(m, d, None, jacr, self.hand_body)
        jac = np.vstack((jacp[:, self.dofs], cfg.orientation_weight * jacr[:, self.dofs]))
        error = np.r_[dp, cfg.orientation_weight * dr]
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
        # SVD is used only to construct the exact null-space projector; no
        # Jacobian inverse or pseudoinverse is used for the primary task.
        active_jac = jac[:, active]
        _, singular, vh = np.linalg.svd(active_jac, full_matrices=False)
        rank = np.count_nonzero(singular > cfg.singular_tolerance)
        projector = np.eye(np.count_nonzero(active)) - vh[:rank].T @ vh[:rank]
        clearance = self.elbow_clearance(d)
        deficit = max(0.0, cfg.elbow_clearance - clearance)
        secondary = cfg.elbow_clearance_weight * deficit * self._elbow_gradient(d)
        secondary[self.shoulder_roll] += cfg.shoulder_roll_weight * min(
            0.0, cfg.shoulder_roll_target - q[self.shoulder_roll]
        )
        dq[active] += projector @ secondary[active]
        # At the clearance boundary, remove only the component that moves the
        # elbow into the torso instead of stopping the whole Cartesian task.
        if clearance < cfg.elbow_clearance:
            gradient = self._elbow_gradient(d)
            gradient[~active] = 0.0
            norm_squared = float(gradient @ gradient)
            minimum_change = 0.1 * (cfg.elbow_clearance - clearance)
            projected_change = float(gradient @ dq)
            if norm_squared > 1e-12 and projected_change < minimum_change:
                dq += ((minimum_change - projected_change) / norm_squared) * gradient
        max_component = np.max(np.abs(dq))
        if max_component > cfg.max_step:
            dq *= cfg.max_step / max_component
        # Reject a step that introduces elbow/torso overlap. If already too
        # close, require it to avoid decreasing clearance further.
        required = min(clearance, cfg.min_elbow_clearance)
        for _ in range(int(cfg.clearance_backtracks)):
            candidate = np.clip(q + dq, low, high)
            d.qpos[self.qadr] = candidate
            mujoco.mj_forward(m, d)
            if self.elbow_clearance(d) >= required - 1e-6:
                return candidate
            dq *= 0.5
        return q
