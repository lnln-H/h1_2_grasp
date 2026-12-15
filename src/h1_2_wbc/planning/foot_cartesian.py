"""Ordered Cartesian waypoint tracking using the current anchored-body state."""
import numpy as np
from h1_2_wbc.planning.cartesian import CartesianSegment

MAX_IK_ITERATION_STEP_RAD = 0.02
MAX_OUTPUT_JOINT_STEP_RAD = 0.05


def track_foot_cartesian(motion, position, rotation, site_name, orientation_site):
    """Track successive waypoints and keep solving the final pose.

    The physical adapter supplies qpos with pelvis reconstructed from measured
    legs and the anchored right foot. Simulation supplies its own world qpos.
    """
    seed = motion.data.qpos.copy()
    if motion._cartesian_segment is None:
        site = motion.data.site(site_name)
        start_rotation = (site.xmat.reshape(3, 3) if orientation_site else
                          motion.data.xmat[motion.ik.hand_body].reshape(3, 3))
        motion._cartesian_segment = CartesianSegment(site.xpos, start_rotation, position, rotation)
        motion._cartesian_phase = 0.
    segment = motion._cartesian_segment
    step = min(segment.phase_step(motion.settings.ik.cartesian_linear_speed / motion._cartesian_hz,
                                  motion.settings.ik.cartesian_angular_speed / motion._cartesian_hz),
               1. - motion._cartesian_phase)
    phase = motion._cartesian_phase + step
    waypoint, orientation = segment.pose(phase)
    previous = motion.target[motion.ik_joints].copy()
    # Prefer the selected endpoint posture where the grasp planner has one.
    endpoint = getattr(motion, 'arm_posture_reference', None)
    reference = previous if endpoint is None else np.asarray(endpoint, dtype=float)
    solution = motion.ik.solve_cartesian(seed, waypoint, orientation, site_name, orientation_site,
                                         posture_reference=reference, max_iterations=10,
                                         accept_unconverged=True, max_step_rad=MAX_IK_ITERATION_STEP_RAD,
                                         max_gain=3.0)
    limits = getattr(motion, 'robot_command_limits', {})
    for index, value in zip(motion.ik_joints, solution):
        name = motion.names[index]
        if name in limits and not limits[name][0] <= value <= limits[name][1]:
            raise RuntimeError(f'{name} waypoint exceeds bridge command limits')
    motion.current_cartesian_waypoint = dict(position=waypoint.copy(), rotation=orientation.copy(),
                                             segment=segment, site_name=site_name,
                                             orientation_site=orientation_site)
    # The solver's private FK data contain the raw solution, before output clipping.
    # Save a copy for diagnostics; never use it as a readiness or safety gate.
    ik_data = getattr(motion.ik, 'data', None)
    if (ik_data is not None and getattr(motion, 'arm_ik_stage', None) == 'approach'
            and orientation_site and site_name == 'grasp_site'):
        site = ik_data.site(site_name)
        motion.pregrasp_ik_diagnostic = dict(
            position=site.xpos.copy(), rotation=site.xmat.reshape(3, 3).copy(),
            goal_position=np.asarray(position).copy(), goal_rotation=np.asarray(rotation).copy(),
            segment=segment, phase=float(phase),
            converged=getattr(motion.ik, 'last_solve_converged', None))
    max_step = MAX_OUTPUT_JOINT_STEP_RAD
    delta = solution - previous
    motion.target[motion.ik_joints] = previous + np.clip(delta, -max_step, max_step)
    motion._cartesian_phase = phase
    motion._foot_cartesian_final_target_ready = bool(
        phase >= 1. - 1e-12 and np.max(np.abs(delta)) <= max_step + 1e-12)
