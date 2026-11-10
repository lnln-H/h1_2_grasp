"""H1-2 switch experiment: edit observation, alignment and pressing here."""

import hydra
import numpy as np
from scipy.spatial.transform import Rotation

from h1_2_wbc.apps.workbench import run_experiment
from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.tasks.motion import TaskMotion


class SwitchTask:
    """Observe -> RGB-D frame pose -> align -> press -> retract -> visual verify.

    Targets are derived exclusively from image observations. Simulator hinge
    position supplies contact-stage feedback only; it is not a localization input.
    """

    def __init__(self, model, metadata, config):
        self.motion = TaskMotion(model, metadata, config)
        self.config = config
        self.cfg = config.task
        self.on = config.task.desired_on

    def reset_options(self, rng):
        """Sample initial conditions; motion targets still come only from RGB-D."""
        if not self.cfg.randomize_position:
            return {}
        region = self.cfg.position_region
        center = np.asarray(region.center, dtype=float)
        half = np.asarray(region.half_extents_yz, dtype=float)
        if center.shape != (3,) or half.shape != (2,) or not np.isfinite(center).all() or not np.isfinite(half).all() or np.any(half < 0):
            raise ValueError("Switch region needs a finite XYZ center and non-negative YZ half extents")
        position = center.copy()
        position[1:] += rng.uniform(-half, half)
        return {"switch_position": position}

    def initial_joint_positions(self, state):
        return self.motion.reset(state)

    def set_hand(self, closure):
        self.motion.set_hand(closure)

    def reset(self, state):
        self.motion.update(state)
        motion = self.motion
        self.state = state
        self.stage = "OBSERVE_SWITCH"
        self.start = state.time
        self.finished = self.success = False
        self.reason = ""
        self.events = []
        self.had_contact = False
        self.index_contact = False
        self.last_waypoint = -1.0
        self.last_offset = self.cfg.approach_distance
        self.retract_from = self.cfg.retract_start
        self.position = self.normal = self.rotation = self.up = None
        self.motion_error = {}
        self.goal = np.array(self.cfg.observe)
        self.goal_rotation = motion.wall_rotation.copy()
        self.detected_center = None
        self.visual_verified = False
        self.last_observation_attempt = -1.0
        motion.set_hand(self.cfg.pointing_closure, pointing=True)
        # This is a generic viewing posture, not the fixture's position.
        motion.move(np.array(self.cfg.observe), site_name="index_tip", rotation=motion.wall_rotation)

    def transition(self, stage):
        self.stage, self.start = stage, self.state.time
        self.events.append({"time": round(self.start, 3), "stage": stage})
        print(f"[{self.start:5.2f}s] wall switch: {stage}", flush=True)

    def fail(self, reason):
        self.finished = True
        self.success = False
        self.reason = reason
        self.transition("FAILED")

    def localize(self):
        obs = self.state.switch_observation
        if obs is None:
            return False
        center, n, up = obs["center"], obs["normal"], obs["up"]
        self.detected_center = center.copy()
        # Geometry prior: upper/lower press areas and face thickness of this
        # standard switch type; no world fixture coordinates enter this path.
        self.position = (
            center
            + up * (self.cfg.press_area_offset if self.on else -self.cfg.press_area_offset)
            + n * self.cfg.face_offset
        )
        self.normal = n.copy()
        self.up = up.copy()
        self.rotation = np.column_stack([up, n, np.cross(up, n)]) @ np.array(
            self.config.controller.tool_to_hand_rotation
        )
        return True

    def move_offset(self, offset, view_fraction=0.0):
        view_shift = self.up * self.cfg.view_up_offset + np.cross(self.up, self.normal) * self.cfg.view_side_offset
        self.goal = self.position + self.normal * offset + view_shift * view_fraction
        self.goal_rotation = self.rotation
        self.motion.move(self.goal, site_name="index_tip", rotation=self.rotation)

    def motion_ready(self, viewing=False):
        """Evaluate measured tool pose and arm settling, not elapsed time alone."""
        m, cfg = self.motion, self.cfg
        current = m.data.xmat[m.model.body("right_base_link").id].reshape(3, 3)
        dofs = m.model.jnt_dofadr[m.jids[m.arm]]
        self.motion_error = {
            "position_m": float(np.linalg.norm(m.data.site("index_tip").xpos - self.goal)),
            "orientation_deg": float(np.rad2deg(Rotation.from_matrix(self.goal_rotation @ current.T).magnitude())),
            "joint_rad": float(np.max(np.abs(m.data.qpos[m.qadr[m.arm]] - m.target[m.arm]))),
            "speed_rad_s": float(np.max(np.abs(m.data.qvel[dofs]))),
        }
        e = self.motion_error
        return (e["position_m"] <= cfg.position_tolerance
                and e["orientation_deg"] <= (cfg.view_orientation_tolerance_deg if viewing else cfg.orientation_tolerance_deg)
                and e["joint_rad"] <= np.deg2rad(cfg.joint_tolerance_deg)
                and e["speed_rad_s"] <= np.deg2rad(cfg.speed_tolerance_deg_s))

    def camera_request(self, state):
        elapsed = state.time - self.start
        due = state.time - self.last_observation_attempt >= self.cfg.observation_interval
        if self.stage == "OBSERVE_SWITCH" and elapsed > self.cfg.observe_delay and due:
            return "switch", True
        if self.stage == "ALIGN_SWITCH" and elapsed > self.cfg.align_seconds and due:
            return "switch", True
        if self.stage == "VERIFY_SWITCH" and elapsed > self.cfg.verify_delay and due:
            return "switch", True
        return None, False

    def tick(self, state):
        self.state = state
        self.motion.update(state)
        elapsed = state.time - self.start
        cfg = self.cfg
        for first, second, force in state.contacts:
            if force <= self.config.simulation.contact_force_threshold:
                continue
            if "rocker" in (first, second):
                name = second if first == "rocker" else first
                if name.startswith("right_"):
                    self.had_contact = True
                    if "index" in name:
                        self.index_contact = True
        try:
            if self.stage == "OBSERVE_SWITCH" and elapsed > cfg.observe_delay:
                if self.state.time - self.last_observation_attempt < cfg.observation_interval:
                    return
                self.last_observation_attempt = self.state.time
                if self.motion_ready(viewing=True) and self.localize():
                    self.move_offset(cfg.view_distance, 1.0)
                    self.transition("ALIGN_SWITCH")
                elif elapsed > cfg.observe_timeout:
                    self.fail(f"Observation posture/visibility timeout: {self.motion_error}; wrist cannot identify a complete frame")
            elif self.stage == "ALIGN_SWITCH" and elapsed > cfg.align_seconds:
                if state.time - self.last_observation_attempt < cfg.observation_interval:
                    return
                self.last_observation_attempt = state.time
                # Observe beside the press area so the extended finger does
                # not mask the frame. Only then approach the frozen visual pose.
                if self.motion_ready(viewing=True) and self.localize():
                    self.move_offset(cfg.approach_distance)
                    self.transition("APPROACH_SWITCH")
                elif elapsed > cfg.align_timeout:
                    self.fail(f"Alignment posture/visibility timeout: {self.motion_error}")
            elif self.stage == "APPROACH_SWITCH" and elapsed > cfg.approach_seconds:
                if self.motion_ready():
                    self.transition("PRESS")
                    self.last_waypoint = -1.0
                elif elapsed > cfg.approach_timeout:
                    self.fail(f"Approach did not settle: {self.motion_error}")
            elif self.stage == "PRESS" and self.index_contact and state.switch_on == self.on:
                self.retract_from = self.last_offset
                self.transition("RETRACT")
                self.last_waypoint = -1.0
            elif self.stage == "PRESS" and elapsed <= cfg.press_timeout:
                if elapsed - self.last_waypoint > cfg.waypoint_interval:
                    self.last_waypoint = elapsed
                    self.last_offset = cfg.approach_distance - cfg.press_travel * min(elapsed / cfg.press_seconds, 1.0)
                    self.move_offset(self.last_offset)
            elif self.stage == "PRESS" and elapsed > cfg.press_timeout:
                self.retract_from = self.last_offset
                self.transition("RETRACT")
                self.last_waypoint = -1.0
            elif self.stage == "RETRACT" and elapsed <= cfg.retract_timeout:
                if elapsed - self.last_waypoint > cfg.waypoint_interval:
                    self.last_waypoint = elapsed
                    distance = self.retract_from + (cfg.retract_distance - self.retract_from) * min(
                        elapsed / cfg.retract_seconds, 1.0
                    )
                    self.move_offset(distance, min(elapsed / cfg.retract_seconds, 1.0))
                if elapsed > cfg.retract_seconds and self.motion_ready(viewing=True):
                    self.transition("VERIFY_SWITCH")
            elif self.stage == "RETRACT" and elapsed > cfg.retract_timeout:
                self.fail(f"Retraction did not settle: {self.motion_error}")
            elif self.stage == "VERIFY_SWITCH" and elapsed > cfg.verify_delay:
                if self.state.time - self.last_observation_attempt < cfg.observation_interval:
                    return
                self.last_observation_attempt = self.state.time
                obs = self.state.switch_observation
                self.visual_verified = obs is not None and obs["state"] == self.on
                if self.visual_verified and self.index_contact:
                    self.finished = self.success = True
                    self.transition("DONE")
                elif elapsed > cfg.verify_timeout:
                    self.fail("Requested rocker state not confirmed by wrist depth after retraction")
        except RuntimeError as e:
            self.fail(str(e))

    def act(self, state):
        """Read one observation and return joint position targets."""
        self.tick(state)
        return self.motion.action()

    def result_details(self, state):
        """Report switch-specific metrics without coupling the runner to this task."""
        return {
            "switch_on": state.switch_on,
            "switch_angle": state.switch_angle,
            "visual_verified": self.visual_verified,
            "index_contact": self.index_contact,
            "motion_error": self.motion_error,
            "detected_switch_center": None if self.detected_center is None else self.detected_center.tolist(),
        }


def run(config):
    if config.task.name != "switch":
        raise ValueError("Switch experiment requires task=switch; use experiments.newton_grasp for grasp")
    angle = config.task.initial_angle
    if angle is None:
        angle = -config.scene.switch.detent_angle if config.task.desired_on else config.scene.switch.detent_angle
    config.scene.switch.initial_angle = angle
    return run_experiment(config, SwitchTask)


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="switch")
def main(config):
    run(config)


if __name__ == "__main__":
    main()
