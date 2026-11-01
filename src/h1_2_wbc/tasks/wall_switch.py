"""RGB-D wall switch task state machine."""

import numpy as np


class SwitchTask:
    """Observe -> RGB-D frame pose -> align -> press -> retract -> visual verify.

    Targets are derived exclusively from image observations. Simulator hinge
    position supplies contact-stage feedback only; it is not a localization input.
    """

    def __init__(self, bench, on=True):
        self.w = bench
        self.cfg = bench.env.settings.task
        self.on = on
        self.stage = "OBSERVE_SWITCH"
        self.start = bench.data.time
        self.finished = self.success = False
        self.reason = ""
        self.events = []
        self.had_contact = False
        self.index_contact = False
        self.last_waypoint = -1.0
        self.last_offset = self.cfg.approach_distance
        self.retract_from = self.cfg.retract_start
        self.position = self.normal = self.rotation = None
        self.detected_center = None
        self.visual_verified = False
        self.last_observation_attempt = -1.0
        bench.set_hand(self.cfg.pointing_closure, pointing=True)
        # This is a generic viewing posture, not the fixture's position.
        bench.move(
            np.array(bench.config["wall_observe_tip"]), site_name="index_tip", rotation=bench.controller.wall_rotation
        )

    def transition(self, stage):
        self.stage, self.start = stage, self.w.data.time
        self.events.append({"time": round(self.start, 3), "stage": stage})
        print(f"[{self.start:5.2f}s] wall switch: {stage}", flush=True)

    def fail(self, reason):
        self.finished = True
        self.success = False
        self.reason = reason
        self.transition("FAILED")

    def localize(self):
        self.w.render_camera(True)
        obs = self.w.switch_observation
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
        self.rotation = np.column_stack([up, n, np.cross(up, n)]) @ np.array(
            self.w.env.settings.controller.tool_to_hand_rotation
        )
        return True

    def move_offset(self, offset):
        self.w.move(self.position + self.normal * offset, site_name="index_tip", rotation=self.rotation)

    def tick(self):
        elapsed = self.w.data.time - self.start
        cfg = self.cfg
        for first, second, force in self.w.env.contact_bodies():
            if force <= self.w.env.settings.simulation.contact_force_threshold:
                continue
            if "rocker" in (first, second):
                name = second if first == "rocker" else first
                if name.startswith("right_"):
                    self.had_contact = True
                    if "index" in name:
                        self.index_contact = True
        try:
            if self.stage == "OBSERVE_SWITCH" and elapsed > cfg.observe_delay:
                if self.w.data.time - self.last_observation_attempt < cfg.observation_interval:
                    return
                self.last_observation_attempt = self.w.data.time
                if self.localize():
                    self.move_offset(cfg.approach_distance)
                    self.transition("ALIGN_SWITCH")
                elif elapsed > cfg.observe_timeout:
                    self.fail("Wrist RGB-D cannot identify a complete blue switch frame")
            elif self.stage == "ALIGN_SWITCH" and elapsed > cfg.align_seconds:
                # Re-estimate at close range before committing to contact.
                if not self.localize():
                    self.fail("Switch lost from wrist view before pressing")
                else:
                    self.move_offset(cfg.approach_distance)
                    self.transition("APPROACH_SWITCH")
            elif self.stage == "APPROACH_SWITCH" and elapsed > cfg.approach_seconds:
                self.transition("PRESS")
                self.last_waypoint = -1.0
            elif self.stage == "PRESS" and self.index_contact and self.w.switch_state == self.on:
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
                    self.move_offset(distance)
            elif self.stage == "RETRACT" and elapsed > cfg.retract_timeout:
                self.transition("VERIFY_SWITCH")
            elif self.stage == "VERIFY_SWITCH" and elapsed > cfg.verify_delay:
                if self.w.data.time - self.last_observation_attempt < cfg.observation_interval:
                    return
                self.last_observation_attempt = self.w.data.time
                self.w.render_camera(True)
                obs = self.w.switch_observation
                self.visual_verified = obs is not None and obs["state"] == self.on
                if self.visual_verified and self.index_contact:
                    self.finished = self.success = True
                    self.transition("DONE")
                elif elapsed > cfg.verify_timeout:
                    self.fail("Requested rocker state not confirmed by wrist depth after retraction")
        except RuntimeError as e:
            self.fail(str(e))
