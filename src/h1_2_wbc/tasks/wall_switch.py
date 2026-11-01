"""RGB-D wall switch task state machine."""

import numpy as np

from h1_2_wbc.controllers.workbench_constants import TOOL_TO_HAND_ROTATION, WALL_ROTATION


class SwitchTask:
    """Observe -> RGB-D frame pose -> align -> press -> retract -> visual verify.

    Targets are derived exclusively from image observations. Simulator hinge
    position supplies contact-stage feedback only; it is not a localization input.
    """

    def __init__(self, bench, on=True):
        self.w = bench
        self.on = on
        self.stage = "OBSERVE_SWITCH"
        self.start = bench.data.time
        self.finished = self.success = False
        self.reason = ""
        self.events = []
        self.had_contact = False
        self.index_contact = False
        self.last_waypoint = -1.0
        self.last_offset = 0.10
        self.retract_from = -0.025
        self.position = self.normal = self.rotation = None
        self.detected_center = None
        self.visual_verified = False
        self.last_observation_attempt = -1.0
        bench.set_hand(0.85, pointing=True)
        # This is a generic viewing posture, not the fixture's position.
        bench.move(np.array(bench.config["wall_observe_tip"]), site_name="index_tip", rotation=WALL_ROTATION)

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
        self.position = center + up * (0.023 if self.on else -0.023) + n * 0.016
        self.normal = n.copy()
        self.rotation = np.column_stack([up, n, np.cross(up, n)]) @ TOOL_TO_HAND_ROTATION
        return True

    def move_offset(self, offset):
        self.w.move(self.position + self.normal * offset, site_name="index_tip", rotation=self.rotation)

    def tick(self):
        elapsed = self.w.data.time - self.start
        rocker = self.w.model.geom("switch_rocker").id
        for i in range(self.w.data.ncon):
            c = self.w.data.contact[i]
            if rocker in (c.geom1, c.geom2):
                other = c.geom2 if c.geom1 == rocker else c.geom1
                name = self.w.model.body(self.w.model.geom_bodyid[other]).name
                if name.startswith("right_"):
                    self.had_contact = True
                    if "index" in name:
                        self.index_contact = True
        try:
            if self.stage == "OBSERVE_SWITCH" and elapsed > 3.0:
                if self.w.data.time - self.last_observation_attempt < 0.15:
                    return
                self.last_observation_attempt = self.w.data.time
                if self.localize():
                    self.move_offset(0.10)
                    self.transition("ALIGN_SWITCH")
                elif elapsed > 7.0:
                    self.fail("Wrist RGB-D cannot identify a complete blue switch frame")
            elif self.stage == "ALIGN_SWITCH" and elapsed > 4.0:
                # Re-estimate at close range before committing to contact.
                if not self.localize():
                    self.fail("Switch lost from wrist view before pressing")
                else:
                    self.move_offset(0.10)
                    self.transition("APPROACH_SWITCH")
            elif self.stage == "APPROACH_SWITCH" and elapsed > 2.0:
                self.transition("PRESS")
                self.last_waypoint = -1.0
            elif self.stage == "PRESS" and self.index_contact and self.w.switch_state == self.on:
                self.retract_from = self.last_offset
                self.transition("RETRACT")
                self.last_waypoint = -1.0
            elif self.stage == "PRESS" and elapsed <= 5:
                if elapsed - self.last_waypoint > 0.10:
                    self.last_waypoint = elapsed
                    self.last_offset = 0.10 - 0.135 * min(elapsed / 3.5, 1.0)
                    self.move_offset(self.last_offset)
            elif self.stage == "PRESS" and elapsed > 5:
                self.retract_from = self.last_offset
                self.transition("RETRACT")
                self.last_waypoint = -1.0
            elif self.stage == "RETRACT" and elapsed <= 4:
                if elapsed - self.last_waypoint > 0.10:
                    self.last_waypoint = elapsed
                    distance = self.retract_from + (0.14 - self.retract_from) * min(elapsed / 2.5, 1.0)
                    self.move_offset(distance)
            elif self.stage == "RETRACT" and elapsed > 4:
                self.transition("VERIFY_SWITCH")
            elif self.stage == "VERIFY_SWITCH" and elapsed > 0.3:
                if self.w.data.time - self.last_observation_attempt < 0.15:
                    return
                self.last_observation_attempt = self.w.data.time
                self.w.render_camera(True)
                obs = self.w.switch_observation
                self.visual_verified = obs is not None and obs["state"] == self.on
                if self.visual_verified and self.index_contact:
                    self.finished = self.success = True
                    self.transition("DONE")
                elif elapsed > 2.0:
                    self.fail("Requested rocker state not confirmed by wrist depth after retraction")
        except RuntimeError as e:
            self.fail(str(e))
