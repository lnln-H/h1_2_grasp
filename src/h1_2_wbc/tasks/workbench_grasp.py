"""Small, inspectable manipulation state machines."""

import numpy as np


class GraspTask:
    def __init__(self, bench):
        self.w = bench
        self.cfg = bench.env.settings.task
        self.initial_object_z = float(bench.data.xpos[bench.object_body, 2])
        self.stage = "OBSERVE"
        self.start = bench.data.time
        self.position = None
        self.finished = False
        self.success = False
        self.reason = ""
        self.hold_time = 0.0
        self.events = []
        bench.set_grasp_hand(0)
        bench.move(np.array(bench.config["grasp_observe"]))

    def transition(self, stage):
        self.stage, self.start = stage, self.w.data.time
        self.events.append({"time": round(self.start, 3), "stage": stage})
        print(f"[{self.start:5.2f}s] grasp: {stage}", flush=True)

    def fail(self, reason):
        self.finished = True
        self.success = False
        self.reason = reason
        self.transition("FAILED")

    def tick(self):
        w = self.w
        elapsed = w.data.time - self.start
        cfg = self.cfg
        try:
            if self.stage == "OBSERVE":
                if elapsed > cfg.observe_delay:
                    w.render_camera()
                    if w.observation:
                        self.position = w.observation["position"].copy()
                        w.move(self.position + [0, 0, cfg.pregrasp_height])
                        self.transition("PREGRASP")
                    elif elapsed > cfg.observe_timeout:
                        self.fail("Wrist camera cannot detect the red block")
            elif self.stage == "PREGRASP" and elapsed > cfg.pregrasp_seconds:
                w.render_camera(True)
                if w.observation:
                    self.position = w.observation["position"].copy()
                w.move(self.position + [0, 0, cfg.approach_offset])
                self.transition("APPROACH")
            elif self.stage == "APPROACH" and elapsed > cfg.approach_seconds:
                w.controller.close_from_current(cfg.close_delta)
                self.transition("CLOSE")
            elif self.stage == "CLOSE" and elapsed > cfg.close_seconds:
                if not w.opposing_contacts():
                    self.fail("No opposing thumb/finger contacts after closing")
                else:
                    w.move(self.position + [0, 0, cfg.test_lift_height])
                    self.transition("TEST_LIFT")
            elif self.stage == "TEST_LIFT" and elapsed > cfg.test_lift_seconds:
                # Ground truth is evaluator-only, never fed into grasp planning.
                if w.data.xpos[w.object_body, 2] < self.initial_object_z + cfg.min_test_lift:
                    self.fail("Object did not follow during test lift")
                else:
                    w.move(self.position + [0, 0, cfg.lift_height])
                    self.transition("LIFT")
            elif self.stage == "LIFT" and elapsed > cfg.lift_seconds:
                self.transition("HOLD")
            elif self.stage == "HOLD":
                if w.data.xpos[w.object_body, 2] > self.initial_object_z + cfg.min_lift and w.opposing_contacts():
                    self.hold_time += w.env.control_dt
                else:
                    self.hold_time = 0
                if self.hold_time >= cfg.hold_seconds:
                    self.success = True
                    w.move(self.position + [0, 0, cfg.lower_offset])
                    self.transition("LOWER")
                elif elapsed > cfg.hold_timeout:
                    self.fail("Could not sustain the configured lift and opposing contacts")
            elif self.stage == "LOWER" and elapsed > cfg.lower_seconds:
                w.set_grasp_hand(0)
                self.transition("RELEASE")
            elif self.stage == "RELEASE" and elapsed > cfg.release_seconds:
                w.move(self.position + [0, 0, cfg.retreat_height])
                self.transition("DONE")
                self.finished = True
        except RuntimeError as e:
            self.fail(str(e))
