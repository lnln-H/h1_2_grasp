"""Small, inspectable manipulation state machines."""

import numpy as np


class GraspTask:
    def __init__(self, bench):
        self.w = bench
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
        try:
            if self.stage == "OBSERVE":
                if elapsed > 3.0:
                    w.render_camera()
                    if w.observation:
                        self.position = w.observation["position"].copy()
                        w.move(self.position + [0, 0, 0.13])
                        self.transition("PREGRASP")
                    elif elapsed > 7:
                        self.fail("Wrist camera cannot detect the red block")
            elif self.stage == "PREGRASP" and elapsed > 3:
                w.render_camera(True)
                if w.observation:
                    self.position = w.observation["position"].copy()
                w.move(self.position + [0, 0, 0.008])
                self.transition("APPROACH")
            elif self.stage == "APPROACH" and elapsed > 4:
                w.set_grasp_hand(1)
                self.transition("CLOSE")
            elif self.stage == "CLOSE" and elapsed > 3.5:
                if not w.opposing_contacts():
                    self.fail("No opposing thumb/finger contacts after closing")
                else:
                    w.move(self.position + [0, 0, 0.035])
                    self.transition("TEST_LIFT")
            elif self.stage == "TEST_LIFT" and elapsed > 2.5:
                # Ground truth is evaluator-only, never fed into grasp planning.
                if w.data.xpos[w.object_body, 2] < w.config["table_height"] + 0.03:
                    self.fail("Object did not follow during test lift")
                else:
                    w.move(self.position + [0, 0, 0.14])
                    self.transition("LIFT")
            elif self.stage == "LIFT" and elapsed > 1:
                self.transition("HOLD")
            elif self.stage == "HOLD":
                if w.data.xpos[w.object_body, 2] > w.config["table_height"] + 0.10 and w.opposing_contacts():
                    self.hold_time += w.model.opt.timestep
                else:
                    self.hold_time = 0
                if self.hold_time >= 3:
                    self.success = True
                    w.move(self.position + [0, 0, 0.015])
                    self.transition("LOWER")
                elif elapsed > 6:
                    self.fail("Could not hold block 8 cm above table for 3 seconds")
            elif self.stage == "LOWER" and elapsed > 4:
                w.set_grasp_hand(0)
                self.transition("RELEASE")
            elif self.stage == "RELEASE" and elapsed > 3:
                w.move(self.position + [0, 0, 0.15])
                self.transition("DONE")
                self.finished = True
        except RuntimeError as e:
            self.fail(str(e))
