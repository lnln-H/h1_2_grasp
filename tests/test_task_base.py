"""Shared task behavior when motion planning succeeds or fails."""

from h1_2_wbc.tasks.base import WorkbenchTask


def test_unreachable_motion_fails_trial_and_holds_current_pose():
    class Motion:
        holding = False

        def action(self):
            if not self.holding:
                raise RuntimeError("unreachable")
            return {"held": True}

        def hold_current(self):
            self.holding = True

    class Task(WorkbenchTask):
        motion = Motion()

        def tick(self, state):
            self.seen = state

        def transition(self, stage):
            self.stage = stage

    task = Task()
    assert task.act("observation") == {"held": True}
    assert task.seen == "observation"
    assert task.finished and not task.success
    assert task.stage == "FAILED" and task.reason == "unreachable"
