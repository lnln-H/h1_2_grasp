"""Common lifecycle operations shared by workbench tasks."""


class TaskController:
    def initial_joint_positions(self, state):
        return self.motion.reset(state)

    def set_hand(self, closure):
        self.motion.set_hand(closure)

    def fail(self, reason):
        self.finished = True
        self.success = False
        self.reason = reason
        self.transition("FAILED")

    def act(self, state):
        """Advance the task and turn an unreachable goal into a trial failure."""
        self.tick(state)
        try:
            return self.motion.action()
        except RuntimeError as error:
            self.fail(str(error))
            self.motion.hold_current()
            return self.motion.action()
