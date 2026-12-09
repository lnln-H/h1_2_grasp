"""Errors raised by grasp preflight and execution checks."""


class NoGraspCandidate(RuntimeError):
    """No candidate passed the grasp preflight."""


class ObstacleClearanceError(RuntimeError):
    """A joint command would violate the execution clearance."""
