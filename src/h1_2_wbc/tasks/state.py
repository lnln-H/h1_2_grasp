"""Explicit, simulator-independent data exchanged with a task controller."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class TaskState:
    time: float
    qpos: np.ndarray
    qvel: np.ndarray
    joint_position: np.ndarray
    joint_velocity: np.ndarray
    hand_position: np.ndarray
    hand_velocity: np.ndarray
    robot_joint_names: tuple[str, ...]
    hand_joint_names: tuple[str, ...]
    object_position: np.ndarray | None
    object_quaternion: np.ndarray | None
    switch_angle: float | None
    switch_on: bool | None
    contacts: tuple
    opposing_contacts: bool
    object_observation: dict | None
    switch_observation: dict | None
    rgb: np.ndarray | None
    depth: np.ndarray | None
    torque: np.ndarray
    physics_steps: int
    control_steps: int
    switch_ground_truth: dict | None = None
    contact_feedback_available: bool = True
    # Simulation provides measured scene pose; hardware marks unaccepted vision false.
    object_pose_trusted: bool = True


def hand_object_contacts(contacts):
    """Select right-hand/object contacts from a solver contact snapshot."""
    return [
        (b if a == "object" else a, force)
        for a, b, force in contacts
        if (a == "object" and b.startswith("right_")) or (b == "object" and a.startswith("right_"))
    ]
