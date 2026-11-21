"""Check command clearances and handle the standing arm preparation."""

import mujoco
import numpy as np
from .errors import ObstacleClearanceError


class GraspClearanceMixin:
    def _arm_table_collision_pairs(self):
        model = self.motion.model
        roots = {model.body(f"{side}_shoulder_pitch_link").id for side in ("left", "right")}
        bodies = set(roots)
        for i in range(1, model.nbody):
            if model.body_parentid[i] in bodies:
                bodies.add(i)
        table_body = model.body("table").id
        arm_geoms = [
            geom for geom in range(model.ngeom)
            if model.geom_bodyid[geom] in bodies and model.geom_contype[geom]
        ]
        self.arm_collision_geoms = arm_geoms
        return [
            (arm, table)
            for table in range(model.ngeom)
            if model.geom_bodyid[table] == table_body and model.geom_contype[table]
            for arm in arm_geoms
        ]

    def _check_execution_clearance(self, action):
        """Check the swept joint command before sending it to physics."""
        motion = self.motion
        model, measured, probe = motion.model, motion.data, self.obstacle_probe
        margin = float(self.execution_obstacle_clearance)
        addresses = motion.qadr
        start = measured.qpos[addresses]
        goal = start.copy()
        goal[motion.robot] = action["joint_position"]
        goal[motion.all_hand] = action["hand_position"]
        if np.array_equal(start, goal):
            return
        intentional_grip = self.stage in (
            "CLOSE", "TEST_LIFT", "REGRASP_LOWER", "REGRASP_OPEN", "LIFT", "HOLD", "DONE",
        )
        separating = self.stage in ("VISION_RETRY_OPEN", "VISION_RETRY_RETREAT")
        pairs = [(arm, table, "table") for arm, table in self.arm_table_pairs]
        pairs.extend((arm, self.object_geom, "object") for arm in self.arm_collision_geoms)
        # Distance queries cap their return at distmax. Record the starting
        # clearance so an already close hand can move away without deadlock.
        probe.qpos[:] = measured.qpos
        mujoco.mj_kinematics(model, probe)
        limits = [
            mujoco.mj_geomDistance(model, probe, arm, obstacle, margin, None)
            for arm, obstacle, _ in pairs
        ]
        samples = max(2, int(np.ceil(np.max(np.abs(goal - start)) / 0.015)))
        for fraction in np.linspace(0.0, 1.0, samples + 1)[1:]:
            probe.qpos[addresses] = start + fraction * (goal - start)
            mujoco.mj_kinematics(model, probe)
            near_grasp = (
                self.stage == "DESCEND"
                and probe.site("grasp_site").xpos[2] - self.grasp[2]
                <= self.cfg.pose_selection_thumb_precontact_height
            )
            for (arm, obstacle, name), limit in zip(pairs, limits):
                if name == "object" and arm in self.hand_collision_geoms and (intentional_grip or near_grasp):
                    continue
                distance = mujoco.mj_geomDistance(model, probe, arm, obstacle, margin, None)
                # Release may start with fingers touching the block. Permit
                # separation, while rejecting deeper or newly created contact.
                floor = limit if name == "object" and separating else max(0.0, limit)
                if distance < floor - 1e-5:
                    raise ObstacleClearanceError(
                        f"{self.stage}: arm motion blocked by {name} clearance guard; "
                        f"part={model.geom(arm).name}, clearance={distance * 1000:.2f} mm, "
                        f"required={floor * 1000:.2f} mm"
                    )

    def _move_clear_arm_joints(self, positions):
        motion = self.motion
        model = motion.model
        motion.move_arm_joints(positions)
        indices = np.array(list(motion.arm_joint_goal))
        addresses = motion.qadr[indices]
        start = motion.data.qpos[addresses].copy()
        goal = np.array(list(motion.arm_joint_goal.values()))
        probe = mujoco.MjData(model)
        probe.qpos[:] = motion.data.qpos
        for fraction in np.linspace(0, 1, 33):
            probe.qpos[addresses] = start + fraction * (goal - start)
            mujoco.mj_kinematics(model, probe)
            if self._arm_near_table(probe, 0.025):
                motion.hold_current()
                raise RuntimeError("Arm path has less than 25 mm of table clearance")
        motion.hold_current()
        self.chest_indices = indices
        self.chest_start = start
        self.chest_goal = goal
        self.chest_duration = max(1.0, np.max(np.abs(goal - start)) / 0.25)

    def _arm_near_table(self, data, clearance):
        return any(
            mujoco.mj_geomDistance(self.motion.model, data, arm, table, clearance, None) < clearance
            for arm, table in self.arm_table_pairs
        )

    def _tick_hands_to_chest(self, elapsed):
        motion = self.motion
        indices = self.chest_indices
        fraction = min(1.0, elapsed / self.chest_duration)
        motion.target[indices] = self.chest_start + fraction * (self.chest_goal - self.chest_start)
        error = np.max(np.abs(motion.data.qpos[motion.qadr[indices]] - self.chest_goal))
        speed = np.max(np.abs(motion.data.qvel[motion.model.jnt_dofadr[motion.jids[indices]]]))
        if (fraction == 1.0 and error <= np.deg2rad(self.cfg.joint_tolerance_deg)
                and speed <= np.deg2rad(self.cfg.speed_tolerance_deg_s)):
            if self.stage == "HANDS_LIFT_CLEAR" and self.chest_arm is not None:
                self._move_clear_arm_joints(self.chest_arm)
                self.transition("HANDS_TO_CHEST")
            else:
                motion.hold_current()
                self._begin_grasp(self.state)
        elif elapsed > self.cfg.motion_timeout:
            motion.hold_current()
            raise RuntimeError("Configured arm joints did not settle at the chest posture")
