"""XML task scenes simulated by Newton's native MuJoCo CPU solver.

The source MjModel/Data are a read-only kinematics/rendering mirror. Physics is
advanced only by SolverMuJoCo.step; no second MuJoCo simulation is stepped.
"""

from copy import deepcopy
from dataclasses import asdict

import gymnasium as gym
import mujoco
import newton
import numpy as np

from h1_2_wbc.configuration import load_config, timing
from h1_2_wbc.joints import actuator_groups
from h1_2_wbc.paths import PROJECT_DIR

from .build_scene import build_scene
from .interaction import WorkbenchState, hand_object_contacts
from .render_geometry import show_scene_geometry


class WorkbenchEnvironment(gym.Env):
    """Gymnasium environment: task-free physics and position-controlled actuators."""

    metadata = {"render_modes": []}

    def __init__(self, config=None):
        self.settings = config if config is not None else load_config()
        cfg = self.settings
        if not cfg.simulation.use_mujoco_cpu or cfg.simulation.device != "cpu":
            raise ValueError("This environment uses Newton SolverMuJoCo with the native MuJoCo CPU backend")
        self.sim_dt, self.control_dt, self.substeps = timing(cfg)
        self.scene_path, self.config = build_scene(cfg, PROJECT_DIR / cfg.run.output_dir / "scene")
        self.model = mujoco.MjModel.from_xml_path(str(self.scene_path))
        self.data = mujoco.MjData(self.model)
        self.renderer = None
        self.apply_external_forces = None
        self.last_rgb = self.last_depth = None
        self.last_camera = -1.0
        self.switch_state = False
        self.physics_steps = self.control_steps = 0
        object_body = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "object")
        object_joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "object_free")
        switch_joint = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_JOINT, "switch_hinge")
        self.object_body = object_body if object_body >= 0 else None
        self.object_joint = object_joint if object_joint >= 0 else None
        self.object_q = self.model.jnt_qposadr[self.object_joint] if self.object_joint is not None else None
        self.object_geom = self.model.geom("object_geom").id if self.object_body is not None else None
        self.switch_j = switch_joint if switch_joint >= 0 else None
        self.switch_q = self.model.jnt_qposadr[self.switch_j] if self.switch_j is not None else None
        builder = self._build_solver()
        self._map_backend(builder)
        self._configure_actuators()
        self._configure_spaces()
        self.observation = self.switch_observation = None
        from h1_2_wbc.perception.wrist import WristVision

        self.vision = WristVision(self)
        self.reset()

    def _build_solver(self):
        """Import the XML scene and initialize Newton's MuJoCo solver."""
        cfg = self.settings
        builder = newton.ModelBuilder()
        newton.solvers.SolverMuJoCo.register_custom_attributes(builder)
        builder.add_mjcf(
            str(self.scene_path),
            floating=None,
            ctrl_direct=True,
            collapse_fixed_joints=False,
            enable_self_collisions=True,
            parse_visuals_as_colliders=False,
        )
        show_scene_geometry(builder, "pelvis", ground_color=cfg.scene.viewer_ground_color)
        self.newton_model = builder.finalize(device=cfg.simulation.device)
        # Newton regularizes positive sensor-frame inertias below 1e-10 by
        # adding about 1e-6. MuJoCo has already validated this XML, so retain
        # its imported physical tensors before constructing the solver.
        self.newton_model.body_inertia.assign(np.asarray(builder.body_inertia, dtype=np.float32))
        self.newton_model.body_inv_inertia.assign(np.asarray(builder.body_inv_inertia, dtype=np.float32))
        self._switch_shape = next(
            (i for i, label in enumerate(self.newton_model.shape_label) if label.endswith("/switch_led")), None
        )
        self._visual_switch_state = None
        self.state_0, self.state_1 = self.newton_model.state(), self.newton_model.state()
        self.control = self.newton_model.control()
        sim = cfg.simulation
        self.solver = newton.solvers.SolverMuJoCo(
            self.newton_model,
            use_mujoco_cpu=True,
            use_mujoco_contacts=True,
            # The CPU MjData remains authoritative between steps, preserving
            # warm starts and double precision instead of round-tripping FK.
            update_data_interval=0,
            skip_visual_only_geoms=False,
            integrator=sim.integrator,
            cone=sim.cone,
            impratio=sim.impratio,
            iterations=sim.iterations,
            ls_iterations=sim.ls_iterations,
            njmax=sim.njmax,
            nconmax=sim.nconmax,
        )
        return builder

    def _map_backend(self, builder):
        """Map source joints and bodies to their solver counterparts."""
        backend = self.solver.mj_model
        self._joints = []
        for j in range(self.model.njnt):
            name = self.model.joint(j).name
            matches = [k for k in range(backend.njnt) if backend.joint(k).name.endswith("_" + name)]
            if len(matches) != 1:
                raise ValueError(f"Cannot uniquely map source joint {name}: {matches}")
            k = matches[0]
            width = 7 if self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE else 1
            nvel = 6 if width == 7 else 1
            self._joints.append(
                (
                    slice(self.model.jnt_qposadr[j], self.model.jnt_qposadr[j] + width),
                    slice(backend.jnt_qposadr[k], backend.jnt_qposadr[k] + width),
                    slice(self.model.jnt_dofadr[j], self.model.jnt_dofadr[j] + nvel),
                    slice(backend.jnt_dofadr[k], backend.jnt_dofadr[k] + nvel),
                )
            )
        self._body_to_source = {0: 0}
        for j in range(1, self.model.nbody):
            name = self.model.body(j).name
            matches = [k for k in range(1, backend.nbody) if backend.body(k).name.endswith("_" + name)]
            if len(matches) != 1:
                raise ValueError(f"Cannot uniquely map source body {name}")
            self._body_to_source[matches[0]] = j
        self._backend_switch_q = next(
            (
                self.solver.mj_model.jnt_qposadr[k]
                for k in range(self.solver.mj_model.njnt)
                if self.solver.mj_model.joint(k).name.endswith("_switch_hinge")
            ),
            None,
        )
        self._switch_dof = next(
            (builder.joint_qd_start[i] for i, name in enumerate(builder.joint_label) if name.endswith("/switch_hinge")),
            None,
        )
        self._newton_joints = []
        for i, label in enumerate(builder.joint_label):
            name = label.rsplit("/", 1)[-1]
            try:
                source_id = self.model.joint(name).id
            except KeyError:
                continue  # fixed links have no physical source joint
            self._newton_joints.append((source_id, builder.joint_q_start[i]))
        self._joint_forces = np.zeros(self.newton_model.joint_dof_count, dtype=np.float32)
        # Source XML actuator order is retained by ctrl_direct, unlike virtual
        # joint target actuators. Never drive the free base or mimic followers.
        if self.control.mujoco.ctrl.shape[0] != self.model.nu:
            raise ValueError("Source actuator order/count was not preserved")
        backend_actuator_joints = backend.actuator_trnid[:, 0]
        self._backend_actuator_qadr = backend.jnt_qposadr[backend_actuator_joints]
        self._backend_actuator_vadr = backend.jnt_dofadr[backend_actuator_joints]
        self.validate_backend()

    def _configure_actuators(self):
        """Set up actuator indices, gains and smooth command limits."""
        cfg = self.settings
        self.actuator_names = tuple(a["joint"] for a in self.config["actuators"])
        self._qadr = self.model.jnt_qposadr[[self.model.joint(n).id for n in self.actuator_names]]
        self._vadr = self.model.jnt_dofadr[[self.model.joint(n).id for n in self.actuator_names]]
        self._robot, self._hand = actuator_groups(self.actuator_names)
        self.robot_joint_names = tuple(self.actuator_names[i] for i in self._robot)
        self.hand_joint_names = tuple(self.actuator_names[i] for i in self._hand)
        self._command = np.zeros(self.model.nu)
        self._kp = np.array([a["kp"] for a in self.config["actuators"]], dtype=float)
        self._kd = np.array([a["kd"] for a in self.config["actuators"]], dtype=float)
        for name, gains in cfg.controller.get("joint_gains", {}).items():
            if name not in self.actuator_names:
                raise ValueError(f"Configured joint gain refers to an unknown actuator: {name}")
            index = self.actuator_names.index(name)
            self._kp[index], self._kd[index] = float(gains.kp), float(gains.kd)
        if any(not np.isfinite(g).all() or np.any(g < 0) for g in (self._kp, self._kd)):
            raise ValueError("Configured PD gains must be finite and non-negative")
        self._joint_speed = np.full(self.model.nu, cfg.controller.joint_speed, dtype=float)
        self._joint_speed[self._hand] = cfg.controller.hand.speed
        self._joint_acceleration = np.full(self.model.nu, cfg.controller.joint_acceleration, dtype=float)
        self._joint_acceleration[self._hand] = cfg.controller.hand.acceleration
        self._command_velocity = np.zeros(self.model.nu, dtype=float)
        if not np.isfinite(self._joint_speed).all() or np.any(self._joint_speed <= 0):
            raise ValueError("Configured joint speeds must be finite and positive")
        if not np.isfinite(self._joint_acceleration).all() or np.any(self._joint_acceleration <= 0):
            raise ValueError("Configured joint accelerations must be finite and positive")
        gravity = cfg.controller.gravity_compensation
        unknown = sorted(set(gravity.joints) - set(self.actuator_names))
        if unknown:
            raise ValueError(f"Gravity compensation refers to unknown actuators: {unknown}")
        selected = set(gravity.joints) if gravity.enabled else set()
        self._gravity_mask = np.array([name in selected for name in self.actuator_names], dtype=bool)
        self._gravity_data = mujoco.MjData(self.model)
        self._gravity_torque = np.zeros(self.model.nu)

    def _configure_spaces(self):
        """Describe the Gymnasium action and observation arrays."""
        float_box = lambda n: gym.spaces.Box(-np.inf, np.inf, shape=(n,), dtype=np.float64)
        nr, nh = len(self._robot), len(self._hand)
        self.action_space = gym.spaces.Dict(
            {
                "joint_position": float_box(nr),
                "hand_position": float_box(nh),
            }
        )
        self.observation_space = gym.spaces.Dict(
            {
                "qpos": float_box(self.model.nq),
                "qvel": float_box(self.model.nv),
                "joint_position": float_box(nr),
                "joint_velocity": float_box(nr),
                "hand_position": float_box(nh),
                "hand_velocity": float_box(nh),
                "object_position": float_box(3),
                "switch_angle": float_box(1),
                "object_present": gym.spaces.Discrete(2),
                "switch_present": gym.spaces.Discrete(2),
                "switch_on": gym.spaces.Discrete(2),
                "opposing_contacts": gym.spaces.Discrete(2),
            }
        )

    def reset(self, *, seed=None, options=None):
        """Reset and return Gymnasium observation/info; options may set joint_position."""
        super().reset(seed=seed)
        options = options or {}
        joint_position = options.get("joint_position")
        object_position = options.get("object_position")
        mujoco.mj_resetData(self.model, self.data)
        if joint_position is not None:
            positions = np.asarray(joint_position, dtype=float)
            if positions.shape != (self.model.nu,) or not np.isfinite(positions).all():
                raise ValueError("Initial position must contain one finite value per actuator")
            self.data.qpos[self._qadr] = positions
        if object_position is not None:
            if self.object_q is None:
                raise ValueError("This scene has no free object to position")
            position = np.asarray(object_position, dtype=float)
            if position.shape != (3,) or not np.isfinite(position).all():
                raise ValueError("Object position must contain three finite XYZ values")
            self.data.qpos[self.object_q : self.object_q + 3] = position
        for e in range(self.model.neq):
            if self.model.eq_type[e] == mujoco.mjtEq.mjEQ_JOINT:
                a, b = self.model.eq_obj1id[e], self.model.eq_obj2id[e]
                x = self.data.qpos[self.model.jnt_qposadr[b]]
                self.data.qpos[self.model.jnt_qposadr[a]] = sum(self.model.eq_data[e, k] * x**k for k in range(5))
        mujoco.mj_forward(self.model, self.data)
        self.last_rgb = self.last_depth = None
        self.observation = self.switch_observation = None
        self.reset_physics()
        self._command = self.data.qpos[self._qadr].copy()
        self._command_velocity.fill(0.0)
        state = self.observe()
        return self._observation_dict(state), self._info(state)

    def observe(self, *, detect=None, force_camera=False):
        """Return a detached state snapshot; camera acquisition is optional."""
        if detect is not None:
            self.render_camera(force_camera, detect=detect)
        contacts = tuple(self.contact_bodies())
        return WorkbenchState(
            time=float(self.data.time),
            qpos=self.data.qpos.copy(),
            qvel=self.data.qvel.copy(),
            joint_position=self.data.qpos[self._qadr[self._robot]].copy(),
            joint_velocity=self.data.qvel[self._vadr[self._robot]].copy(),
            hand_position=self.data.qpos[self._qadr[self._hand]].copy(),
            hand_velocity=self.data.qvel[self._vadr[self._hand]].copy(),
            robot_joint_names=self.robot_joint_names,
            hand_joint_names=self.hand_joint_names,
            object_position=None if self.object_body is None else self.data.xpos[self.object_body].copy(),
            switch_angle=None if self.switch_q is None else float(self.data.qpos[self.switch_q]),
            switch_on=None if self.switch_q is None else self.switch_state,
            contacts=contacts,
            opposing_contacts=self.opposing_contacts(contacts),
            object_observation=deepcopy(self.observation),
            switch_observation=deepcopy(self.switch_observation),
            rgb=None if self.last_rgb is None else self.last_rgb.copy(),
            depth=None if self.last_depth is None else self.last_depth.copy(),
            torque=self.data.ctrl.copy(),
            physics_steps=self.physics_steps,
            control_steps=self.control_steps,
        )

    def render_camera(self, force=False, *, detect=None):
        if not force and self.data.time - self.last_camera < 1 / self.settings.simulation.camera_hz:
            rgb, depth = self.last_rgb, self.last_depth
        else:
            rgb, depth = self.capture_camera()
        if detect == "object":
            self.observation = self.vision.estimate_object(rgb, depth)
        elif detect == "switch":
            self.switch_observation = self.vision.estimate_switch(rgb, depth)
        elif detect is not None:
            raise ValueError(f"Unknown camera detection: {detect}")
        return rgb

    def _observation_dict(self, state):
        return {
            "qpos": state.qpos.copy(),
            "qvel": state.qvel.copy(),
            "joint_position": state.joint_position.copy(),
            "joint_velocity": state.joint_velocity.copy(),
            "hand_position": state.hand_position.copy(),
            "hand_velocity": state.hand_velocity.copy(),
            "object_position": np.zeros(3) if state.object_position is None else state.object_position.copy(),
            "switch_angle": np.array([state.switch_angle if state.switch_angle is not None else 0.0]),
            "object_present": int(state.object_position is not None),
            "switch_present": int(state.switch_angle is not None),
            "switch_on": int(bool(state.switch_on)),
            "opposing_contacts": int(state.opposing_contacts),
        }

    def _info(self, state):
        return {
            "state": asdict(state),
            "time": state.time,
            "torque": state.torque.copy(),
            "robot_joint_names": state.robot_joint_names,
            "hand_joint_names": state.hand_joint_names,
            "contacts": state.contacts,
            "physics_steps": state.physics_steps,
            "control_steps": state.control_steps,
        }

    def step(self, action):
        """Advance one control period; reward and episode termination belong to task wrappers."""
        if not isinstance(action, dict) or set(action) != set(self.action_space.spaces):
            raise ValueError("Action must contain joint_position and hand_position")
        target = np.empty(self.model.nu)
        for name, indices in (("joint_position", self._robot), ("hand_position", self._hand)):
            position = np.asarray(action[name], dtype=float)
            if position.shape != (len(indices),) or not np.isfinite(position).all():
                raise ValueError(f"{name} must match its joint order and contain finite values")
            target[indices] = position
        # Shape discontinuous task targets into a trapezoidal joint trajectory.
        # The stopping-speed bound sqrt(2*a*distance) begins deceleration early
        # enough to reach the target without a velocity step or overshoot.
        error = target - self._command
        stopping_speed = np.sqrt(2.0 * self._joint_acceleration * np.abs(error))
        desired_velocity = np.sign(error) * np.minimum(self._joint_speed, stopping_speed)
        velocity_delta = np.clip(
            desired_velocity - self._command_velocity,
            -self._joint_acceleration * self.control_dt,
            self._joint_acceleration * self.control_dt,
        )
        self._command_velocity += velocity_delta
        command_delta = self._command_velocity * self.control_dt
        reached = np.abs(command_delta) >= np.abs(error)
        command_delta[reached] = error[reached]
        self._command_velocity[reached] = 0.0
        self._command += command_delta
        if self._gravity_mask.any():
            # qfrc_bias at zero velocity is the generalized gravity force g(q).
            # It is evaluated on the same assembled MuJoCo model used by the
            # Newton CPU solver, then added only to the configured arm motors.
            self._gravity_data.qpos[:] = self.data.qpos
            self._gravity_data.qvel[:] = 0.0
            self._gravity_data.qacc[:] = 0.0
            mujoco.mj_forward(self.model, self._gravity_data)
            self._gravity_torque[:] = 0.0
            self._gravity_torque[self._gravity_mask] = self._gravity_data.qfrc_bias[self._vadr[self._gravity_mask]]
        self.step_physics()
        state = self.observe()
        return self._observation_dict(state), 0.0, False, False, self._info(state)

    def validate_backend(self):
        """Fail on import drift of the editor contact profile and robot dynamics."""
        backend = self.solver.mj_model
        contact = self.settings.simulation.contact
        if not np.allclose(backend.opt.gravity, self.settings.simulation.gravity):
            raise ValueError("Newton import changed gravity")
        if np.any(backend.body_gravcomp != 0):
            raise ValueError("Gravity compensation must be disabled for all bodies")
        if backend.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_GRAVITY):
            raise ValueError("Gravity must be enabled")
        root_free = any(backend.joint(j).name.endswith("_floating_base_joint") for j in range(backend.njnt))
        if root_free != self.settings.simulation.robot.floating_base:
            raise ValueError("Newton import changed the robot base type")
        colliders = np.flatnonzero((backend.geom_contype | backend.geom_conaffinity) != 0)
        for attr, expected in [
            ("geom_friction", contact.friction),
            ("geom_solref", contact.solref),
            ("geom_solimp", contact.solimp),
            ("geom_margin", contact.margin),
            ("geom_gap", contact.gap),
        ]:
            if not np.allclose(getattr(backend, attr)[colliders], expected, atol=1e-7):
                raise ValueError(f"Newton import changed {attr}")
        if not np.all(backend.geom_condim[colliders] == contact.condim):
            raise ValueError("Newton import changed contact condim")
        if not np.isclose(backend.opt.impratio, self.settings.simulation.impratio):
            raise ValueError("Newton import changed impratio")
        if backend.neq != self.model.neq:
            raise ValueError("Newton import dropped mimic equalities")

    def reset_physics(self):
        """Publish the prepared source state once; subsequent states come from physics."""
        target = self.solver.mj_data
        mujoco.mj_resetData(self.solver.mj_model, target)
        for qa, qb, va, vb in self._joints:
            target.qpos[qb] = self.data.qpos[qa]
            target.qvel[vb] = self.data.qvel[va]
        if self.switch_q is not None:
            angle = self.settings.scene.switch.initial_angle
            self.data.qpos[self.switch_q] = angle
            for qa, qb, _, _ in self._joints:
                if qa.start == self.switch_q:
                    target.qpos[qb] = angle
            self.switch_state = angle > 0
        self.physics_steps = self.control_steps = 0
        self.last_camera = -1.0
        mujoco.mj_forward(self.solver.mj_model, target)
        self._sync_observation()
        self._update_switch_visual()
        q = self.newton_model.joint_q.numpy().copy()
        for j, start in self._newton_joints:
            adr = self.model.jnt_qposadr[j]
            if self.model.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE:
                q[start : start + 3] = self.data.qpos[adr : adr + 3]
                q[start + 3 : start + 7] = self.data.qpos[adr + 3 : adr + 7][[1, 2, 3, 0]]
            else:
                q[start] = self.data.qpos[adr]
        self.newton_model.joint_q.assign(q)
        self.newton_model.joint_qd.zero_()
        newton.eval_fk(self.newton_model, self.newton_model.joint_q, self.newton_model.joint_qd, self.state_0)

    def _sync_observation(self):
        source = self.solver.mj_data
        for qa, qb, va, vb in self._joints:
            self.data.qpos[qa] = source.qpos[qb]
            self.data.qvel[va] = source.qvel[vb]
        self.data.time = source.time
        mujoco.mj_forward(self.model, self.data)

    def step_physics(self):
        """Track the 50 Hz position command with PD evaluated at every 500 Hz substep."""
        for _ in range(self.substeps):
            backend = self.solver.mj_data
            torques = (
                self._kp * (self._command - backend.qpos[self._backend_actuator_qadr])
                - self._kd * backend.qvel[self._backend_actuator_vadr]
                + self._gravity_torque
            )
            if not np.isfinite(torques).all():
                raise ValueError("Controller generated non-finite actuator torque")
            torques = np.clip(torques, self.model.actuator_ctrlrange[:, 0], self.model.actuator_ctrlrange[:, 1])
            self.data.ctrl[:] = torques
            self.control.mujoco.ctrl.assign(torques.astype(np.float32))
            self.state_0.clear_forces()
            if self.apply_external_forces is not None:
                self.apply_external_forces(self.state_0)
            if self._switch_dof is not None:
                t = self.settings.scene.switch
                theta = self.solver.mj_data.qpos[self._backend_switch_q]
                self._joint_forces[self._switch_dof] = t.detent_stiffness * theta * (t.detent_angle**2 - theta**2)
                self.control.joint_f.assign(self._joint_forces)
            self.solver.step(self.state_0, self.state_1, self.control, None, self.sim_dt)
            self.state_0, self.state_1 = self.state_1, self.state_0
            self.physics_steps += 1
        self.control_steps += 1
        self._sync_observation()
        if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
            raise RuntimeError("Non-finite simulation state")
        if self.switch_q is not None:
            threshold = self.settings.scene.switch.state_threshold
            theta = self.data.qpos[self.switch_q]
            if theta > threshold:
                self.switch_state = True
            elif theta < -threshold:
                self.switch_state = False
            self._update_switch_visual()

    def _update_switch_visual(self):
        if self.switch_q is None:
            return
        color = [0.05, 0.85, 0.3, 1] if self.switch_state else [0.55, 0.12, 0.08, 1]
        self.model.geom_rgba[self.model.geom("switch_led").id] = color
        if self._switch_shape is not None and self._visual_switch_state != self.switch_state:
            colors = self.newton_model.shape_color.numpy()
            colors[self._switch_shape] = color[:3]
            self.newton_model.shape_color.assign(colors)
            self._visual_switch_state = self.switch_state

    def contact_bodies(self):
        """Actual solver contacts/forces, mapped back to source XML body names."""
        model, data = self.solver.mj_model, self.solver.mj_data
        contacts = []
        for i in range(data.ncon):
            c = data.contact[i]
            force = np.zeros(6)
            mujoco.mj_contactForce(model, data, i, force)
            bodies = [self._body_to_source[int(model.geom_bodyid[g])] for g in (c.geom1, c.geom2)]
            contacts.append((self.model.body(bodies[0]).name, self.model.body(bodies[1]).name, float(force[0])))
        return contacts

    def hand_contacts(self, contacts=None):
        return hand_object_contacts(self.contact_bodies() if contacts is None else contacts)

    def opposing_contacts(self, contacts=None):
        names = [
            name
            for name, force in self.hand_contacts(contacts)
            if force > self.settings.simulation.contact_force_threshold
        ]
        return any("thumb" in name for name in names) and any("thumb" not in name for name in names)

    def capture_camera(self):
        if self.renderer is None:
            camera = self.settings.scene.camera
            self.renderer = mujoco.Renderer(self.model, height=camera.height, width=camera.width)
        self.renderer.update_scene(self.data, camera="wrist_camera")
        rgb = self.renderer.render().copy()
        self.renderer.enable_depth_rendering()
        self.renderer.update_scene(self.data, camera="wrist_camera")
        depth = self.renderer.render().copy()
        self.renderer.disable_depth_rendering()
        self.last_rgb, self.last_depth, self.last_camera = rgb, depth, self.data.time
        return rgb, depth

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
