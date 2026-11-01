"""XML task scenes simulated by Newton's native MuJoCo CPU solver.

The source MjModel/Data are a read-only kinematics/rendering mirror. Physics is
advanced only by SolverMuJoCo.step; no second MuJoCo simulation is stepped.
"""

import mujoco
import newton
import numpy as np

from h1_2_wbc.configuration import load_config, timing
from h1_2_wbc.paths import PROJECT_DIR

from .build_scene import build_scene
from .render_geometry import show_scene_geometry


class WorkbenchEnvironment:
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
        self.object_body = self.model.body("object").id if cfg.task.name == "grasp" else None
        self.object_geom = self.model.geom("object_geom").id if self.object_body is not None else None
        self.switch_j = self.model.joint("switch_hinge").id if cfg.task.name == "switch" else None
        self.switch_q = self.model.jnt_qposadr[self.switch_j] if self.switch_j is not None else None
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
        self.validate_backend()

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
            task = self.settings.task
            angle = task.initial_angle
            if angle is None:
                angle = -task.detent_angle if task.desired_on else task.detent_angle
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

    def step_physics(self, torques):
        """Hold one 50 Hz torque command for ten 500 Hz Newton physics steps."""
        torques = np.asarray(torques)
        if torques.shape != (self.model.nu,) or not np.isfinite(torques).all():
            raise ValueError("Expected one finite torque per XML actuator")
        torques = np.clip(torques, self.model.actuator_ctrlrange[:, 0], self.model.actuator_ctrlrange[:, 1])
        self.data.ctrl[:] = torques
        self.control.mujoco.ctrl.assign(torques.astype(np.float32))
        for _ in range(self.substeps):
            self.state_0.clear_forces()
            if self.apply_external_forces is not None:
                self.apply_external_forces(self.state_0)
            if self._switch_dof is not None:
                t = self.settings.task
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
            threshold = self.settings.task.state_threshold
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

    def hand_contacts(self):
        return [
            (b if a == "object" else a, force)
            for a, b, force in self.contact_bodies()
            if (a == "object" and b.startswith("right_")) or (b == "object" and a.startswith("right_"))
        ]

    def opposing_contacts(self):
        contacts = [
            name for name, force in self.hand_contacts() if force > self.settings.simulation.contact_force_threshold
        ]
        return any("thumb" in name for name in contacts) and any("thumb" not in name for name in contacts)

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
