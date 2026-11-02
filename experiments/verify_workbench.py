"""Verify XML import, contact support, timing and reset through Newton/MuJoCo."""

import json

import hydra
import mujoco
import numpy as np

from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.controllers.workbench import WorkbenchController
from h1_2_wbc.envs.workbench import WorkbenchEnvironment
from h1_2_wbc.transforms import quat_matrix


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="verify")
def main(config):
    w = WorkbenchEnvironment(config=config)
    controller = WorkbenchController(w.model, w.config, config)
    initial_target = controller.reset(w.observe())
    w.reset(options={"joint_position": initial_target})
    try:
        source, backend = w.model, w.solver.mj_model
        assert source.nu == backend.nu == 39
        assert source.neq == backend.neq == 12
        assert not np.any(source.eq_type == mujoco.mjtEq.mjEQ_WELD)
        free = {source.joint(i).name for i in range(source.njnt) if source.jnt_type[i] == mujoco.mjtJoint.mjJNT_FREE}
        expected_free = {"object_free"} if config.task.name == "grasp" else set()
        if config.simulation.robot.floating_base:
            expected_free.add("floating_base_joint")
        assert free == expected_free
        np.testing.assert_allclose(source.opt.gravity, config.simulation.gravity)
        np.testing.assert_allclose(backend.opt.gravity, config.simulation.gravity)
        assert not np.any(source.body_gravcomp) and not np.any(backend.body_gravcomp)
        for backend_id, source_id in w._body_to_source.items():
            if source.body(source_id).name not in ("world", "table", "wall", "switch_panel"):
                assert abs(source.body_mass[source_id] - backend.body_mass[backend_id]) < config.verify.mass_tolerance
                a, b = quat_matrix(source.body_iquat[source_id]), quat_matrix(backend.body_iquat[backend_id])
                np.testing.assert_allclose(
                    a @ np.diag(source.body_inertia[source_id]) @ a.T,
                    b @ np.diag(backend.body_inertia[backend_id]) @ b.T,
                    rtol=config.verify.inertia_rtol,
                    atol=config.verify.inertia_atol,
                )
        for _, _, va, vb in w._joints:
            for field in ("dof_armature", "dof_damping", "dof_frictionloss"):
                np.testing.assert_allclose(
                    getattr(source, field)[va], getattr(backend, field)[vb], rtol=1e-6, atol=1e-8
                )
        initial = w.data.qpos.copy()
        expected_gravity_joints = len(config.controller.gravity_compensation.joints)
        assert int(w._gravity_mask.sum()) == (
            expected_gravity_joints if config.controller.gravity_compensation.enabled else 0
        )
        commands = []
        for _ in range(config.verify.control_steps):
            observation, reward, terminated, truncated, info = w.step(controller.action())
            assert w.observation_space.contains(observation)
            assert reward == 0 and not terminated and not truncated
            commands.append(info["torque"])
            np.testing.assert_allclose(w.solver.mj_data.ctrl, commands[-1], atol=1e-5)
        expected_steps = config.verify.control_steps * w.substeps
        assert w.physics_steps == expected_steps
        assert np.isclose(w.data.time, expected_steps / config.simulation.physics_hz)
        assert np.isfinite(w.data.qpos).all() and not any(w.data.warning.number)
        assert not any(w.solver.mj_data.warning.number)
        if config.controller.gravity_compensation.enabled:
            assert np.max(np.abs(w._gravity_torque[w._gravity_mask])) > 0.1
        contact_count = len(w.contact_bodies())
        if config.task.name == "grasp":
            assert any("object" in (a, b) and "table" in (a, b) and force > 0 for a, b, force in w.contact_bodies())
            assert (
                abs(w.data.xpos[w.object_body, 2] - w.config["table_height"] - source.geom("object_geom").size[2])
                < 0.002
            )
        w.reset(options={"joint_position": initial_target})
        np.testing.assert_allclose(w.data.qpos, initial, atol=1e-12)
        assert w.data.time == 0 and w.physics_steps == w.control_steps == 0
        print(
            json.dumps(
                dict(
                    task=config.task.name,
                    backend="Newton SolverMuJoCo / native CPU",
                    physics_steps=expected_steps,
                    control_updates=len(commands),
                    physics_hz=config.simulation.physics_hz,
                    control_hz=config.simulation.control_hz,
                    native_contacts=contact_count,
                    floating_base=config.simulation.robot.floating_base,
                    gravity=list(config.simulation.gravity),
                    gravity_compensation_joints=int(w._gravity_mask.sum()),
                    reset=True,
                ),
                indent=2,
            )
        )
    finally:
        w.close()


if __name__ == "__main__":
    main()
