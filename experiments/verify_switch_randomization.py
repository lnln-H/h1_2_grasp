"""Check reset-only randomization across physics, rendering and source models."""
import hydra
import numpy as np

from experiments.newton_switch import SwitchTask
from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.envs.workbench import WorkbenchEnvironment


@hydra.main(version_base='1.3', config_path=str(CONFIG_DIR), config_name='switch')
def main(config):
    env = WorkbenchEnvironment(config=config)
    try:
        task = SwitchTask(env.model, env.config, config)
        rng = np.random.default_rng(42)
        replay = np.random.default_rng(42)
        native = next(i for i, name in enumerate(env.newton_model.body_label)
                      if name.endswith('/switch_panel'))
        backend = next(i for i, source in env._body_to_source.items() if source == env.switch_panel)
        positions = []
        for _ in range(10):
            options = task.reset_options(rng)
            np.testing.assert_array_equal(options['switch_position'], task.reset_options(replay)['switch_position'])
            position = options['switch_position']
            env.reset(options=options)
            for actual in (env.data.xpos[env.switch_panel], env.solver.mj_data.xpos[backend],
                           env.state_0.body_q.numpy()[native, :3]):
                np.testing.assert_allclose(actual, position, atol=1e-6)
            task.initial_joint_positions(env.observe())
            # Running dynamics must not move or resample the fixed panel.
            env.step(task.motion.action())
            np.testing.assert_allclose(env.solver.mj_data.xpos[backend], position, atol=1e-6)
            positions.append(position.copy())
        assert np.ptp(np.array(positions)[:, 1:], axis=0).min() > .01
        env.reset()
        np.testing.assert_allclose(env.data.xpos[env.switch_panel], env._default_switch_position)
        print('PASS: 10 seeded resets, reproducibility, source/physics/viewer agreement, fixed during stepping')
    finally:
        env.close()


if __name__ == '__main__':
    main()
