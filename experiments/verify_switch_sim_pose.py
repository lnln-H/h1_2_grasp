"""Sensor-free simulator-pose baseline, including consecutive physical clicks."""
import json
import numpy as np
from h1_2_wbc.configuration import load_config
from h1_2_wbc.runtime.workbench import WorkbenchSimulation
from experiments.newton_switch import SwitchTask


def main():
    config = load_config(['run.headless=true', 'run.render_sensors=false',
                          'run.realtime=false', 'run.seed=0',
                          'run.output_dir=outputs/sim_pose_sequence'], config_name='switch')
    config.scene.switch.initial_angle = -.28
    with WorkbenchSimulation(config, SwitchTask) as sim:
        sim.make_episode()
        task = sim.task
        task.manual = True  # Exercise UI command lifecycle without a graphical context.
        assert not task.request_switch(True)
        for _ in range(1000):
            sim._advance()
            if task.stage == 'WAIT_COMMAND':
                break
        assert task.stage == 'WAIT_COMMAND'
        position = sim.env.model.body_pos[sim.env.switch_panel].copy()
        # State snapshots must not expose writable references into the environment.
        truth = sim.env.observe().switch_ground_truth
        truth['center'][:] = 999
        assert np.max(np.abs(sim.env.observe().switch_ground_truth['center'])) < 10
        results = []
        for goal in (True, False, True):
            assert task.request_switch(goal)
            assert not task.request_switch(not goal)
            for _ in range(3000):
                sim._advance()
                if task.finished:
                    break
            assert task.success, task.reason
            assert task.index_contact and task.state_verified and not task.visual_verified
            assert sim.state.switch_on == goal
            assert sim.task is task and sim.env.renderer is None
            np.testing.assert_array_equal(sim.env.model.body_pos[sim.env.switch_panel], position)
            results.append(dict(on=goal, seconds=sim.state.time-task.command_start,
                                contact_bodies=sorted(task.index_contact_bodies)))
            for _ in range(50):
                sim._advance()
            assert sim.state.switch_on == goal
        (sim.output/'verification.json').write_text(json.dumps(results, indent=2))
        print('PASS: sensor-free ON/OFF/ON, physical index contact, no reset, detached truth snapshots')
        print(json.dumps(results, indent=2))


if __name__ == '__main__':
    main()
