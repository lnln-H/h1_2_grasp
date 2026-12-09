"""Hydra entry point for the H1-2 switch experiment."""

import hydra

from h1_2_wbc.simulation.apps.workbench import run_experiment
from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.simulation.tasks.switch import SwitchTask


def run(config):
    if config.task.name != "switch":
        raise ValueError("Switch experiment requires task=switch; use experiments.newton_grasp for grasp")
    angle = config.task.initial_angle
    if angle is None:
        angle = -config.scene.switch.detent_angle if config.task.desired_on else config.scene.switch.detent_angle
    config.scene.switch.initial_angle = angle
    return run_experiment(config, SwitchTask)


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="switch")
def main(config):
    run(config)


if __name__ == "__main__":
    main()
