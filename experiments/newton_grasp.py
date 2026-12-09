"""Hydra entry point for the H1-2 grasp experiment."""

import hydra

from h1_2_wbc.simulation.apps.workbench import run_experiment
from h1_2_wbc.configuration import CONFIG_DIR
from h1_2_wbc.simulation.tasks.grasp import GraspTask


def run(config):
    if config.task.name != "grasp":
        raise ValueError("Grasp experiment requires task=grasp; use experiments.newton_switch for switch")
    return run_experiment(config, GraspTask)


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="config")
def main(config):
    run(config)


if __name__ == "__main__":
    main()
