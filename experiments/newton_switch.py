"""Hydra switch experiment with the same Newton/MuJoCo environment."""

import hydra

from h1_2_wbc.apps.workbench import run_experiment
from h1_2_wbc.configuration import CONFIG_DIR


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="switch")
def main(config):
    run_experiment(config)


if __name__ == "__main__":
    main()
