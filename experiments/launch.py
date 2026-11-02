"""Optional Hydra dispatcher; each experiment owns its complete task logic."""

from importlib import import_module

import hydra

from h1_2_wbc.configuration import CONFIG_DIR


@hydra.main(version_base="1.3", config_path=str(CONFIG_DIR), config_name="config")
def main(config):
    name = config.task.name
    if name not in ("grasp", "switch"):
        raise ValueError(f"Unknown experiment: {name}")
    return import_module(f"experiments.newton_{name}").run(config)


if __name__ == "__main__":
    main()
