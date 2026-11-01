"""Hydra composition shared by CLI, experiments and installed packages."""

from pathlib import Path

from hydra import compose, initialize_config_dir

from h1_2_wbc.paths import ASSET_DIR, PACKAGE_DIR, SOURCE_ROOT

CONFIG_DIR = (
    SOURCE_ROOT / "config"
    if PACKAGE_DIR.parent.name == "src" and (SOURCE_ROOT / "config/config.yaml").is_file()
    else PACKAGE_DIR / "config"
)


def load_config(overrides=(), config_name="config"):
    """Compose the exact CLI configuration without invoking an argument parser."""
    with initialize_config_dir(version_base="1.3", config_dir=str(CONFIG_DIR)):
        return compose(config_name=config_name, overrides=list(overrides))


def asset_path(value):
    path = Path(value).expanduser()
    return path.resolve() if path.is_absolute() else (ASSET_DIR / path).resolve()


def timing(config):
    sim = config.simulation
    if sim.physics_hz <= 0 or sim.control_hz <= 0 or sim.render_hz <= 0 or sim.camera_hz <= 0:
        raise ValueError("Simulation/control/render/camera frequencies must be positive")
    ratio = sim.physics_hz / sim.control_hz
    if not ratio.is_integer():
        raise ValueError("physics_hz must be an integer multiple of control_hz")
    return 1.0 / sim.physics_hz, 1.0 / sim.control_hz, int(ratio)
