"""Hydra composition shared by CLI, experiments and installed packages."""

from pathlib import Path

from hydra import compose, initialize_config_dir
from omegaconf import OmegaConf

from h1_2_wbc.paths import ASSET_DIR, PACKAGE_DIR, SOURCE_ROOT
from h1_2_wbc.objects import object_field

def _object_config_field(asset_id, field):
    value = object_field(asset_id, field)
    # Container results must be OmegaConf nodes so --cfg --resolve and save work.
    return OmegaConf.create(value) if isinstance(value, list) else value


if not OmegaConf.has_resolver("object_field"):
    OmegaConf.register_new_resolver("object_field", _object_config_field)

CONFIG_DIR = (
    SOURCE_ROOT / "config"
    if PACKAGE_DIR.parent.name == "src" and (SOURCE_ROOT / "config/config.yaml").is_file()
    else PACKAGE_DIR / "config"
)


def load_config(overrides=(), config_name="config"):
    """Compose the exact CLI configuration without invoking an argument parser."""
    with initialize_config_dir(version_base="1.3", config_dir=str(CONFIG_DIR)):
        return compose(config_name=config_name, overrides=list(overrides))


def load_ik_settings(overrides=None):
    """Load shared IK parameters without composing any simulation task or scene."""
    defaults = OmegaConf.load(CONFIG_DIR / "shared/arm_ik.yaml")
    return OmegaConf.merge(defaults, overrides or {})


def teaching_path(tuning_path, side):
    if side not in ('left', 'right'):
        raise ValueError('Invalid teaching side')
    path = Path(tuning_path)
    return path.with_name(f'{path.stem}_taught_{side}.yaml')


def load_real_grasp_config(program, object_asset=None, tuning_path=None, overrides=(), *, side=None):
    """Apply a physical-only overlay. Simulation load_config never reads it."""
    selected = tuple(overrides) + (() if object_asset is None else (f'object_asset={object_asset}',))
    profile = load_config(config_name=program, overrides=selected)
    path = Path(tuning_path) if tuning_path is not None else SOURCE_ROOT / 'realworld/grasp/tuning.yaml'
    tuning = OmegaConf.load(path)
    result = OmegaConf.merge(OmegaConf.create(OmegaConf.to_container(profile, resolve=False)), tuning)
    # Written by the real pose teaching tool; simulation never loads this file.
    taught_path = path.with_name(path.stem + '_taught.yaml')
    if taught_path.is_file():
        taught = OmegaConf.load(taught_path)
        if taught.pop('capture_object_asset', None) != result.object_asset:
            raise ValueError(f'Taught grasp object differs from the selected object: {taught_path}')
        result = OmegaConf.merge(result, taught)
    if side is not None:
        local = teaching_path(path, side)
        if local.is_file():
            overlay = OmegaConf.load(local)
            if overlay.pop('capture_object_asset', None) != result.object_asset or overlay.pop('side', None) != side:
                raise ValueError(f'Wrong teaching side or asset: {local}')
            # Replace whole joint maps so the old right-hand keys cannot leak into left captures.
            for key in ('vision_observation_arm', 'grasp_hand_open_targets_rad', 'grasp_hand_closed_targets_rad'):
                if key in overlay.task:
                    result.task[key] = overlay.task.pop(key)
            if overlay.task.get('grasp_pose'):
                overlay.task.grasp_pose = str((local.parent / overlay.task.grasp_pose).resolve())
                result.task.teaching_side = side
            result = OmegaConf.merge(result, overlay)
    return result


def load_real_grasp_tuning(program, object_asset=None, tuning_path=None, *, side=None):
    """Resolve real interface values from the physical-only tuning overlay."""
    profile = load_real_grasp_config(program, object_asset, tuning_path, side=side)
    if 'real_grasp_tuning' not in profile:
        raise ValueError('Real tuning file must define real_grasp_tuning')
    return OmegaConf.to_container(profile.real_grasp_tuning, resolve=True)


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
