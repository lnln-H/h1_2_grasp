"""Read machine-specific launch settings without depending on the working directory."""
from pathlib import Path
import os

import yaml


def load_config(role, project):
    root = Path(project).resolve()
    configured = os.environ.get('H1_DEPLOYMENT_CONFIG')
    path = Path(configured).expanduser() if configured else root / 'realworld' / 'deployment' / 'config' / f'{role}.yaml'
    if not path.is_absolute():
        path = root / path
    values = yaml.safe_load(path.read_text())
    if not isinstance(values, dict):
        raise ValueError(f'Deployment config must be a mapping: {path}')
    return values


def configured_path(value, project):
    path = Path(os.path.expandvars(str(value))).expanduser()
    return str(path if path.is_absolute() else Path(project) / path)


def pc5_ros_environment(project_root, interface):
    """Build the shared ROS environment for PC5 driver and vision processes."""
    return {
        'ROS_DOMAIN_ID': '0', 'ROS_LOCALHOST_ONLY': '0',
        'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
        'H1_SCENE_ROOT': project_root,
        'CYCLONEDDS_URI': [
            '<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="',
            interface, '"/></Interfaces></General></Domain></CycloneDDS>'],
    }
