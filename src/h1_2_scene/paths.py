"""Read-only model resources and writable run directories."""

import os
from pathlib import Path

PACKAGE_DIR = Path(__file__).resolve().parent
SOURCE_ROOT = PACKAGE_DIR.parents[1]
ASSET_DIR = PACKAGE_DIR / "assets"
if not ASSET_DIR.is_dir():
    ASSET_DIR = SOURCE_ROOT / "assets"
if not ASSET_DIR.is_dir():
    raise FileNotFoundError("H1-2 assets are missing; reinstall h1_2_scene with its model resources")

# Installed packages must never write into site-packages. Editable checkouts
# keep the existing workspace behavior; wheels write relative to the caller.
_default_workspace = SOURCE_ROOT if ASSET_DIR == SOURCE_ROOT / "assets" else Path.cwd()
PROJECT_DIR = Path(os.environ.get("H1_2_SCENE_WORKSPACE", _default_workspace)).expanduser().resolve()
OUTPUT_DIR = PROJECT_DIR / "outputs"
WORKBENCH_DIR = OUTPUT_DIR / "scenes" / "workbench"
DEFAULT_GRASP_POSE = ASSET_DIR / "grasp_poses" / "right_ftp_table_grasp.json"
