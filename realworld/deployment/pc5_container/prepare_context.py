"""Snapshot installed ARM dependencies and source into a self-contained context.

Called by prepare_context.sh, not a robot runtime entrypoint. No package installs,
build cleanups, downloads, or access to the body controller workspace.
"""
import hashlib
import importlib.metadata
import json
import os
import platform
import shutil
import subprocess
import sys
import tarfile
import tempfile
from datetime import datetime, timezone
from pathlib import Path


def digest(path):
    result = hashlib.sha256()
    with path.open("rb") as handle:
        for data in iter(lambda: handle.read(1024 * 1024), b""):
            result.update(data)
    return result.hexdigest()


def include(info):
    if any(part in {".git", ".aws", ".ssh", ".codex", ".agents", "__pycache__",
                    ".pytest_cache", ".pixi", ".venv"} for part in Path(info.name).parts):
        return None
    return info


def main():
    destination = Path(sys.argv[1]).expanduser().absolute()
    if destination.exists():
        raise SystemExit(f"构建目录已存在，不覆盖: {destination}")
    prefix = Path("/home/unitree/miniforge3/envs/pose_tracker")
    workspace = Path("/home/unitree/pose_tracker_ros2")
    cuda = Path("/usr/local/cuda-12.2")
    weights = Path("/home/unitree/.cache/pose-tracker-core/objects/weights")
    required = [prefix / "bin/python", cuda / "compat/libcuda.so.1",
                workspace / "install/local_setup.bash", workspace / "src", workspace / "core/src",
                weights / "sam2.1-hiera-small", weights / "foundationpose"]
    for path in required:
        if not path.exists():
            raise SystemExit(f"缺少构建输入: {path}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    # These are compressed snapshots plus a subsequent image. Do not fill the
    # disk that holds the incremental PyTorch build.
    if shutil.disk_usage(destination.parent).free < 12 * 1024**3:
        raise SystemExit("请为构建上下文和后续镜像保留至少 12 GiB；不删除已有编译产物。")
    stage = Path(tempfile.mkdtemp(prefix=destination.name + ".partial-", dir=destination.parent))
    print("准备构建上下文:", stage, flush=True)
    recipe = Path(__file__).resolve().parent
    for name in ("Dockerfile", ".dockerignore", "entrypoint.sh", "check.py", "build.sh", "run.sh", "README.md"):
        shutil.copy2(recipe / name, stage / name)
    with tarfile.open(stage / "runtime-env.tar.gz", "w:gz", compresslevel=1, dereference=True) as archive:
        archive.add(prefix, arcname=str(prefix.relative_to("/")), filter=include)
    with tarfile.open(stage / "cuda122.tar.gz", "w:gz", compresslevel=1, dereference=True) as archive:
        archive.add(cuda, arcname=str(cuda.relative_to("/")), filter=include)
    with tarfile.open(stage / "tracker-workspace.tar.gz", "w:gz", compresslevel=1, dereference=True) as archive:
        for name in ("src", "install", "core/src"):
            path = workspace / name
            archive.add(path, arcname=str(path.relative_to("/")), filter=include)
    with tarfile.open(stage / "model-weights.tar.gz", "w:gz", compresslevel=1, dereference=True) as archive:
        for name in ("sam2.1-hiera-small", "foundationpose"):
            archive.add(weights / name, arcname=name, filter=include)
    manifest = {"created_utc": datetime.now(timezone.utc).isoformat(),
                "machine": platform.machine(), "python": platform.python_version(),
                "l4t": Path("/etc/nv_tegra_release").read_text(),
                "base_image": "nvcr.io/nvidia/l4t-jetpack:r35.3.1",
                "environment_prefix": str(prefix), "cuda": "12.2",
                "packages": {d.metadata["Name"]: d.version for d in importlib.metadata.distributions()
                             if d.metadata["Name"]}}
    (stage / "payload-manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    freeze = subprocess.check_output([sys.executable, "-m", "pip", "freeze", "--all"], text=True)
    (stage / "pip-freeze.txt").write_text(freeze)
    members = sorted(path for path in stage.iterdir() if path.is_file())
    (stage / "SHA256SUMS").write_text("".join(f"{digest(path)}  {path.name}\n" for path in members))
    os.rename(stage, destination)
    print("构建上下文完成:", destination)
    print("下一步: sudo bash", destination / "build.sh", destination)


if __name__ == "__main__":
    main()
