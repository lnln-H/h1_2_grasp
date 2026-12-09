"""One object catalogue for simulation geometry, perception and real grasping.

Editable checkouts read assets/objects/*.yaml. Wheels bundle those same files.
Cuboid meshes are derived from the catalogue and cached in the output workspace.
"""

import argparse
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import re
import tempfile

import numpy as np
import yaml

from h1_2_wbc.paths import ASSET_DIR, OUTPUT_DIR, SOURCE_ROOT, PACKAGE_DIR

OBJECT_DIR = (SOURCE_ROOT / "assets/objects" if PACKAGE_DIR.parent.name == "src"
              else ASSET_DIR / "objects")


def _vector(value, length, name, *, positive=False):
    array = np.asarray(value, dtype=float)
    if (array.shape != (length,) or not np.isfinite(array).all()
            or (positive and np.any(array <= 0))):
        raise ValueError(f"Object {name} must contain {length} finite"
                         + (" positive values" if positive else " values"))
    return tuple(float(v) for v in array)


@dataclass(frozen=True)
class ObjectSpec:
    asset_id: str
    size_m: tuple
    mass_kg: float
    friction: tuple
    rgba: tuple

    @property
    def half_extents_m(self):
        return tuple(v / 2 for v in self.size_m)

    @property
    def mesh_path(self):
        """Generate a centered, metre-scale OBJ; geometry has no separate settings."""
        digest = hashlib.sha256(json.dumps(self.size_m).encode()).hexdigest()[:16]
        path = OUTPUT_DIR / "object_meshes" / f"{self.asset_id}_{digest}.obj"
        x, y, z = self.half_extents_m
        vertices = [(-x, -y, -z), (x, -y, -z), (x, y, -z), (-x, y, -z),
                    (-x, -y, z), (x, -y, z), (x, y, z), (-x, y, z)]
        faces = [(1, 4, 3, 2), (5, 6, 7, 8), (1, 2, 6, 5),
                 (2, 3, 7, 6), (3, 4, 8, 7), (4, 1, 5, 8)]
        text = f"# Generated from object asset {self.asset_id}; metres; centered.\n"
        text += "".join("v " + " ".join(format(v, ".17g") for v in row) + "\n" for row in vertices)
        text += "".join("f " + " ".join(map(str, row)) + "\n" for row in faces)
        if not path.is_file() or path.read_text() != text:
            path.parent.mkdir(parents=True, exist_ok=True)
            with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as stream:
                stream.write(text)
                temporary = Path(stream.name)
            temporary.replace(path)
        return path.resolve()

    def geom_attributes(self):
        return {"type": "box", "size": " ".join(map(str, self.half_extents_m)),
                "mass": str(self.mass_kg), "friction": " ".join(map(str, self.friction)),
                "rgba": " ".join(map(str, self.rgba))}

    def require_size(self, size, context):
        value = np.asarray(size, dtype=float)
        if (value.shape != (3,) or not np.isfinite(value).all()
                or not np.allclose(value, self.size_m, rtol=0, atol=1e-8)):
            raise ValueError(f"{context}: size does not match object asset {self.asset_id} ({self.size_m})")


def load_object(asset_id):
    if not isinstance(asset_id, str) or not re.fullmatch(r"[a-z][a-z0-9_]*", asset_id):
        raise ValueError("Object asset ID must be a lowercase catalogue name")
    path = OBJECT_DIR / f"{asset_id}.yaml"
    if not path.is_file():
        raise ValueError(f"Unknown object asset {asset_id!r}: {path}")
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or set(data) != {"shape", "size_m", "mass_kg", "friction", "rgba"}:
        raise ValueError(f"Invalid object manifest: {path}")
    if data["shape"] != "box":
        raise ValueError(f"Unsupported object shape in {path}; expected box")
    size = _vector(data["size_m"], 3, "size_m", positive=True)
    mass = float(data["mass_kg"])
    friction = _vector(data["friction"], 3, "friction")
    color = _vector(data["rgba"], 4, "rgba")
    if (not np.isfinite(mass) or mass <= 0 or min(friction) < 0
            or min(color) < 0 or max(color) > 1):
        raise ValueError(f"Invalid mass, friction or color in {path}")
    return ObjectSpec(asset_id, size, mass, friction, color)


def object_field(asset_id, field):
    """OmegaConf resolver; only derived/catalogue properties are exposed."""
    spec = load_object(asset_id)
    if field == "mesh_path":
        return str(spec.mesh_path)
    if field in {"size_m", "half_extents_m", "friction", "rgba"}:
        return list(getattr(spec, field))
    if field == "mass_kg":
        return spec.mass_kg
    raise ValueError(f"Unknown object field: {field}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("asset_id", nargs="?", help="For example: paperbox or grasp_block")
    parser.add_argument("--config", type=Path, help="Read object_asset from a realworld YAML")
    parser.add_argument("--field", choices=("mesh_path", "size_m", "half_extents_m", "mass_kg"))
    args = parser.parse_args()
    if bool(args.asset_id) == bool(args.config):
        parser.error("Specify either asset_id or --config")
    asset_id = args.asset_id
    if args.config:
        asset_id = yaml.safe_load(args.config.read_text())["object_asset"]
    spec = load_object(asset_id)
    if args.field:
        value = object_field(asset_id, args.field)
        print(value if isinstance(value, str) else json.dumps(value))
    else:
        print(json.dumps({"object_asset": asset_id, "size_m": spec.size_m,
                          "mass_kg": spec.mass_kg, "mesh_path": str(spec.mesh_path)}, indent=2))


if __name__ == "__main__":
    main()
