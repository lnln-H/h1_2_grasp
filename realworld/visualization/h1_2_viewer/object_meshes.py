"""Read the local copy of PC5's object catalogue; never register objects."""
from pathlib import Path
import math
import numpy as np
import yaml


class ObjectMeshes:
    def __init__(self, scene_root):
        self.root = Path(scene_root).resolve()
        path = self.root / 'realworld/deployment/config/pc5_tracker.yaml'
        self.error = None
        try:
            config = yaml.safe_load(path.read_text())['/pose_tracker/pose_tracker']['ros__parameters']
            self.entries = {name: config[name] for name in config['objects']}
        except (OSError, KeyError, TypeError, yaml.YAMLError) as error:
            self.entries = {}
            self.error = str(error)
        self.cache = {}

    def get(self, object_id):
        if object_id in self.cache:
            return self.cache[object_id]
        entry = self.entries.get(object_id)
        if entry is None:
            if self.error:
                raise ValueError(f'无法读取本地 PC5 清单: {self.error}')
            raise ValueError(f'本地 PC5 清单没有物体 {object_id}')
        path = Path(entry['mesh_path']).expanduser()
        path = (path if path.is_absolute() else self.root / path).resolve()
        if not path.is_relative_to(self.root) or not path.is_file():
            raise ValueError(f'本地模型不可用: {path}')
        scale = float(entry.get('mesh_scale', 1.0)) or 1.0
        if not math.isfinite(scale) or scale <= 0:
            raise ValueError('模型缩放必须为有限正数')
        import trimesh
        mesh = trimesh.load(str(path), force='scene', process=False).to_mesh()
        vertices, faces = np.asarray(mesh.vertices, dtype=np.float32) * scale, np.asarray(mesh.faces, dtype=np.uint32)
        if vertices.ndim != 2 or vertices.shape[1] != 3 or not np.isfinite(vertices).all() or not len(faces):
            raise ValueError('模型顶点或面无效')
        self.cache[object_id] = (vertices, faces)
        return self.cache[object_id]
