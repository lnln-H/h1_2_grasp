"""Validated right-arm waypoint input; no ROS or actuator operations."""
import json
from pathlib import Path

import numpy as np


from h1_2_wbc.joints import RIGHT_ARM_JOINT_NAMES as JOINTS


def load_waypoints(path, lower, upper):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    if data.get('unit') != 'radian' or tuple(data.get('joint_names', ())) != JOINTS:
        raise ValueError('Waypoint file must use radians and the exact right-arm joint order')
    rows = data.get('waypoints')
    if not isinstance(rows, list) or not rows:
        raise ValueError('Waypoint file is empty')
    lower, upper = np.asarray(lower)[20:27], np.asarray(upper)[20:27]
    points, names = [], []
    for row in rows:
        name = row.get('id')
        q = np.asarray(row.get('right_arm_q_rad'), dtype=float)
        if not isinstance(name, str) or not name or name in names:
            raise ValueError('Waypoint IDs must be nonempty and unique')
        if q.shape != (7,) or not np.isfinite(q).all() or np.any(q < lower) or np.any(q > upper):
            raise ValueError(f'Invalid or out-of-limit waypoint: {name}')
        points.append(q)
        names.append(name)
    return tuple(names), np.stack(points)
