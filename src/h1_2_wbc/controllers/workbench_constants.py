"""手掌目标姿态，采用世界坐标旋转矩阵。"""

import numpy as np
from scipy.spatial.transform import Rotation

# Hand -Y is finger extension, -X is inward palm normal.
GRASP_ROTATION = (
    np.array([[1.0, 0.0, 0.0], [0.0, 0.0, -1.0], [0.0, 1.0, 0.0]]) @ Rotation.from_rotvec([0.0, 0.0, 0.6]).as_matrix()
)
TOP_ROTATION = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
WALL_ROTATION = TOP_ROTATION.copy()

# Official Inspire FTP palm frame: fingers extend along local +Z.
TOOL_TO_HAND_ROTATION = np.array([[0.0, -1.0, 0.0], [0.0, 0.0, -1.0], [1.0, 0.0, 0.0]])
GRASP_ROTATION = GRASP_ROTATION @ TOOL_TO_HAND_ROTATION
WALL_ROTATION = WALL_ROTATION @ TOOL_TO_HAND_ROTATION
