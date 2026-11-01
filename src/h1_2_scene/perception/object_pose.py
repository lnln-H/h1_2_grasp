"""物体位姿识别接口。

当前用仿真真值模拟“唯一目标识别”，输出物块中心位姿。
以后接 FoundationPose、DexGrasp 或其他视觉模型时，只需替换 estimate()，
抓取状态机和 Newton 控制器不需要改动。
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class ObjectPoseEstimate:
    """识别模块输出的目标物体位姿。"""

    position: np.ndarray
    quaternion_wxyz: np.ndarray
    object_name: str = "red_block"
    confidence: float = 1.0


class GroundTruthObjectPose:
    """仿真阶段的真值识别器，作为视觉模型的接口占位。"""

    def estimate(
        self,
        position: tuple[float, float, float],
        quaternion_wxyz: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0),
    ) -> ObjectPoseEstimate:
        return ObjectPoseEstimate(
            position=np.asarray(position, dtype=np.float32),
            quaternion_wxyz=np.asarray(quaternion_wxyz, dtype=np.float32),
        )
