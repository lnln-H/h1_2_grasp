"""FoundationPose 与 DexGraspNet 的可选适配层。

这两个项目的官方代码和权重依赖较重，且输入输出格式不同于 Newton。
本文件只负责统一接口：相机/深度数据先交给 FoundationPose 得到物体 6D
位姿，再交给 DexGraspNet 生成手掌和手指抓取姿态。没有安装依赖或权重时，
程序会给出明确错误，而不是使用错误的抓取点。
"""

from __future__ import annotations

from dataclasses import dataclass
from pathlib import Path
from typing import Any

import numpy as np


@dataclass(frozen=True)
class GraspCandidate:
    """DexGraspNet 输出的一个候选抓取。"""

    palm_position: np.ndarray
    palm_quaternion_wxyz: np.ndarray
    finger_joint_values: dict[str, float]
    score: float


class FoundationPoseAdapter:
    """FoundationPose 6D 位姿估计适配器。

    官方 FoundationPose 需要 RGB、深度、相机内参、物体 CAD 网格和权重。
    这些数据必须由调用方显式传入后再调用 :meth:`estimate`。
    """

    def __init__(self, repo_dir: str | Path, weights_dir: str | Path) -> None:
        self.repo_dir = Path(repo_dir).expanduser().resolve()
        self.weights_dir = Path(weights_dir).expanduser().resolve()
        if not self.repo_dir.is_dir():
            raise FileNotFoundError(f"FoundationPose 仓库不存在：{self.repo_dir}")
        if not self.weights_dir.exists():
            raise FileNotFoundError(f"FoundationPose 权重目录不存在：{self.weights_dir}")
        try:
            import torch  # noqa: F401
        except ImportError as exc:
            raise RuntimeError("FoundationPose 需要 CUDA 版 PyTorch，请先安装 torch。") from exc

    def estimate(
        self,
        rgb: np.ndarray,
        depth_m: np.ndarray,
        camera_matrix: np.ndarray,
        object_mesh: str | Path,
    ) -> tuple[np.ndarray, np.ndarray, float]:
        """返回 ``(位置 xyz, 四元数 wxyz, 置信度)``。

        这里不伪造推理结果；真正的官方推理调用应在本机按 FoundationPose
        README 的模型初始化方式接入，避免把 GroundTruth 当成视觉结果。
        """

        raise NotImplementedError(
            "请按 third_party/FoundationPose 的官方 run_demo.py 初始化估计器，"
            "再将其输出接到此接口。当前场景尚未生成 RGB-D 帧。"
        )


class DexGraspNetAdapter:
    """DexGraspNet 灵巧手抓取姿态适配器。"""

    def __init__(self, repo_dir: str | Path, checkpoint: str | Path) -> None:
        self.repo_dir = Path(repo_dir).expanduser().resolve()
        self.checkpoint = Path(checkpoint).expanduser().resolve()
        if not self.repo_dir.is_dir():
            raise FileNotFoundError(f"DexGraspNet 仓库不存在：{self.repo_dir}")
        if not self.checkpoint.is_file():
            raise FileNotFoundError(f"DexGraspNet 权重文件不存在：{self.checkpoint}")
        try:
            import torch  # noqa: F401
        except ImportError as exc:
            raise RuntimeError("DexGraspNet 需要 CUDA 版 PyTorch，请先安装 torch。") from exc

    def generate(self, object_mesh: str | Path, object_pose: Any) -> list[GraspCandidate]:
        """根据物体网格和 6D 位姿生成候选抓取。"""

        raise NotImplementedError(
            "DexGraspNet 官方仓库包含数据/优化流程，但需要对应灵巧手配置和权重；"
            "请在此处接入生成的 palm pose 与 FTP 手指关节目标。"
        )
