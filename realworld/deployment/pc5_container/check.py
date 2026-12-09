"""Explicit image acceptance, never called by the normal tracker entrypoint.

--imports works without GPU; --gpu runs kernels; --models also loads the real
weights and runs synthetic inputs. No robot clients or actuator publishers.
"""
import argparse
import gc
import importlib
import importlib.metadata
import json
import platform
import sys
from pathlib import Path


VERSIONS = {"torch": "2.5.1", "torchvision": "0.20.1", "warp-lang": "1.18.0",
            "nvdiffrast": "0.4.0", "sam-2": "1.0"}
PREFIX = Path("/home/unitree/miniforge3/envs/pose_tracker")


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def check_imports():
    require(platform.machine() == "aarch64", "需要 ARM64 Jetson，不可使用笔记本 x86 环境")
    require(sys.version_info[:2] == (3, 12), "需要 Python 3.12")
    versions = {}
    for package, expected in VERSIONS.items():
        actual = importlib.metadata.version(package)
        require(actual.split("+")[0] == expected, f"{package}: 需要 {expected}，实际 {actual}")
        versions[package] = actual
    for name in ("torch", "torchvision", "warp", "nvdiffrast", "sam2", "rclpy"):
        module = importlib.import_module(name)
        location = Path(module.__file__).resolve()
        require(location.is_relative_to(PREFIX), f"{name} 未安装到独立环境: {location}")
    import torch
    require(torch.version.cuda == "12.2", f"需要 CUDA 12.2 构建，实际 {torch.version.cuda}")
    for name in ("pose_tracker_msgs.srv", "pose_tracker_ros.pose_tracker_node",
                 "pose_tracker_ros.segmenter_node", "pose_tracker_bringup"):
        importlib.import_module(name)
    print(json.dumps({"python": platform.python_version(), "packages": versions,
                      "torch_cuda": torch.version.cuda}, indent=2))


def check_weights():
    from pose_tracker_core.weights import (SAM2_SMALL, FOUNDATIONPOSE_REFINER,
                                          FOUNDATIONPOSE_SCORER, verified)
    for weights in (SAM2_SMALL, FOUNDATIONPOSE_REFINER, FOUNDATIONPOSE_SCORER):
        verified(weights)
    print("权重大小与 SHA256 检查通过")


def check_gpu(models=False):
    import numpy as np
    import torch
    import warp as wp
    import nvdiffrast.torch as dr
    require(torch.cuda.is_available(), "CUDA 不可用；检查 NVIDIA runtime 和兼容库")
    require(torch.cuda.get_device_capability(0) == (8, 7), "此配置针对 Orin sm_87")
    x = torch.eye(8, device="cuda")
    require(torch.allclose(x @ x, x), "CUDA 矩阵计算错误")
    convolution = torch.nn.Conv2d(3, 4, 3).cuda().eval()
    with torch.inference_mode():
        y = convolution(torch.zeros((1, 3, 16, 16), device="cuda"))
    require(bool(torch.isfinite(y).all()), "CUDA 卷积结果包含无效数值")
    wp.init()
    require(wp.get_cuda_devices(), "Warp 未识别 GPU")
    require(np.allclose(wp.zeros(8, device="cuda:0").numpy(), 0), "Warp 显存读写错误")
    context = dr.RasterizeCudaContext(device="cuda")
    vertices = torch.tensor([[[-0.5, -0.5, 0, 1], [0.5, -0.5, 0, 1],
                              [0, 0.5, 0, 1]]], device="cuda", dtype=torch.float32)
    faces = torch.tensor([[0, 1, 2]], device="cuda", dtype=torch.int32)
    raster, _ = dr.rasterize(context, vertices, faces, resolution=[16, 16])
    require(bool((raster[..., 3] > 0).any()), "NVDiffRast 未栅格化出三角形")
    torch.cuda.synchronize()
    print("CUDA / cuDNN 卷积 / Warp / NVDiffRast 运算通过:", torch.cuda.get_device_name(0))
    del context, raster, convolution, y
    if not models:
        return
    from pose_tracker_core.gpu.foundationpose.engine import load
    from pose_tracker_core.gpu.segment.network import Sam2Network
    from pose_tracker_core.weights import SAM2_SMALL
    networks = load(engine="torch", device="cuda")
    with torch.inference_mode():
        size = networks.refiner_config.input_size
        crop = torch.zeros((1, 6, size, size), device="cuda")
        translation, rotation = networks.refine(crop, crop)
        size = networks.scorer_config.input_size
        crop = torch.zeros((1, 1, 6, size, size), device="cuda")
        score = networks.score(crop, crop)
    require(all(bool(torch.isfinite(t).all()) for t in (translation, rotation, score)),
            "FoundationPose 合成输入推理结果包含无效数值")
    print("FoundationPose 原 refiner/scorer 权重加载和合成输入推理通过")
    del networks, crop, translation, rotation, score
    gc.collect()
    torch.cuda.empty_cache()
    sam = Sam2Network(SAM2_SMALL.path(), device="cuda", compiled=False)
    sam.encode(np.zeros((480, 640, 3), dtype=np.uint8))
    torch.cuda.synchronize()
    print("SAM2 原权重加载和合成图像编码通过；尚未验收真实相机分割/物体位姿")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--imports", action="store_true")
    parser.add_argument("--gpu", action="store_true")
    parser.add_argument("--models", action="store_true")
    args = parser.parse_args()
    check_imports()
    check_weights()
    if args.gpu or args.models:
        check_gpu(models=args.models)
