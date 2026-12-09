# PC5 Jetson 识别容器

当前状态：容器配方与导出/构建/启动脚本已准备；PC5 断电离线，尚未导出完整依赖、构建镜像或通过容器 GPU/模型验收。仅有本目录不能宣称容器已可运行。

目标是在 PC5 启动预装 ROS Humble、FoundationPose、SAM2 的 ARM64 GPU 镜像。选择保留已批准的 Python 3.12 / PyTorch 2.5.1 / torchvision 0.20.1 / CUDA 12.2 / Warp 1.18 / nvdiffrast 0.4，FoundationPose 使用现有 Torch 后端，SAM2 关闭现有 compiled 开关。没有更换算法、权重、ROS 话题或抓取状态机。

## 镜像组成

- 基础镜像：NVIDIA `nvcr.io/nvidia/l4t-jetpack:r35.3.1`，匹配 PC5 的 Ubuntu 20.04 / L4T R35.3.1。此基础镜像自身含 CUDA 11.4，并没有自带 PyTorch 2.5.1。
- 在基础镜像中增加已准备的 CUDA 12.2 Toolkit 和 Jetson CUDA upgrade compat 库；只改变容器的动态库搜索路径，不刷机，不替换宿主系统驱动或 `/usr/local/cuda`。
- 从 PC5 独立 `pose_tracker` 环境导出**实际已安装**的 ARM Python/ROS/GPU 依赖，按原绝对路径恢复；不运行本机 x86 的 uv.lock，也不复制 x86 wheels。
- 复制原识别项目的 `core/src`、ROS `src` 和已构建 `install`，将软链接解引用；不需要在 Docker 构建期间再次编译 ROS 消息。
- 预装 FoundationPose refiner/scorer 与 SAM2.1-small 原权重；图像输入仍来自宿主机相机驱动的 ROS 话题。PC3 的身体控制、PC5 相机/手/雷达驱动保持现有启动方式。

这是**已安装 ARM 环境的容器封装**，不是下载一个现成镜像就能跳过尚未完成的 PyTorch 编译。首次仍须完成 PyTorch、torchvision、nvdiffrast 的安装；之后所有依赖和权重封装在镜像里，启动不再安装 PyTorch。Warp/NVDiffRast 等组件首次使用可能生成 GPU 核函数缓存，和整套 PyTorch 源码构建不同。

导出脚本要求上述版本全部存在，并检查 ROS Python/消息接口、源码模块、CUDA 构建版本及权重 SHA256；未满足就明确失败，不替用户降级版本、自动下载或从头编译。当前 PyTorch 在断电前尚未安装完成，不能立即生成完整镜像。

## 1. PC5 恢复供电后准备依赖

先核对 PC5 时间和原构建状态；如需续编，沿用原目录与构建参数，保留已完成的对象文件。不要执行 build clean、删除构建目录或同时再开一份 PyTorch 构建。

待独立环境已安装 torch 2.5.1、torchvision 0.20.1、Warp 1.18、nvdiffrast 0.4、SAM2 1.0 且可导入后，再使用本工具。原 ROS 环境应在 `/home/unitree/miniforge3/envs/pose_tracker`，项目在 `/home/unitree/pose_tracker_ros2`，原权重在 `/home/unitree/.cache/pose-tracker-core/objects/weights`。

## 2. 上传配方并导出构建上下文

在笔记本（只上传本目录，不上传凭据）：

```bash
scp -r /home/lnln/sim/newton_h1_2_scene/realworld/deployment/pc5_container \
  unitree@192.168.123.165:/home/unitree/h1_deployment/
```

PC5 上以 unitree 用户执行（不用 sudo）：

```bash
cd /home/unitree/h1_deployment/pc5_container
bash prepare_context.sh /home/unitree/h1_container_contexts/pc5-tracker-v1
```

脚本读取现有环境，不修改它。导出文件包括四个 tar.gz、软件版本清单 `payload-manifest.json`、`pip-freeze.txt`、配方和 `SHA256SUMS`。保留原绝对路径以兼容 ROS 原生库、脚本前缀与 editable 模块；不需要安装 Conda 本体到镜像。不打包登录凭据、系统网络配置、相机/手驱动或 bridge 实现。

至少预留 12 GiB；实际需求取决于环境与 CUDA 大小，完整 Docker 镜像还会占空间。基础镜像首次拉取需要网络，也可在兼容设备预先 `docker save` / `docker load`。不要因空间不足删除当前增量编译目录。打包失败会保留 `.partial-*` 目录，先排查后人工处理。

## 3. 构建与验收

PC5 需要已安装 Docker 和 NVIDIA Container Runtime，并能运行 `--runtime nvidia`。本配方不自动安装 Docker、不把用户加入 docker 组、不修改 daemon 配置；现场应按 NVIDIA 官方文档配置后再执行。

```bash
sudo bash build.sh /home/unitree/h1_container_contexts/pc5-tracker-v1
sudo bash run.sh check --gpu
sudo bash run.sh check --models
```

`build.sh` 校验上下文 SHA256，基于实际 ARM64 架构构建固定标签：

```text
h1-pc5-tracker:l4t-r35.3.1-torch2.5.1-cu122-v1
```

构建期间只做无 GPU 导入和权重校验，不声称 GPU 可用。`check --gpu` 显式验证 CUDA 矩阵运算、卷积、Warp 显存读写和 NVDiffRast 三角形栅格化。`check --models` 额外验证原 FoundationPose 两个网络合成输入推理、SAM2 原权重加载和合成图像编码；不调用身体控制服务，不发送手部命令。真实分割/位姿效果仍需实际 RGB-D 验收。

镜像按构建输入保留依赖；若导入失败指向镜像外的额外系统库、GPU compat 库冲突或新源码兼容问题，应先定位补齐，再重新验收，不能绕过检查声称成功。

## 4. 启动识别

先按原方式启动右腕相机；不要同时运行原裸机 tracker 和容器 tracker。现有 `pc5.launch.py` 会启动裸机 tracker，因此不能同时整套启动它和本容器；目前不修改这个既有总入口。

```bash
sudo bash run.sh tracker
# 按 Ctrl+C 结束本容器；不触碰身体控制和宿主机相机驱动。
```

容器使用 NVIDIA runtime、host 网络、domain 0、CycloneDDS、默认 eth10；没有 `--privileged`，没有挂载 Docker socket。默认按调用者 UID/GID 和补充组运行。模型与生成缓存放在独立 Docker 卷 `h1-pc5-tracker-cache-v1`，首次由镜像预装权重初始化，避免改动裸机识别缓存。

原物体模型注册使用的任务项目按原 PC5 路径只读挂载；不挂载原 bridge 工作空间。环境覆盖：

```bash
sudo env H1_DDS_INTERFACE=eth10 \
  H1_SCENE_ROOT=/home/unitree/sim/newton_h1_2_scene \
  H1_TRACKER_IMAGE=h1-pc5-tracker:l4t-r35.3.1-torch2.5.1-cu122-v1 \
  bash run.sh tracker
```

默认仍使用 `/camera/right/color/image_raw`、`/camera/right/aligned_depth_to_color/image_raw`、`/camera/right/color/camera_info`，手动框选关闭。原 `tracker.launch.py` 的其他 ROS 参数可追加在 tracker 后。

首次现场验收需确认容器发现相机话题、PC3 能调用原识别服务并读取物体位姿、无第二套同名识别节点。此处不启用开机服务、不自动重启、不改机器人网络或使能身体。

## 5. 保存为离线镜像

只有全部验收通过后才标记为可交付镜像：

```bash
sudo docker save h1-pc5-tracker:l4t-r35.3.1-torch2.5.1-cu122-v1 \
  -o /home/unitree/h1-pc5-tracker-v1.tar
sha256sum /home/unitree/h1-pc5-tracker-v1.tar
# 同型号、同 L4T 的目标 PC5：sudo docker load -i h1-pc5-tracker-v1.tar
```

不要把容器当成跨 JetPack 主版本通用镜像。后续若升级 JetPack，应重新选择基础镜像并验证 GPU 库。

参考：[NVIDIA L4T JetPack 基础镜像](https://catalog.ngc.nvidia.com/orgs/nvidia/containers/l4t-jetpack)、[Jetson CUDA 升级说明](https://docs.nvidia.com/cuda/archive/12.2.0/pdf/CUDA-For-Tegra-AppNote.pdf)、[Jetson 容器运行参考](https://github.com/dusty-nv/jetson-containers/blob/master/docs/run.md)。这些是基础设施依据，不代表当前自定义识别镜像已通过 NVIDIA 或本项目实机验收。
