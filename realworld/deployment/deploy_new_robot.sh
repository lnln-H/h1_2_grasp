#!/usr/bin/env bash
# Run on the laptop. All special assets are on this laptop; public packages use the laptop proxy.
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
scene="$(cd "$here/../.." && pwd)"
sim_root="$(cd "$scene/.." && pwd)"
user_root="$(cd "$sim_root/.." && pwd)"
tracker="${H1_LOCAL_TRACKER:-$user_root/pose_tracker_ros2}"
weights="${H1_LOCAL_WEIGHTS:-$user_root/pose-tracker-weights}"
assets="${H1_LOCAL_ROBOT_ASSETS:-$sim_root/deployment_packages/h1_robot_assets}"
torch="$sim_root/deployment_packages/torch_orin_cp312_cuda122/torch-2.5.1-cp312-cp312-linux_aarch64.whl"
proxy_port="${H1_LAPTOP_PROXY_PORT:-7897}"
role="${1:-}"; target="${2:-}"
if [[ "$role" == both ]]; then
    [[ $# == 3 && "$2" =~ ^[a-zA-Z0-9._-]+@[a-zA-Z0-9._-]+$ && "$3" =~ ^[a-zA-Z0-9._-]+@[a-zA-Z0-9._-]+$ && "$2" != "$3" ]] || { echo '用法: deploy_new_robot.sh both unitree@新PC3 unitree@新PC5' >&2; exit 2; }
    bash "$0" pc3 "$2"
    bash "$0" pc5 "$3"
    exit 0
fi
if [[ "$role" == --help || "$role" == -h || $# != 2 ]]; then
    cat <<'USAGE'
用法：bash deploy_new_robot.sh pc3|pc5 unitree@新机器地址
      bash deploy_new_robot.sh both unitree@新PC3地址 unitree@新PC5地址
只需要本笔记本和新机器人；原机器人无需连接。笔记本 HTTP 代理端口默认 7897。
可用 H1_LAPTOP_PROXY_PORT、H1_LOCAL_TRACKER、H1_LOCAL_WEIGHTS、H1_LOCAL_ROBOT_ASSETS 覆盖路径或端口。
脚本不启动运控或驱动，不覆盖目标机已有安装。目标机需要 SSH 密钥、rsync 和 sudo。
USAGE
    [[ "$role" == --help || "$role" == -h ]] && exit 0
    exit 2
fi
[[ "$role" == pc3 || "$role" == pc5 ]] || { echo '角色必须为 pc3 或 pc5' >&2; exit 2; }
[[ "$target" =~ ^[a-zA-Z0-9._-]+@[a-zA-Z0-9._-]+$ && "$proxy_port" =~ ^[0-9]+$ ]] || { echo '地址或代理端口格式错误' >&2; exit 2; }
(( 10#$proxy_port >= 1 && 10#$proxy_port <= 65535 )) || { echo '代理端口必须在 1 到 65535 之间。' >&2; exit 2; }
[[ -t 0 && -t 1 ]] || { echo '请在笔记本交互终端运行，以便输入目标机 sudo 密码。' >&2; exit 1; }
command -v rsync >/dev/null
command -v curl >/dev/null
[[ -f "$tracker/src/pose_tracker_msgs/package.xml" && -f "$scene/outputs/object_meshes/paperbox_0a9170cf08593e5a.obj" && -f "$scene/src/h1_2_wbc/assets/standing/policy_model_15919.onnx" && -f "$here/config/H1_2_bridge_hardware.yaml" ]] || { echo '笔记本缺少项目源码、物体网格、策略或 bridge 硬件参数。' >&2; exit 1; }
if [[ "$role" == pc5 ]]; then
    for p in sensor_py312_ws/install/local_setup.bash sensor_py312_ws/install/realsense2_camera/lib/librealsense2_camera.so sensor_py312_ws/install/livox_ros_driver2/lib/liblivox_ros_driver2.so dfx_inspire_service/build/inspire_h1 sensor_native/lib/libddsc.so.0 sensor_native/lib/libddscxx.so.0 livox_ws/src/livox_ros_driver2/config/MID360_config.json h1_driver_syslibs/libspdlog.so.1 h1_gpu_build/vision/dist/torchvision-0.20.1-cp312-cp312-linux_aarch64.whl h1_gpu_build/warp/dist/warp_lang-1.18.0-py3-none-linux_aarch64.whl miniforge3/envs/pose_tracker/lib/librealsense2.so.2.58.3 miniforge3/envs/pose_tracker/lib/python3.12/site-packages/nvdiffrast miniforge3/envs/pose_tracker/lib/python3.12/site-packages/nvdiffrast-0.4.0.dist-info miniforge3/envs/pose_tracker/lib/python3.12/site-packages/_nvdiffrast_c.cpython-312-aarch64-linux-gnu.so usr/local/lib/liblivox_lidar_sdk_shared.so etc/udev/rules.d/60-h1-realsense.rules etc/sysctl.d/90-h1-camera-dds.conf; do
        [[ -e "$assets/$p" ]] || { echo "笔记本缺少 $assets/$p" >&2; exit 1; }
    done
    for f in "$torch" "$tracker/core/wheels/sam_2-1.0-py3-none-any.whl" "$weights/foundationpose/2023-10-28-18-33-37/model_best.pth" "$weights/foundationpose/2023-10-28-18-33-37/config.yml" "$weights/foundationpose/2024-01-11-20-02-45/model_best.pth" "$weights/foundationpose/2024-01-11-20-02-45/config.yml" "$weights/huggingface/facebook/sam2.1-hiera-small/sam2.1_hiera_small.pt"; do
        [[ -f "$f" ]] || { echo "笔记本缺少 $f" >&2; exit 1; }
    done
    printf '%s  %s\n' \
      e3c0e0cebe067cc4c6432153e9d15820c11222897f26e8ebac8d5ea56ea4db02 "$torch" \
      774700586ddc435d408fc01c9809c43e151232936369dfbea0f0f964ba471d60 "$weights/foundationpose/2023-10-28-18-33-37/model_best.pth" \
      81924d384bf5c26c646ee4783104982ae3d1e049c181c36641b6a7aeae494c26 "$weights/foundationpose/2024-01-11-20-02-45/model_best.pth" \
      6d1aa6f30de5c92224f8172114de081d104bbd23dd9dc5c58996f0cad5dc4d38 "$weights/huggingface/facebook/sam2.1-hiera-small/sam2.1_hiera_small.pt" \
      5fc3b2e993101018456b13c1cde77278fedad600bebef1a74b6a8f2258bbf718 "$assets/dfx_inspire_service/build/inspire_h1" \
      6cee8d8feb3fb928677acacf6a7966fb6bcea1c9869d291fd9e56cf23ba24fa4 "$assets/miniforge3/envs/pose_tracker/lib/python3.12/site-packages/_nvdiffrast_c.cpython-312-aarch64-linux-gnu.so" \
      c33e7bd70b6265ce5b5dfa0030a6caeaea0ff3245a16c6ecfe6abce1e8553e00 "$assets/usr/local/lib/liblivox_lidar_sdk_shared.so" | sha256sum -c -
fi
curl --fail --silent --show-error --head --location --max-time 30 --noproxy '' --proxy "http://127.0.0.1:$proxy_port" https://github.com/conda-forge/miniforge/releases/tag/26.9.4-2 >/dev/null || { echo '笔记本代理无法访问 GitHub，请检查代理和网络。' >&2; exit 1; }
if [[ "$role" == pc5 ]]; then
    curl --fail --silent --show-error --head --location --max-time 30 --noproxy '' --proxy "http://127.0.0.1:$proxy_port" https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/arm64/cuda-keyring_1.1-1_all.deb >/dev/null || { echo '笔记本代理无法访问 NVIDIA 软件源。' >&2; exit 1; }
fi
ssh_args=(-o BatchMode=yes -o ConnectTimeout=8)
ssh "${ssh_args[@]}" "$target" 'test "$(id -un)" = unitree && test "$HOME" = /home/unitree && test "$(uname -m)" = aarch64 && test -d /sys/class/net/eth10 && . /etc/os-release && test "$ID" = ubuntu && test "$VERSION_ID" = 20.04 && grep -Eq "^# R35 .*REVISION: 3[.]1([,[:space:]]|$)" /etc/nv_tegra_release && command -v rsync >/dev/null && command -v git >/dev/null && command -v curl >/dev/null && test ! -e "$HOME/h1_new_robot_setup" && test ! -e "$HOME/miniforge3" && test ! -e "$HOME/sim/newton_h1_2_scene" && test ! -e "$HOME/pose_tracker_ros2"' || { echo '目标机系统、网卡、rsync、git、curl 或目录检查未通过。' >&2; exit 1; }
required_kib=10485760; [[ "$role" != pc5 ]] || required_kib=26214400
target_available="$(ssh "${ssh_args[@]}" "$target" 'df -Pk "$HOME" | awk "END {print \$4}"')"
[[ "$target_available" =~ ^[0-9]+$ ]] && (( target_available >= required_kib )) || { echo "目标机至少需要 $((required_kib / 1048576)) GiB 空闲空间。" >&2; exit 1; }
if [[ "$role" == pc3 ]]; then
    ssh "${ssh_args[@]}" "$target" 'test ! -e "$HOME/humanoid_bridge_ws" && test ! -e "$HOME/sim/sairol_ws" && test ! -L "$HOME/sim/sairol_ws"' || { echo '目标 PC3 已有外部 bridge，拒绝覆盖。' >&2; exit 1; }
else
    ssh "${ssh_args[@]}" "$target" 'for p in sensor_py312_ws dfx_inspire_service sensor_native livox_ws h1_driver_syslibs h1_deployment .cache/pose-tracker-core; do test ! -e "$HOME/$p" && test ! -L "$HOME/$p" || exit 1; done; test ! -e /usr/local/cuda-12.2' || { echo '目标 PC5 已有驱动或 CUDA 12.2，拒绝覆盖。' >&2; exit 1; }
fi
H1_ROBOT_SSH="$target" bash "$here/../connect_robot.sh" --sync-only
ssh "${ssh_args[@]}" "$target" 'mkdir "$HOME/h1_new_robot_setup" && mkdir "$HOME/h1_new_robot_setup/assets"'
work=/home/unitree/h1_new_robot_setup
rsync -a --exclude=/.git --exclude=/.pixi --exclude=/.venv --exclude='__pycache__/' --exclude='/realworld/deployment/site.env' --exclude='/realworld/deployment/pc4.site.env' "$scene/" "$target:$work/scene/"
rsync -a --exclude=/.git --exclude=/.pixi --exclude=/.venv --exclude=/build --exclude=/install --exclude=/log --exclude=/.build --exclude='/core/wheels/*linux_x86_64.whl' --exclude='__pycache__/' "$tracker/" "$target:$work/tracker/"
if [[ "$role" == pc5 ]]; then
    rsync -a "$assets/" "$target:$work/assets/"
    ssh "${ssh_args[@]}" "$target" "mkdir -p '$work/assets/.cache/pose-tracker-core/objects/weights' '$work/assets/h1_gpu_build/pytorch/dist'"
    rsync -a "$weights/foundationpose" "$target:$work/assets/.cache/pose-tracker-core/objects/weights/"
    rsync -a "$weights/huggingface/facebook/sam2.1-hiera-small" "$target:$work/assets/.cache/pose-tracker-core/objects/weights/"
    rsync -a "$torch" "$target:$work/assets/h1_gpu_build/pytorch/dist/"
fi
rsync -a "$here/robostack_locks/" "$target:$work/locks/"
scp -q "$here/new_robot_install.sh" "$target:$work/new_robot_install.sh"
ssh -tt -o ExitOnForwardFailure=yes -R "18080:127.0.0.1:$proxy_port" "$target" "bash '$work/new_robot_install.sh' '$role'"
