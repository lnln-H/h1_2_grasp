#!/usr/bin/env bash
# Runs on the target from ~/h1_new_robot_setup; called by deploy_new_robot.sh.
set -eo pipefail
role="${1:-}"
[[ "$role" == pc3 || "$role" == pc5 ]] || { echo '用法: new_robot_install.sh pc3|pc5' >&2; exit 2; }
work="$HOME/h1_new_robot_setup"
[[ "$(id -un)" == unitree && "$HOME" == /home/unitree && -d "$work/assets" ]] || { echo '目标用户或预备目录不正确。' >&2; exit 1; }
for p in miniforge3 sim/newton_h1_2_scene pose_tracker_ros2; do
    [[ ! -e "$HOME/$p" && ! -L "$HOME/$p" ]] || { echo "目标已有 $HOME/$p，拒绝覆盖。" >&2; exit 1; }
done
available="$(df -Pk "$HOME" | awk 'END {print $4}')"
required=10485760
[[ "$role" != pc5 ]] || required=26214400
(( available >= required )) || { echo "目标机空间不足：需要至少 $((required / 1048576)) GiB 可用空间。" >&2; exit 1; }
if [[ "$role" == pc5 ]]; then
    cuda_available="$(df -Pk /usr/local | awk 'END {print $4}')"
    (( cuda_available >= 5242880 )) || { echo '/usr/local 需要至少 5 GiB 可用空间。' >&2; exit 1; }
fi
if [[ "$role" == pc3 ]]; then
    [[ ! -e "$HOME/humanoid_bridge_ws" && ! -e "$HOME/sim/sairol_ws" && ! -L "$HOME/sim/sairol_ws" ]] || { echo '目标已有 bridge，拒绝覆盖。' >&2; exit 1; }
else
    for p in sensor_py312_ws dfx_inspire_service sensor_native livox_ws h1_driver_syslibs h1_deployment .cache/pose-tracker-core; do
        [[ ! -e "$HOME/$p" && ! -L "$HOME/$p" ]] || { echo "目标已有 $HOME/$p，拒绝覆盖。" >&2; exit 1; }
    done
fi
proxy=http://127.0.0.1:18080
export http_proxy="$proxy" https_proxy="$proxy" HTTP_PROXY="$proxy" HTTPS_PROXY="$proxy" CONDA_NUMBER_CHANNEL_NOTICES=0
trap 'echo "部署中断。已创建的文件保留在 /home/unitree；请检查日志和现有目录，脚本不会自动覆盖重试。" >&2' ERR
if [[ "$role" == pc5 ]]; then
    [[ ! -e /usr/local/cuda-12.2 ]] || { echo '目标已有 CUDA 12.2，拒绝覆盖。' >&2; exit 1; }
    for spec in 'etc/udev/rules.d/60-h1-realsense.rules:/etc/udev/rules.d/60-h1-realsense.rules' 'etc/sysctl.d/90-h1-camera-dds.conf:/etc/sysctl.d/90-h1-camera-dds.conf'; do
        source_file="$work/assets/${spec%%:*}"; destination="${spec#*:}"
        [[ -f "$source_file" ]] || { echo "缺少 $source_file" >&2; exit 1; }
        [[ ! -e "$destination" ]] || cmp -s "$source_file" "$destination" || { echo "系统配置不同: $destination" >&2; exit 1; }
    done
    sudo -v
fi
curl --fail --location --retry 3 --proxy "$proxy" 'https://github.com/conda-forge/miniforge/releases/download/26.9.4-2/Miniforge3-26.9.4-2-Linux-aarch64.sh' -o "$work/miniforge.sh"
printf '%s  %s\n' 1adf18b530e4ffb00886ce6d5bd2eb1fa6311d2f14709b13bd154d8cd98d94c8 "$work/miniforge.sh" | sha256sum -c -
bash "$work/miniforge.sh" -b -p "$HOME/miniforge3"
if [[ "$role" == pc3 ]]; then envname=h1_control; else envname=pose_tracker; fi
"$HOME/miniforge3/bin/conda" create -y -n "$envname" --file "$work/locks/$role-conda-explicit.txt"
python="$HOME/miniforge3/envs/$envname/bin/python"
"$python" -m pip install --no-deps -r "$work/locks/$role-pypi-network.txt"
if [[ "$role" == pc5 ]]; then
    curl --fail --location --retry 3 --proxy "$proxy" 'https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2004/arm64/cuda-keyring_1.1-1_all.deb' -o "$work/cuda-keyring.deb"
    printf '%s  %s\n' 2f8d556a140f7ca008d20439f04a3c683225cef2d140ad726b854467f386117a "$work/cuda-keyring.deb" | sha256sum -c -
    previous_cuda="$(readlink -f /usr/local/cuda || true)"
    restore_cuda() { if [[ -n "$previous_cuda" && -d "$previous_cuda" ]]; then sudo update-alternatives --set cuda "$previous_cuda" || true; fi; }
    trap restore_cuda EXIT
    sudo dpkg -i "$work/cuda-keyring.deb"
    sudo apt-get -o "Acquire::http::Proxy=$proxy" -o "Acquire::https::Proxy=$proxy" -o Dir::Etc::sourcelist=/etc/apt/sources.list.d/cuda-ubuntu2004-arm64.list -o Dir::Etc::sourceparts=- update
    mapfile -t cuda_packages < "$work/locks/cuda-packages.txt"
    (( ${#cuda_packages[@]} == 37 )) || { echo 'CUDA 清单不完整。' >&2; exit 1; }
    plan="$(LC_ALL=C apt-get -s --no-upgrade --no-install-recommends install "${cuda_packages[@]}")"
    printf '%s\n' "$plan"
    [[ "$plan" =~ 0\ upgraded,\ [0-9]+\ newly\ installed,\ 0\ to\ remove ]] || { echo 'APT 计划包含其他升级或移除，停止。' >&2; exit 1; }
    sudo apt-get -y --no-upgrade --no-install-recommends -o "Acquire::http::Proxy=$proxy" -o "Acquire::https::Proxy=$proxy" install "${cuda_packages[@]}"
    for p in "${cuda_packages[@]}"; do [[ "$(dpkg-query -W -f='${Version}' "${p%%=*}" 2>/dev/null)" == "${p#*=}" ]] || { echo "CUDA 版本不符: $p" >&2; exit 1; }; done
    if [[ -n "$previous_cuda" && -d "$previous_cuda" ]]; then sudo update-alternatives --set cuda "$previous_cuda"; fi
    trap - EXIT
    "$python" -m pip install --no-deps \
        "$work/assets/h1_gpu_build/pytorch/dist/torch-2.5.1-cp312-cp312-linux_aarch64.whl" \
        "$work/assets/h1_gpu_build/vision/dist/torchvision-0.20.1-cp312-cp312-linux_aarch64.whl" \
        "$work/assets/h1_gpu_build/warp/dist/warp_lang-1.18.0-py3-none-linux_aarch64.whl" \
        "$work/tracker/core/wheels/sam_2-1.0-py3-none-any.whl"
    # These are the exact installed SDK and nvdiffrast files, streamed from the source PC5.
    cp -a "$work/assets/miniforge3/envs/pose_tracker/." "$HOME/miniforge3/envs/$envname/"
    install -m 644 "$work/assets/usr/local/lib/liblivox_lidar_sdk_shared.so" "$HOME/miniforge3/envs/$envname/lib/"
    "$HOME/miniforge3/bin/conda" env config vars set -n "$envname" CUDA_HOME=/usr/local/cuda-12.2 CUDA_PATH=/usr/local/cuda-12.2 CUDACXX=/usr/local/cuda-12.2/bin/nvcc TORCH_CUDA_ARCH_LIST=8.7 LD_LIBRARY_PATH="/usr/local/cuda-12.2/compat:/usr/local/cuda-12.2/lib64:$HOME/miniforge3/envs/$envname/lib" CC=/usr/bin/gcc CXX=/usr/bin/g++ CUDAHOSTCXX=/usr/bin/g++
fi
mkdir -p "$HOME/sim"
mv "$work/scene" "$HOME/sim/newton_h1_2_scene"
# Rewrite only the local-machine prefix in the copied taught overlay.
"$python" - "$HOME/sim/newton_h1_2_scene" <<'PY'
from pathlib import Path
import sys
root = Path(sys.argv[1])
for path in root.glob('realworld/grasp/*taught.yaml'):
    content = path.read_text()
    old = '/home/lnln/sim/newton_h1_2_scene/'
    if old in content:
        path.write_text(content.replace(old, ''))
PY
if [[ "$role" == pc3 ]]; then
    mkdir -p "$HOME/humanoid_bridge_ws/src"
    git clone https://github.com/DFKI-SAIROL/humanoid_bridge.git "$HOME/humanoid_bridge_ws/src/humanoid_bridge"
    git -C "$HOME/humanoid_bridge_ws/src/humanoid_bridge" checkout --detach fdf89e9862e580615136fef1856211f36340ee25
    cp "$HOME/sim/newton_h1_2_scene/realworld/deployment/config/H1_2_bridge_hardware.yaml" "$HOME/humanoid_bridge_ws/src/humanoid_bridge/robot_bridge/params/H1_2_config.yaml"
    source "$HOME/miniforge3/etc/profile.d/conda.sh"
    conda activate h1_control
    export CC="$CONDA_PREFIX/bin/aarch64-conda-linux-gnu-gcc" CXX="$CONDA_PREFIX/bin/aarch64-conda-linux-gnu-g++" CMAKE_BUILD_PARALLEL_LEVEL=2
    (cd "$HOME/humanoid_bridge_ws" && colcon build --executor sequential --packages-up-to robot_bridge --cmake-args -DBUILD_BOOSTER_T1=OFF -DBUILD_AGIBOT_X2=OFF -DCMAKE_BUILD_TYPE=Release)
    mv "$work/tracker" "$HOME/pose_tracker_ros2"
    (cd "$HOME/pose_tracker_ros2" && colcon build --executor sequential --packages-up-to pose_tracker_msgs --cmake-args -DBUILD_TESTING=OFF)
    ln -s "$HOME/humanoid_bridge_ws" "$HOME/sim/sairol_ws"
    "$python" -m pip check
    source "$HOME/humanoid_bridge_ws/install/local_setup.bash"
    dependencies="$(ldd "$HOME/humanoid_bridge_ws/install/robot_bridge/lib/robot_bridge/H1_2_bridge")"
    [[ "$dependencies" != *'not found'* ]] || { printf '%s\n' "$dependencies" >&2; exit 1; }
    export H1_ROS_ENV="$HOME/miniforge3/envs/h1_control" H1_BRIDGE_WORKSPACE="$HOME/humanoid_bridge_ws" H1_POSE_TRACKER_WORKSPACE="$HOME/pose_tracker_ros2" CONDA_TOOLCHAIN_HOST=aarch64-conda-linux-gnu UNITREE_NETWORK_INTERFACE=eth10
    bash "$HOME/sim/newton_h1_2_scene/realworld/grasp/run.sh" --check
else
    for path in sensor_py312_ws dfx_inspire_service sensor_native livox_ws h1_driver_syslibs; do mv "$work/assets/$path" "$HOME/$path"; done
    mkdir -p "$HOME/.cache"
    mv "$work/assets/.cache/pose-tracker-core" "$HOME/.cache/pose-tracker-core"
    mv "$work/tracker" "$HOME/pose_tracker_ros2"
    source "$HOME/miniforge3/etc/profile.d/conda.sh"
    conda activate pose_tracker
    export CMAKE_BUILD_PARALLEL_LEVEL=2
    source "$HOME/sensor_py312_ws/install/local_setup.bash"
    "$python" -m pip install --no-deps --no-build-isolation -e "$HOME/pose_tracker_ros2/core"
    (cd "$HOME/pose_tracker_ros2" && colcon build --executor sequential --packages-select pose_tracker_msgs pose_tracker_ros pose_tracker_bringup --cmake-args -DBUILD_TESTING=OFF)
    mkdir -p "$HOME/h1_deployment/cameras"
    cp "$HOME/sim/newton_h1_2_scene/realworld/deployment/pc5.sh" "$HOME/h1_deployment/pc5.sh"
    cp "$HOME/sim/newton_h1_2_scene/realworld/cameras/"{start_three_realsense.sh,three_realsense.launch.py} "$HOME/h1_deployment/cameras/"
    cp "$HOME/sim/newton_h1_2_scene/realworld/deployment/config/pc5-devices.env.example" "$HOME/h1_deployment/site.env"
    sudo install -m 644 "$work/assets/etc/udev/rules.d/60-h1-realsense.rules" /etc/udev/rules.d/60-h1-realsense.rules
    sudo install -m 644 "$work/assets/etc/sysctl.d/90-h1-camera-dds.conf" /etc/sysctl.d/90-h1-camera-dds.conf
    sudo usermod -aG dialout unitree
    sudo sysctl -p /etc/sysctl.d/90-h1-camera-dds.conf
    sudo udevadm control --reload-rules
    "$python" -m pip check
    bash "$HOME/h1_deployment/pc5.sh" check
    for library in "$HOME/sensor_py312_ws/install/livox_ros_driver2/lib/liblivox_ros_driver2.so" "$HOME/sensor_py312_ws/install/realsense2_camera/lib/librealsense2_camera.so"; do
        dependencies="$(ldd "$library")"
        [[ "$dependencies" != *'not found'* ]] || { printf '%s\n' "$dependencies" >&2; exit 1; }
    done
    source "$HOME/pose_tracker_ros2/install/local_setup.bash"
    export POSE_TRACKER_SAM2_COMPILED=0 POSE_TRACKER_CACHE="$HOME/.cache/pose-tracker-core" H1_SCENE_ROOT="$HOME/sim/newton_h1_2_scene"
    "$python" -c 'from pose_tracker_ros.meshes import load_mesh; m=load_mesh("outputs/object_meshes/paperbox_0a9170cf08593e5a.obj", 1.0); print("mesh:",len(m.vertices),len(m.faces))'
    "$python" "$HOME/sim/newton_h1_2_scene/realworld/deployment/pc5_container/check.py" --models
    echo '请填写 ~/h1_deployment/site.env 中的相机序列号与串口；重新登录以启用 dialout。'
fi
echo "$role 软件部署和离线检查通过；未启动驱动、身体控制或手部动作。"
