#!/usr/bin/env bash
# 在新 PC5 的解压目录执行；不启动驱动，不覆盖现有安装。
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
bundle="$(cd "$here/.." && pwd)"
if [[ "${1:-}" == --help ]]; then
    echo '用法: bash scripts/install_pc5.sh（在新 PC5，以 unitree 用户运行）'
    exit 0
fi
[[ "$(uname -m)" == aarch64 ]] || { echo '此包仅用于 ARM64 PC5。' >&2; exit 1; }
source /etc/os-release
[[ "$ID" == ubuntu && "$VERSION_ID" == 20.04 ]] || { echo '仅验证了 Ubuntu 20.04；当前系统不匹配，停止安装。' >&2; exit 1; }
[[ "$(id -un)" == unitree && "$HOME" == /home/unitree ]] || { echo '请用 unitree 用户，HOME=/home/unitree。' >&2; exit 1; }
cd "$bundle"
sha256sum -c SHA256SUMS
targets=(miniforge3 dfx_inspire_service sensor_native livox_ws unitree_msgs_ws h1_driver_syslibs h1_deployment)
for target in "${targets[@]}"; do
    [[ ! -e "/home/unitree/$target" && ! -L "/home/unitree/$target" ]] || { echo "已有 /home/unitree/$target；停止，先人工核对，不覆盖。" >&2; exit 1; }
done
available="$(df -Pk /home/unitree | awk 'END {print $4}')"
(( available >= 6500000 )) || { echo '请预留至少 6.5 GB 解压空间（不含压缩包）。' >&2; exit 1; }
stage="$(mktemp -d /home/unitree/h1-offline-install.XXXXXX)"
echo "解压至 $stage；失败时保留该目录便于排查。"
tar -xzf payload/pc5-aarch64-ubuntu20.04.tar.gz -C "$stage" --no-same-owner
mkdir -p "$stage/h1_driver_syslibs"
cp -a "$stage/usr/lib/aarch64-linux-gnu/"libspdlog.so* "$stage/h1_driver_syslibs/"
for target in miniforge3 dfx_inspire_service sensor_native livox_ws unitree_msgs_ws; do
    mv "$stage/$target" "/home/unitree/$target"
done
mv "$stage/h1_driver_syslibs" /home/unitree/h1_driver_syslibs
mkdir /home/unitree/h1_deployment
cp -a "$here/." /home/unitree/h1_deployment/
echo "驱动与 Conda 安装完成。原始说明、USB 规则保存在 $stage。"
echo '填写 /home/unitree/h1_deployment/site.env，再执行 bash /home/unitree/h1_deployment/pc5.sh check。'
echo '未修改系统服务、网络、固件或自动启动项；USB/串口权限步骤见 README。'
