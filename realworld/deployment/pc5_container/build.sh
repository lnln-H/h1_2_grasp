#!/usr/bin/env bash
set -euo pipefail
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
if [[ "${1:-}" == --help ]]; then
    echo '用法: sudo bash build.sh /绝对路径/构建上下文 [镜像标签]'
    exit 0
fi
[[ $# -ge 1 && $# -le 2 ]] || { echo '需要指定 prepare_context.sh 生成的目录。' >&2; exit 2; }
[[ "$(uname -m)" == aarch64 ]] || { echo '请在 ARM64 Jetson 构建。' >&2; exit 1; }
grep -Eq '^# R35 .*REVISION: 3\.1([,[:space:]]|$)' /etc/nv_tegra_release || { echo '需要 L4T R35.3.1。' >&2; exit 1; }
context="$(cd "$1" && pwd)"
image="${2:-h1-pc5-tracker:l4t-r35.3.1-torch2.5.1-cu122-v1}"
cd "$context"
sha256sum -c SHA256SUMS
docker info >/dev/null
docker build --platform linux/arm64 --tag "$image" .
docker image inspect "$image" --format '{{.Id}} {{.Architecture}}' | tee image-id.txt
echo "镜像已构建，尚需 GPU 与模型验收: sudo bash $here/run.sh check --models"
