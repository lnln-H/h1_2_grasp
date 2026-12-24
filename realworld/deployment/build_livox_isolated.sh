#!/usr/bin/env bash
# PC5: keep SDK2's bundled spdlog/fmt private when ROS loads a different ABI.
set -euo pipefail
dest="${1:-$HOME/h1_deployment/livox_sdk}"
lib=/usr/local/lib/liblivox_lidar_sdk
mkdir -p "$dest"
{
    echo '{ global:'
    nm -D --defined-only "${lib}_shared.so" | awk '$2 == "T" && $3 ~ /^[A-Za-z]/ {print $3 ";"}'
    echo 'local: *; };'
} > "$dest/sdk.map"
/usr/bin/g++ -shared -Wl,-Bsymbolic,--version-script="$dest/sdk.map" \
    -Wl,-soname,liblivox_lidar_sdk_shared.so -o "$dest/liblivox_lidar_sdk_shared.so.new" \
    -Wl,--whole-archive "${lib}_static.a" -Wl,--no-whole-archive -lpthread -ldl
mv "$dest/liblivox_lidar_sdk_shared.so.new" "$dest/liblivox_lidar_sdk_shared.so"
