#!/usr/bin/env bash
# Run from the monorepo root. Paths are relative to ros_ws/.
set -euo pipefail

toolchain=image/cross/toolchain.cmake
# Colcon embeds the Pi's absolute workspace path in install/setup.sh.
repo=/home/penn/monorepo
ws=$repo/ros_ws

die() {
    printf '%s\n' "$*" >&2
    exit 1
}

(( $# > 0 )) || die "Usage: cross-build.sh src/path [src/path ...]"
[[ -f "$toolchain" ]] || die "Run cross-build.sh from the monorepo root."

mounts=()
for path in "$@"; do
    [[ "$path" == src/* && "/$path/" != */../* ]] || die "Invalid workspace path: $path"
    [[ -d "ros_ws/$path" ]] || die "Missing directory: ros_ws/$path"
    mounts+=(--mount "type=bind,src=$PWD/ros_ws/$path,dst=$ws/$path,readonly")
done

# Refresh production images and use the same tools and sysroot checked by setup.
source "$(dirname "${BASH_SOURCE[0]}")/cross-setup.sh"

exec docker run --rm --pull=never --platform linux/amd64 \
    --name pennair-cross-tools \
    --mount "type=image,src=$sysroot,dst=/sysroot,readonly" \
    --mount "type=volume,src=pennair-build,dst=$ws/build" \
    --mount "type=volume,src=pennair-install,dst=$ws/install" \
    --mount "type=bind,src=$PWD/$toolchain,dst=$repo/$toolchain,readonly" \
    "${mounts[@]}" \
    --env "PENNAIR_MONOREPO_PATH=$repo" \
    --env "PENNAIR_ROS_WS_PATH=$ws" \
    --env "CCACHE_DIR=$ws/build/.ccache" \
    --workdir "$ws" \
    "$tools" bash -ec '
        colcon build "$@"

        # Rewrite build-time ROS prefixes for the target filesystem.
        find install -type f \
            \( -path "install/setup.*" -o -path "*/parent_prefix_path/*" \) \
            -exec sed -i "s|/sysroot/opt/ros/|/opt/ros/|g" {} +
    ' cross-build \
        --executor parallel \
        --base-paths "$@" \
        --cmake-args \
            -DBUILD_TESTING=OFF \
            -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_TOOLCHAIN_FILE="$repo/$toolchain" \
            -DCMAKE_FIND_ROOT_PATH="$ws/install"
