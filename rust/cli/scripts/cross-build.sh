#!/usr/bin/env bash
# Run from the monorepo root after cross-setup.sh. Paths are relative to ros_ws/.
set -euo pipefail

tools=${PENNAIR_CROSS_TOOLS_IMAGE:-ghcr.io/pennaerial/cross-tools:prod}
toolchain=image/cross/toolchain.cmake
repo=/root/monorepo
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

docker volume inspect pennair-sysroot pennair-build pennair-install >/dev/null \
    || die "Run cross-setup.sh first."

exec docker run --rm --pull=never --platform linux/amd64 \
    --name pennair-cross-tools \
    --mount type=volume,src=pennair-sysroot,dst=/sysroot,readonly \
    --mount "type=volume,src=pennair-build,dst=$ws/build" \
    --mount "type=volume,src=pennair-install,dst=$ws/install" \
    --mount "type=bind,src=$PWD/$toolchain,dst=$repo/$toolchain,readonly" \
    "${mounts[@]}" \
    --env "CCACHE_DIR=$ws/build/.ccache" \
    --workdir "$ws" \
    "$tools" colcon build \
        --executor parallel \
        --base-paths "$@" \
        --cmake-args \
            -DBUILD_TESTING=OFF \
            -DCMAKE_BUILD_TYPE=Release \
            -DCMAKE_TOOLCHAIN_FILE="$repo/$toolchain" \
            -DCMAKE_FIND_ROOT_PATH="$ws/install"
