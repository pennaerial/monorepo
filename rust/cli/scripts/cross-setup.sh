#!/usr/bin/env bash
# Prepare the Docker images and persistent volumes for ARM64 cross-compilation.
set -euo pipefail

tools=${PENNAIR_CROSS_TOOLS_IMAGE:-ghcr.io/pennaerial/cross-tools:prod}
sysroot=${PENNAIR_SYSROOT_IMAGE:-ghcr.io/pennaerial/sysroot:prod}

die() {
    printf '%s\n' "$*" >&2
    exit 1
}

ensure_image() {
    local image=$1 platform=$2 actual
    if ! docker image inspect "$image" >/dev/null 2>&1; then
        docker pull --platform "$platform" "$image"
    fi
    actual=$(docker image inspect --format '{{.Os}}/{{.Architecture}}' "$image")
    [[ "$actual" == "$platform" ]] || die "$image is $actual, expected $platform."
}

command -v docker >/dev/null || die "Docker is not installed."
docker info >/dev/null || die "Cannot access the Docker daemon."

ensure_image "$tools" linux/amd64
ensure_image "$sysroot" linux/arm64

for volume in pennair-sysroot pennair-build pennair-install; do
    docker volume create "$volume" >/dev/null
done

# Copy the ARM64 filesystem using native tools, without running ARM64 binaries.
docker run --rm --platform linux/amd64 \
    --mount "type=image,src=$sysroot,dst=/seed,readonly" \
    --mount type=volume,src=pennair-sysroot,dst=/sysroot \
    "$tools" bash -euc '
        command -v colcon >/dev/null
        command -v aarch64-linux-gnu-g++ >/dev/null

        if [[ -z "$(ls -A /sysroot)" ]]; then
            echo "Populating pennair-sysroot..."
            mkdir /sysroot/.pennair-copying
            cp -a /seed/. /sysroot/
            rmdir /sysroot/.pennair-copying
        else
            echo "Reusing existing pennair-sysroot."
        fi

        if [[ -e /sysroot/.pennair-copying || ! -x /sysroot/usr/local/bin/pennair ||
              ! -f /sysroot/opt/ros/jazzy/setup.bash ]]; then
            echo "The pennair-sysroot volume is incomplete." >&2
            exit 1
        fi
    '

# TODO: Check the extracted sysroot against the checkout's monorepo.toml with pennair deps check --prod.
echo "Cross-compilation environment ready."
