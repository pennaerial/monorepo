FROM ubuntu:24.04

# Build on the ARM64 runner after compiling the PennAir CLI.
RUN test "$(dpkg --print-architecture)" = arm64 \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates curl gpg python3 sudo \
    && rm -rf /var/lib/apt/lists/*

COPY --chmod=0755 rust/target/release/pennair /usr/local/bin/pennair
COPY monorepo.toml /opt/pennair/monorepo.toml

RUN --mount=type=tmpfs,target=/tmp \
    DEBIAN_FRONTEND=noninteractive PIP_NO_CACHE_DIR=1 \
    pennair --manifest /opt/pennair/monorepo.toml deps sync --prod \
    && apt-get clean && rm -rf /var/lib/apt/lists/*
