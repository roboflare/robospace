# syntax=docker/dockerfile:1
#
# Headless `robospace serve` image: the Vue SPA is built first, then the binary
# embeds it through rust-embed, and the runtime stage carries nothing but the
# binary, CA certificates and curl (for the health check).
#
# The pinned asset bundle (URDF/MJCF/ONNX) is *not* baked into the image: it is
# downloaded and hash-verified on first start into /data/assets, which the
# compose file backs with a volume. That keeps the image small and keeps the
# GPL-3.0 / CERN-OHL-W-2.0 assets out of the redistributable artifact.
#
# The build itself needs network access to crates.io, the npm registry and the
# MuJoCo static archive on GitHub.

ARG RUST_VERSION=1.100
ARG NODE_VERSION=20

# ---------------------------------------------------------------- web bundle
FROM node:${NODE_VERSION}-bookworm-slim AS web

ENV PNPM_HOME=/pnpm
ENV PATH=${PNPM_HOME}:${PATH}

RUN corepack enable && corepack prepare pnpm@10 --activate

WORKDIR /src/web

# Dependencies first, so a source edit does not re-resolve the lockfile.
COPY web/package.json web/pnpm-lock.yaml ./
RUN --mount=type=cache,target=/root/.local/share/pnpm/store \
    pnpm install --frozen-lockfile

COPY web/ ./
RUN pnpm build

# -------------------------------------------------------------------- binary
FROM rust:${RUST_VERSION}-bookworm AS builder

# mujoco-rs downloads a prebuilt static MuJoCo archive and links it against
# libstdc++; aws-lc-sys (through rustls) builds with cmake and perl.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        perl \
        pkg-config \
    && rm -rf /var/lib/apt/lists/*

# The features the server actually needs. `gui` is deliberately absent: egui +
# wgpu would drag in a display stack for an entry point that has no window.
ARG CARGO_FEATURES=mujoco,policy,ros

WORKDIR /src

COPY Cargo.toml Cargo.lock ./
COPY crates ./crates
# rust-embed reads this at compile time, so it has to exist before `cargo build`.
COPY --from=web /src/web/dist ./web/dist

RUN --mount=type=cache,target=/usr/local/cargo/registry \
    --mount=type=cache,target=/src/target \
    cargo build --release --locked -p robospace \
        --no-default-features --features "${CARGO_FEATURES}" \
    && install -m 0755 target/release/robospace /usr/local/bin/robospace

# ------------------------------------------------------------------- runtime
FROM debian:bookworm-slim AS runtime

# ca-certificates for the asset download, curl for the health check. The static
# MuJoCo build leaves only libc/libm/libgcc_s behind, all of which the base
# image already provides.
RUN apt-get update \
    && apt-get install -y --no-install-recommends ca-certificates curl \
    && rm -rf /var/lib/apt/lists/* \
    && useradd --system --uid 10001 --create-home --home-dir /home/robospace \
        --shell /usr/sbin/nologin robospace \
    && install -d -o robospace -g robospace /data/assets \
    && chown robospace:robospace /data

COPY --from=builder /usr/local/bin/robospace /usr/local/bin/robospace

# Fetches the asset bundle when missing, then replaces itself with the server so
# that `docker stop` delivers SIGTERM straight to the process.
RUN cat > /usr/local/bin/robospace-entrypoint <<'SCRIPT'
#!/usr/bin/env bash
set -euo pipefail

assets_root=${ROBOSPACE_ASSETS_DIR:-/data/assets}
host=${ROBOSPACE_HOST:-0.0.0.0}
port=${ROBOSPACE_PORT:-8770}
token=${ROBOSPACE_TOKEN:-}

mkdir -p "$assets_root"

# `POST /api/command` drives the robot, so the server itself refuses a
# non-loopback listener without a token; fail before the engine comes up.
if [ -z "$token" ] && [ "$host" != "127.0.0.1" ] && [ "$host" != "localhost" ]; then
    cat >&2 <<'MSG'
robospace: ROBOSPACE_TOKEN is empty and the server would listen on 0.0.0.0.
robospace: the API drives the robot, so a non-loopback listener needs a token.
robospace: set one, for example
robospace:   ROBOSPACE_TOKEN=$(openssl rand -hex 16) docker compose up -d
MSG
    exit 2
fi

if [ "${ROBOSPACE_FETCH_ASSETS:-1}" != "0" ]; then
    echo "robospace: verifying the asset bundle in $assets_root"
    # Idempotent: files whose hash already matches the manifest are skipped.
    if ! robospace assets fetch rpo; then
        # `serve` cannot start without the description bundle, so this is fatal
        # for the container; say why instead of letting the restart loop hide it.
        echo "robospace: asset download failed; the description bundle is required, so serve will exit" >&2
    fi
fi

args=(serve --host "$host" --port "$port")
if [ -n "$token" ]; then
    args+=(--token "$token")
fi

# The endpoint has no CLI flag, only `ros.endpoint` in robospace.yaml. A
# dedicated file keeps a user-supplied /data/robospace.yaml from being clobbered.
if [ -n "${ROBOSPACE_ROS_ENDPOINT:-}" ]; then
    printf 'ros:\n  enabled: true\n  endpoint: "%s"\n' "$ROBOSPACE_ROS_ENDPOINT" \
        > /data/ros-endpoint.yaml
    args+=(--config /data/ros-endpoint.yaml)
elif [ "${ROBOSPACE_ROS:-0}" != "1" ]; then
    # robospace.yaml defaults `ros.enabled` to true, which would retry the
    # default router every two seconds in a container that has no bridge.
    args+=(--no-ros)
fi

exec robospace "${args[@]}" "$@"
SCRIPT
RUN chmod 0755 /usr/local/bin/robospace-entrypoint

ENV ROBOSPACE_ASSETS_DIR=/data/assets \
    ROBOSPACE_HOST=0.0.0.0 \
    ROBOSPACE_PORT=8770

# /data holds the asset cache and an optional robospace.yaml, so a plain
# `docker run -v robospace-data:/data` behaves like the compose setup.
WORKDIR /data
VOLUME ["/data"]

USER robospace

EXPOSE 8770

HEALTHCHECK --interval=30s --timeout=5s --start-period=180s --retries=3 \
    CMD curl -fsS -H "Authorization: Bearer ${ROBOSPACE_TOKEN}" \
        "http://127.0.0.1:${ROBOSPACE_PORT}/api/health" >/dev/null || exit 1

ENTRYPOINT ["/usr/local/bin/robospace-entrypoint"]
