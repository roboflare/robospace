# syntax=docker/dockerfile:1

# ----------------------------------------------------------------------------
# RoboSpace — Dockerfile
#
# Builds the Vue UI and the `robospace` binary, then ships a runtime image that
# can serve the page, run the ngspice deck, step MuJoCo, and boot the QEMU
# aarch64 Ubuntu guest.
#
# Meshes, PCB STEP files and the Ubuntu cloud image are *not* baked in: they
# are downloaded on demand into ~/.cache/robospace, which compose backs with a
# volume. The host still does not link ROS or ONNX.
#
# ---------------------------------------------------------------------------
# Build & run
# ---------------------------------------------------------------------------
# Two equivalent flows (compose keeps `image: roboflare/robospace`, so both
# share the same image name):
#
#   1) Manual build, then compose up (reuses the pre-built image):
#        docker build \
#          --network=host \
#          --build-arg BUILD_PROXY=http://127.0.0.1:7897 \
#          --build-arg CARGO_MIRROR=sparse+https://mirrors.ustc.edu.cn/crates.io-index/ \
#          -f Dockerfile -t roboflare/robospace .
#        docker compose up
#
#   2) One-shot compose build + run:
#        export BUILD_PROXY=http://127.0.0.1:7897   # optional; empty = direct
#        export CARGO_MIRROR=sparse+https://mirrors.ustc.edu.cn/crates.io-index/
#        docker compose up --build
#
# Build-time args (all optional, with defaults baked into the Dockerfile):
#   * BUILD_PROXY  HTTP(S) proxy for apt/cargo/git/npm during the build. Empty
#                 => a direct internet connection. Use `--network=host` (or the
#                 compose `build.network: host`) so the container's 127.0.0.1
#                 reaches the host-side proxy (e.g. Clash on 127.0.0.1:7897).
#   * CARGO_MIRROR  Sparse crates.io index mirror, baked into the builder's
#                 cargo config as a `[source.crates-io] replace-with`. Empty
#                 (default) keeps index.crates.io. Set it where cargo's *bulk*
#                 sparse-index fetch stalls on "Updating crates.io index".
#                 Example:
#                   --build-arg CARGO_MIRROR=sparse+https://mirrors.ustc.edu.cn/crates.io-index/
#                 Also usable: sparse+https://rsproxy.cn/index/ ,
#                 sparse+https://mirrors.aliyun.com/crates.io-index/ .
#   * APT_MIRROR  apt archive mirror *host* (default mirrors.aliyun.com). Swap
#                 for mirrors.tuna.tsinghua.edu.cn / mirrors.ustc.edu.cn, etc.
#   * NPM_REGISTRY  npm registry for the web build (default
#                 https://registry.npmmirror.com). Empty = registry.npmjs.org.
# ---------------------------------------------------------------------------


# ---- Web UI ----
FROM node:22-bookworm-slim AS web

ARG APT_MIRROR=mirrors.aliyun.com
RUN if [ -n "${APT_MIRROR}" ]; then \
        sed -i "s|deb.debian.org|${APT_MIRROR}|g" /etc/apt/sources.list.d/debian.sources 2>/dev/null \
        || sed -i "s|deb.debian.org|${APT_MIRROR}|g" /etc/apt/sources.list; \
    fi

ARG BUILD_PROXY=
ENV HTTP_PROXY=${BUILD_PROXY} \
    HTTPS_PROXY=${BUILD_PROXY} \
    http_proxy=${BUILD_PROXY} \
    https_proxy=${BUILD_PROXY}

ARG NPM_REGISTRY=https://registry.npmmirror.com

WORKDIR /src/web

COPY web/package.json web/package-lock.json ./
RUN if [ -n "${NPM_REGISTRY}" ]; then \
        npm config set registry "${NPM_REGISTRY}"; \
    fi \
    && npm ci

COPY web/ ./
RUN npm run build


# ---- Build stage ----
FROM rust:1-bookworm AS builder

ARG BUILD_PROXY=

ARG APT_MIRROR=mirrors.aliyun.com
RUN if [ -n "${APT_MIRROR}" ]; then \
        sed -i "s|deb.debian.org|${APT_MIRROR}|g" /etc/apt/sources.list.d/debian.sources 2>/dev/null \
        || sed -i "s|deb.debian.org|${APT_MIRROR}|g" /etc/apt/sources.list; \
    fi

ENV HTTP_PROXY=${BUILD_PROXY} \
    HTTPS_PROXY=${BUILD_PROXY} \
    http_proxy=${BUILD_PROXY} \
    https_proxy=${BUILD_PROXY}

RUN if [ -n "${BUILD_PROXY}" ]; then \
        printf 'Acquire::http::Proxy "%s";\nAcquire::https::Proxy "%s";\n' \
            "${BUILD_PROXY}" "${BUILD_PROXY}" > /etc/apt/apt.conf.d/95proxy; \
    fi

# mujoco-rs downloads a prebuilt static MuJoCo archive; ureq uses rustls.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        pkg-config \
        ca-certificates \
        git \
        build-essential \
    && rm -rf /var/lib/apt/lists/*

RUN if [ -n "${BUILD_PROXY}" ]; then \
        git config --global http.proxy "${BUILD_PROXY}" \
        && git config --global https.proxy "${BUILD_PROXY}"; \
    fi

RUN if [ -n "${BUILD_PROXY}" ]; then \
        mkdir -p /usr/local/cargo \
        && printf '[http]\nproxy = "%s"\n[https]\nproxy = "%s"\n' \
            "${BUILD_PROXY}" "${BUILD_PROXY}" > /usr/local/cargo/config.toml; \
    fi

ARG CARGO_MIRROR=
RUN if [ -n "${CARGO_MIRROR}" ]; then \
        mkdir -p /usr/local/cargo \
        && printf '\n[source.crates-io]\nreplace-with = "mirror"\n\n[source.mirror]\nregistry = "%s"\n\n[net]\nretry = 5\n' \
            "${CARGO_MIRROR}" >> /usr/local/cargo/config.toml; \
    fi

WORKDIR /src

# Cargo loads every workspace member manifest, including the Tauri desktop
# crate, even though this image only builds `robospace`.
COPY Cargo.toml Cargo.lock ./
COPY crates ./crates
# `guest.rs` embeds the cloud-init scripts with `include_str!` at compile time.
COPY configs ./configs

RUN cargo build -p robospace --release --locked \
    && cp target/release/robospace /usr/local/bin/robospace


# ---- Runtime stage ----
FROM debian:bookworm-slim

ARG APT_MIRROR=mirrors.aliyun.com
RUN if [ -n "${APT_MIRROR}" ]; then \
        sed -i "s|deb.debian.org|${APT_MIRROR}|g" /etc/apt/sources.list.d/debian.sources 2>/dev/null \
        || sed -i "s|deb.debian.org|${APT_MIRROR}|g" /etc/apt/sources.list; \
    fi

ARG BUILD_PROXY=
RUN if [ -n "${BUILD_PROXY}" ]; then \
        printf 'Acquire::http::Proxy "%s";\nAcquire::https::Proxy "%s";\n' \
            "${BUILD_PROXY}" "${BUILD_PROXY}" > /etc/apt/apt.conf.d/95proxy; \
    fi

# libngspice0 is dlopened at runtime. qemu-system-arm provides
# qemu-system-aarch64; qemu-utils provides qemu-img, which grows the guest
# disk; qemu-efi-aarch64 is the AAVMF firmware; cloud-image-utils provides
# cloud-localds. curl is for the health check.
RUN apt-get update \
    && apt-get install -y --no-install-recommends \
        ca-certificates \
        curl \
        libngspice0 \
        qemu-system-arm \
        qemu-utils \
        qemu-efi-aarch64 \
        cloud-image-utils \
        openssh-client \
    && rm -rf /var/lib/apt/lists/*

RUN useradd --create-home --uid 10001 --home-dir /home/robospace \
        --shell /usr/sbin/nologin robospace \
    && mkdir -p /home/robospace/.cache/robospace /app \
    && chown -R robospace:robospace /home/robospace /app

WORKDIR /app

COPY --from=builder /usr/local/bin/robospace /usr/local/bin/robospace
COPY --from=web /src/web/dist ./web/dist
COPY configs ./configs

RUN chown -R robospace:robospace /app

ENV HOME=/home/robospace \
    RUST_LOG=info

USER robospace

EXPOSE 8770 2222

# `/api/health` is unauthenticated and reports plant / ngspice / guest status.
HEALTHCHECK --interval=30s --timeout=5s --start-period=20s --retries=3 \
    CMD curl -fsS http://127.0.0.1:8770/api/health || exit 1

# CLI `serve` stays on 127.0.0.1 by default; the container publishes the port,
# so it has to listen on every interface.
ENTRYPOINT ["robospace"]
CMD ["serve", "--host", "0.0.0.0", "--port", "8770", "--config", "/app/configs/default.yaml", "--web-dir", "/app/web/dist"]
