#!/usr/bin/env bash
#
# Wrap an already built `robospace` binary into the packages cargo-dist does
# not produce: a .deb and an .AppImage on Linux, a .dmg on macOS.
#
# cargo-dist 0.34 builds the archives, the .msi and the shell/powershell
# installers; it has no support for deb, AppImage or dmg. The release workflow
# calls this script after the archives are published, and it can be run by hand
# against `target/release/robospace`.
#
#   scripts/package.sh                       # release binary, workspace version
#   scripts/package.sh --binary target/debug/robospace --version 0.1.0-dev
#
# The packages are named after the host architecture (x86_64 or aarch64) so a
# release can carry one of each without the second upload clobbering the first.
#
# AppImage and dmg want an icon; without one a plain placeholder is generated so
# the pipeline still produces a working package. Drop a real 256x256 PNG at
# assets/robospace.png (or pass --icon) to replace it.

set -euo pipefail

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
binary=$root/target/release/robospace
out=$root/target/packages
icon=$root/assets/robospace.png
version=$(awk '/^\[workspace\.package\]/{seen=1;next} /^\[/{seen=0} seen && /^version *=/{gsub(/[",]/,"");print $3;exit}' "$root/Cargo.toml")

while [ $# -gt 0 ]; do
    case "$1" in
        --binary) binary=$2; shift 2 ;;
        --out) out=$2; shift 2 ;;
        --icon) icon=$2; shift 2 ;;
        --version) version=$2; shift 2 ;;
        -h|--help) sed -n '3,19p' "$0"; exit 0 ;;
        *) echo "unknown argument: $1" >&2; exit 2 ;;
    esac
done

[ -n "$version" ] || { echo "cannot read the workspace version from Cargo.toml" >&2; exit 1; }
[ -x "$binary" ] || {
    echo "missing binary: $binary" >&2
    echo "build it first: pnpm -C web build && cargo build --release --features gui,mujoco,policy,ros" >&2
    exit 1
}
mkdir -p "$out"

# The three formats spell architectures differently (`dpkg-deb` derives
# amd64/arm64 itself); AppImage and dmg get the target-triple spelling so a
# release can hold both an x86_64 and an aarch64 package with distinct names.
host_arch() {
    case "$(uname -m)" in
        aarch64|arm64) echo aarch64 ;;
        *) echo x86_64 ;;
    esac
}

# A 256x256 PNG of the palette's dark background and amber ring. appimagetool
# and the .app bundle both refuse to build without one.
ensure_icon() {
    [ -f "$icon" ] && return 0
    mkdir -p "$(dirname "$icon")"
    python3 - "$icon" <<'PY'
import struct, sys, zlib

size = 256
rows = []
for y in range(size):
    row = bytearray()
    for x in range(size):
        dx, dy = x - 128, y - 128
        r = (dx * dx + dy * dy) ** 0.5
        if 96 <= r <= 112:
            row += bytes((230, 160, 60, 255))
        elif r < 96:
            row += bytes((26, 30, 38, 255))
        else:
            row += bytes((16, 18, 24, 255))
    rows.append(b"\x00" + bytes(row))

def chunk(kind, body):
    return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))

png = b"\x89PNG\r\n\x1a\n"
png += chunk(b"IHDR", struct.pack(">IIBBBBB", size, size, 8, 6, 0, 0, 0))
png += chunk(b"IDAT", zlib.compress(b"".join(rows), 9))
png += chunk(b"IEND", b"")
open(sys.argv[1], "wb").write(png)
PY
    echo "note: generated a placeholder icon at $icon; replace it with the real artwork"
}

build_deb() {
    local arch dir
    arch=$(dpkg --print-architecture)
    dir=$out/robospace_${version}_${arch}
    rm -rf "$dir"
    install -Dm755 "$binary" "$dir/usr/bin/robospace"
    install -Dm644 "$root/packaging/robospace.desktop" "$dir/usr/share/applications/robospace.desktop"
    mkdir -p "$dir/DEBIAN"
    cat > "$dir/DEBIAN/control" <<EOF
Package: robospace
Version: $version
Architecture: $arch
Maintainer: roboflare <roboflare@users.noreply.github.com>
Section: science
Priority: optional
Depends: libc6 (>= 2.35)
Recommends: libvulkan1
Description: Hardware-in-the-loop simulator for the RoboParty RPO robot
 MuJoCo physics, ONNX policy inference, a web UI and an optional ROS 2
 bridge. Assets are not bundled: run \`robospace assets fetch rpo\` once.
EOF
    dpkg-deb --root-owner-group --build "$dir" "$out/robospace_${version}_${arch}.deb"
    rm -rf "$dir"
}

build_appimage() {
    if ! command -v appimagetool >/dev/null 2>&1; then
        echo "skipped AppImage: appimagetool is not on PATH" >&2
        return 0
    fi
    ensure_icon
    local arch appdir=$out/robospace.AppDir
    arch=$(host_arch)
    rm -rf "$appdir"
    install -Dm755 "$binary" "$appdir/usr/bin/robospace"
    install -Dm644 "$icon" "$appdir/robospace.png"
    install -Dm644 "$root/packaging/robospace.desktop" "$appdir/robospace.desktop"
    cat > "$appdir/AppRun" <<'EOF'
#!/bin/sh
exec "$(dirname "$0")/usr/bin/robospace" "$@"
EOF
    chmod +x "$appdir/AppRun"
    # appimagetool is itself an AppImage, which needs FUSE; extracting first
    # works on runners and containers that do not have it.
    ARCH=$arch APPIMAGE_EXTRACT_AND_RUN=1 \
        appimagetool "$appdir" "$out/robospace-${version}-${arch}.AppImage"
    rm -rf "$appdir"
}

build_dmg() {
    ensure_icon
    local arch stage=$out/dmg-stage app=$out/dmg-stage/robospace.app
    arch=$(host_arch)
    rm -rf "$stage"
    mkdir -p "$app/Contents/MacOS" "$app/Contents/Resources"
    install -m755 "$binary" "$app/Contents/MacOS/robospace"
    cp "$icon" "$app/Contents/Resources/robospace.png"
    cat > "$app/Contents/Info.plist" <<EOF
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
    <key>CFBundleName</key><string>robospace</string>
    <key>CFBundleDisplayName</key><string>robospace</string>
    <key>CFBundleIdentifier</key><string>ai.roboflare.robospace</string>
    <key>CFBundleExecutable</key><string>robospace</string>
    <key>CFBundleIconFile</key><string>robospace.png</string>
    <key>CFBundlePackageType</key><string>APPL</string>
    <key>CFBundleShortVersionString</key><string>$version</string>
    <key>LSMinimumSystemVersion</key><string>11.0</string>
    <key>NSHighResolutionCapable</key><true/>
</dict>
</plist>
EOF
    ln -s /Applications "$stage/Applications"
    rm -f "$out/robospace-${version}-${arch}.dmg"
    hdiutil create -quiet -volname robospace -srcfolder "$stage" -ov -format UDZO \
        "$out/robospace-${version}-${arch}.dmg"
    rm -rf "$stage"
}

case "$(uname -s)" in
    Linux) build_deb; build_appimage ;;
    Darwin) build_dmg ;;
    *)
        echo "no packaging rules for $(uname -s): the Windows desktop package is" >&2
        echo "the .msi cargo-dist already publishes" >&2
        exit 1
        ;;
esac

echo "packages in $out:"
ls -1 "$out"
