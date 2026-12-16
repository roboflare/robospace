#!/bin/sh
# Build the Vue app. Tauri runs this hook from different working directories,
# so the web package is found from this script's own location.
set -eu
here=$(CDPATH= cd -- "$(dirname "$0")" && pwd)
web=$(CDPATH= cd -- "$here/../../web" && pwd)
npm --prefix "$web" run build
