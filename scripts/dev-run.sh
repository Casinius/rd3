#!/usr/bin/env bash
set -euo pipefail

# One-click build & run: links assets if needed, builds everything, then
# launches the app. Underlying cmake/cargo builds stay incremental.
# Usage: scripts/dev-run.sh [app args...]

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
cd "$project_root"

# First-time asset links from the sibling rd3 checkout (or RD3_SOURCE_ROOT).
if [[ ! -f assets/rd3/baked/manifest.json || ! -f assets/rd3/decompiled/manifest.json ]]; then
    scripts/link-assets.sh "${RD3_SOURCE_ROOT:-"$(dirname -- "$project_root")/rd3"}"
fi

# Build the converted simulation pack once if it is not checked out yet.
if [[ -z "${RD3_ASSETS:-}" && ! -f packs/rd3/pack.toml && -f assets/rd3/baked/manifest.json ]]; then
    cargo run --release -p rd3-vehicle-data --bin rd3_pack_export -- \
        --assets assets/rd3/baked --out packs/rd3
fi

xmake -r rbfx-configure
xmake -r -j2 rbfx-build
xmake -r rbfx-install
xmake -r rbfx-app-configure
xmake -r -j2 rbfx-app

exec scripts/run-rd3.sh "$@"
