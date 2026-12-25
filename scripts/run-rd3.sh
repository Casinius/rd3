#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
app="$project_root/build/app/rd3-rbfx-app"
asset_root="${RD3_ASSETS:-$project_root/assets/rd3/baked}"
render_root="${RD3_RENDER_ASSETS:-$project_root/assets/rd3/decompiled}"
rbfx_data="${RBFX_CORE_DATA:-$project_root/build/rbfx/install/bin}"

if [[ ! -x "$app" ]]; then
    echo "Application not built: $app" >&2
    echo "Build it first with: xmake -r rbfx-configure && xmake -r -j2 rbfx-build && xmake -r rbfx-install && xmake -r rbfx-app-configure && xmake -r -j2 rbfx-app" >&2
    exit 1
fi
if [[ ! -f "$asset_root/manifest.json" ]]; then
    echo "Rust simulation assets not found under: $asset_root" >&2
    echo "Run: $project_root/scripts/link-assets.sh /path/to/rd3" >&2
    echo "Or set RD3_ASSETS to the original baked/ directory (a sibling decompiled/ tree or RD3_RENDER_ASSETS is also required)." >&2
    exit 1
fi
if [[ ! -f "$render_root/manifest.json" ]]; then
    echo "Rendering assets not found under: $render_root" >&2
    echo "Run: $project_root/scripts/link-assets.sh /path/to/rd3" >&2
    echo "Or set RD3_RENDER_ASSETS to the original decompiled/ directory." >&2
    exit 1
fi
if [[ ! -f "$rbfx_data/Data/UI/DefaultStyle.xml" ]]; then
    echo "rbfx runtime data not found under: $rbfx_data" >&2
    echo "Build and install the rbfx SDK first, or set RBFX_CORE_DATA to its bin/ directory." >&2
    exit 1
fi

# Normalize overrides before changing to the checkout root so relative paths
# supplied by the caller keep their original meaning.
asset_root="$(cd -- "$asset_root" && pwd -P)"
render_root="$(cd -- "$render_root" && pwd -P)"
rbfx_data="$(cd -- "$rbfx_data" && pwd -P)"

export RD3_ASSETS="$asset_root"
export RD3_RENDER_ASSETS="$render_root"
export RBFX_CORE_DATA="$rbfx_data"
cd "$project_root"
exec "$app" "$@"
