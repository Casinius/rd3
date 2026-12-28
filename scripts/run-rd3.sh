#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
app="$project_root/build/app/rd3-rbfx-app"
asset_spec="${RD3_ASSETS:-$project_root/packs/rd3}"
render_root="${RD3_RENDER_ASSETS:-$project_root/assets/rd3/decompiled}"
rbfx_data="${RBFX_CORE_DATA:-$project_root/build/rbfx/install/bin}"

if [[ ! -x "$app" ]]; then
    echo "Application not built: $app" >&2
    echo "Build it first with: xmake -r rbfx-configure && xmake -r -j2 rbfx-build && xmake -r rbfx-install && xmake -r rbfx-app-configure && xmake -r -j2 rbfx-app" >&2
    exit 1
fi
# RD3_ASSETS may be one pack/legacy root or an ordered list of pack layers.
# The native app uses ':' on Unix and ';' on Windows; accept both in this
# Unix launcher so either documented list form reaches the path checks.
IFS=';:' read -r -a asset_parts <<< "$asset_spec"
asset_roots=()
for asset_part in "${asset_parts[@]}"; do
    [[ -z "$asset_part" ]] && continue
    if [[ ! -d "$asset_part" ]]; then
        echo "Simulation asset root does not exist: $asset_part" >&2
        exit 1
    fi
    asset_abs="$(cd -- "$asset_part" && pwd -P)"
    if [[ ! -f "$asset_abs/pack.toml" && ! -f "$asset_abs/manifest.json" ]]; then
        echo "Simulation asset pack or legacy baked directory not found under: $asset_abs" >&2
        echo "Generate the default pack with: cargo run --release -p rd3-vehicle-data --bin rd3_pack_export -- --assets $project_root/assets/rd3/baked --out $project_root/packs/rd3" >&2
        echo "Or run $project_root/scripts/link-assets.sh /path/to/rd3 and set RD3_ASSETS to the legacy baked/ directory." >&2
        exit 1
    fi
    asset_roots+=("$asset_abs")
done
if [[ ${#asset_roots[@]} -eq 0 ]]; then
    echo "RD3_ASSETS did not contain any asset roots: $asset_spec" >&2
    exit 1
fi
if [[ ${#asset_roots[@]} -gt 1 ]]; then
    for asset_abs in "${asset_roots[@]}"; do
        if [[ ! -f "$asset_abs/pack.toml" ]]; then
            echo "Layered RD3_ASSETS entries must all be asset packs (pack.toml); legacy baked trees cannot be mixed: $asset_abs" >&2
            exit 1
        fi
    done
fi
asset_root="$(IFS=':'; echo "${asset_roots[*]}")"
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

# Asset list entries were normalized while still in the caller's directory.
# Normalize the remaining overrides before changing to the checkout root.
render_root="$(cd -- "$render_root" && pwd -P)"
rbfx_data="$(cd -- "$rbfx_data" && pwd -P)"

export RD3_ASSETS="$asset_root"
export RD3_RENDER_ASSETS="$render_root"
export RBFX_CORE_DATA="$rbfx_data"
cd "$project_root"
exec "$app" "$@"
