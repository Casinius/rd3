#!/usr/bin/env bash
set -euo pipefail

project_root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
source_arg="${1:-${RD3_SOURCE_ROOT:-}}"
if [[ -z "$source_arg" ]]; then
    sibling="$(dirname -- "$project_root")/rd3"
    if [[ -d "$sibling" ]]; then
        source_arg="$sibling"
    else
        echo "Usage: $0 /path/to/rd3" >&2
        echo "Or set RD3_SOURCE_ROOT to the original RD3 checkout." >&2
        exit 2
    fi
fi
if [[ ! -d "$source_arg" ]]; then
    echo "RD3 source directory does not exist: $source_arg" >&2
    exit 2
fi
source_root="$(cd -- "$source_arg" && pwd -P)"
baked="$source_root/baked"
decompiled="$source_root/decompiled"

for required in \
    "$baked/manifest.json" \
    "$decompiled/manifest.json"; do
    if [[ ! -e "$required" ]]; then
        echo "Required RD3 asset is missing: $required" >&2
        exit 1
    fi
done

asset_dir="$project_root/assets/rd3"
mkdir -p "$asset_dir"
link_one() {
    local link_path="$1"
    local target="$2"
    if [[ -L "$link_path" ]]; then
        local current
        current="$(realpath -e -- "$link_path" 2>/dev/null || true)"
        if [[ "$current" == "$target" ]]; then
            echo "ok: $link_path -> $target"
            return
        fi
        echo "Refusing to replace existing asset symlink: $link_path" >&2
        echo "Current target: ${current:-broken}; requested target: $target" >&2
        exit 1
    fi
    if [[ -e "$link_path" ]]; then
        echo "Refusing to replace existing asset path: $link_path" >&2
        exit 1
    fi
    ln -s -- "$target" "$link_path"
    echo "linked: $link_path -> $target"
}

link_one "$asset_dir/baked" "$baked"
link_one "$asset_dir/decompiled" "$decompiled"
echo "Asset links are ready. No asset files were copied or modified."
