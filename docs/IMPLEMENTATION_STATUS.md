# Implementation status

## Implemented and verified

- rbfx is a pinned git submodule (`bb7adcd29e9408bdb3c4734a73602979881ac87a`). The Rust core is a separately tracked snapshot in `vendor/rd3-core`; source revision and refresh discipline are in `vendor/rd3-core/UPSTREAM.md`.
- `bridge/` exposes C ABI v1 around the original core's `DriveSession`. It loads the don1/rai track and selected player vehicle (default 45gt); `rd3_race_create_for_car()` places that vehicle in the player grid slot and moves a displaced AI car to 45gt. It samples manual input and returns state snapshots. Core physics remains the only physics implementation; rbfx does not duplicate it.
- Xmake is the project-facing build and test entry point; it calls Cargo and rbfx's upstream CMake. Cargo/CMake use at most two jobs. Configure/build/install rbfx SDK and configure/build the C++ application using it.
- The 1280×720 runtime app resolves track chunks and the selected car GLB from the original two-level manifests rather than scanning directories or hardcoding `196.glb`. It imports the 31 manifest-declared don1 chunks plus the selected car GLB (default 45gt), and the main menu offers a selector over all manifest-listed cars. It now has a main menu, a pause/resume/restart/main-menu/quit flow, and an in-game speed/RPM/gear/completed-laps/camera-mode HUD. Its first camera migration increment ports the Rust app’s Chase/Close/Far presets, C-to-cycle, held-B look-back, smoothed heading/look-ahead, and speed-dependent FOV. Lateral-G roll and collision-aware camera clearance are not ported. **All vehicle stepping still goes through the Rust `DriveSession` C ABI.**
- The experimental native C++ library has four independently tested slices (differential, spring, thermal, suspension geometry), but it is not a complete vehicle/session backend and is not linked as the app's physics implementation.
- Tests passed: all core unit/integration tests (`xmake -r rd3-core-test`); C ABI checks (`xmake -r rd3-ffi-test`); C++ ABI consumer (`xmake -r -j2 bridge-smoke`, then `build/bin/bridge-smoke assets/rd3/baked`). An opt-in real-asset test compared direct core and ABI snapshots over 500 frames and passed.
- Track import ports the original name-family skip: geometries with `dirt*`/`cam_fls*` materials (large ground overlays) are stripped from each chunk by default, matching the original merge-stage `skip_overlay`; `RD3_GROUND_OVERLAYS=1` restores them. Verified live: 21 overlay geometries were stripped across 13 don1 chunks while roads, kerbs and buildings remained intact.
- The app obtains the original wheel primitive partition through an additive Rust bridge query, splits the imported rbfx model into primitive nodes, restores per-primitive transforms from `cars/parts.json` (including the GLTF mirror conversion), places four independent wheel groups from the P3D frame translations, and applies wheel steering/spin/compression snapshots. A visual run showed the actual Donington track with the car driving under autopilot. Original material/effect conversion, detailed wheel tilt/hub offsets, and fully verified body/wheel alignment across multiple car models remain outstanding. A focused pause/restart UI screenshot has not yet been captured.

## Build and run

```sh
git submodule update --init --recursive
xmake -r rd3-core-test
xmake -r rd3-ffi-test
xmake -r -j2 bridge-smoke
./scripts/link-assets.sh /path/to/rd3
xmake -r rbfx-configure
xmake -r rbfx-build
xmake -r rbfx-install
xmake -r rbfx-app-configure
xmake -r rbfx-app

./scripts/run-rd3.sh
```

Optional core/FFI parity test:

```sh
RD3_ASSETS="$PWD/assets/rd3/baked" xmake -r rd3-ffi-parity
```

Runtime asset roots are registered as local symlinks under `assets/rd3/`: `baked/` supplies Rust simulation data and `decompiled/` supplies PNG-backed GLBs/textures for rendering. `scripts/run-rd3.sh` resolves the checkout from its own path, validates both asset trees and rbfx's `Data/` directory, then launches with absolute environment paths. The multi-gigabyte asset trees are not copied or tracked; override them with `RD3_ASSETS` and `RD3_RENDER_ASSETS` when needed. The pinned rbfx GLTF importer currently rejects baked GLB KTX2 URI types, hence the separate render tree.

`/tmp` can be a small, nearly full tmpfs on this host; the rbfx CMake build uses local ignored `build/tmp` for compiler temporary files. The pinned rbfx Editor target is disabled because the current upstream source fails to compile its editor with this host's GCC (`LightAccumulator.h` missing an `assert` declaration). The runtime SDK and app build without that target.

## Remaining migration work

The native C++ port is still experimental: differential, spring, thermal and suspension geometry are unit-tested slices. The app continues to use the Rust bridge, since C++ does not yet implement the asset/contact world, full vehicle state and integration, or session/race timing. The UI is therefore playable but is not evidence of a native physics switch.

Still outstanding: port the custom collision/contact world and surface mapping; parameterize and port the drivetrain, brush-tire transient model and full vehicle solver; port session timing/reset/centerline/lap behavior; create Rust-generated numerical fixtures and validate C++ against them; only then switch the application backend. For resource/model parity, port the current Rust-backed wheel split query into the C++ asset layer; validate `parts.json` transform application, wheel-rig/body alignment and snapshot animation across multiple car models; port original material/effect handling; add track manifest streaming and configurable track selection; validate chunk metadata and relative texture paths. Also implement multi-car RaceField/HUD behavior, input-device/game features, benchmark frame time/loading/memory against Bevy and validate Vulkan on target hardware. The current app loads manifest-listed track chunks synchronously and still uses don1/rai by default, while player car selection now covers all 66 manifest-listed cars.

The original project at `/home/cyan/rd3` has not been modified. All local generated outputs belong under ignored `build/`; no derived files are written into the original asset tree.
