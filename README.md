# RD3 rbfx migration workbench

This is an initial **running migration slice**, not yet a full game port. The source project `/home/cyan/rd3` is not modified. `vendor/rd3-core` is a deliberate snapshot; see its `UPSTREAM.md` before refreshing it.

## Build with Xmake

Requirements: Xmake, Rust/Cargo, CMake ≥3.25, C++17 compiler, graphics/audio development packages required by rbfx. This machine has two CPU cores; commands below build with two jobs. If `/tmp` is a small tmpfs, CMake compilation uses local `build/tmp`.

```sh
git submodule update --init --recursive
xmake -r rd3-core-test
xmake -r rd3-ffi-test
xmake -r rd3-native-test
# Register the external asset trees once (not copied into this repository)
./scripts/link-assets.sh /path/to/rd3
xmake -r -j2 bridge-smoke
build/bin/bridge-smoke "$PWD/assets/rd3/baked"
xmake -r rbfx-configure
xmake -r rbfx-build
xmake -r rbfx-install
xmake -r rbfx-app-configure
xmake -r rbfx-app
```

Run the repository-owned launcher (it resolves the checkout from its own location, validates all three resource roots, and then sets absolute paths; from outside the checkout, invoke the script by its full path):

```sh
./scripts/run-rd3.sh
```

`./scripts/link-assets.sh /path/to/rd3` creates `assets/rd3/baked` and `assets/rd3/decompiled` symlinks; it does not copy or modify source data. The trees are large (about 2.1 GiB and 2.2 GiB here), so they are deliberately not versioned. See [`assets/README.md`](assets/README.md). To override individual paths, set `RD3_ASSETS`, `RD3_RENDER_ASSETS`, or `RBFX_CORE_DATA` before running the launcher.

`./scripts/run-rd3.sh` also supports three debug aids for automated runs: `RD3_AUTOSTART=1` skips the title screen, `RD3_AUTOPILOT=1` lets the Rust core's autopilot drive (useful for screenshot/soak testing without keyboard input), and `RD3_CAR=<carId>` preselects one of the manifest-listed cars (for example `RD3_CAR=hnsx`). All are optional; normal play is unaffected. The title screen includes a car selector for the full render manifest car list; the selection applies to both practice and race modes. The prototype currently uses Donington (`don1/rai`) and defaults to the 45gt car. The title screen starts a session; during play, **Esc** pauses, and the pause panel offers continue, restart session, return to the menu, or quit. Driving keys: **W** throttle, **S** brake, **A/D** steer, **Q/E** gear shift, **C** cycles Chase/Close/Far camera presets, and holding **B** looks backward.

### Driving devices and steering

Keyboard driving uses a device adapter rather than sending key states to vehicle physics. Holding A/D moves a virtual steering control over time (centre to full lock: 0.5 s); releasing both, or holding both, requests return to centre (full lock to centre: 1/3 s). Reversing direction traverses the current position rather than jumping across centre. These are configurable-in-code input response rates, not a simulation of steering torque. Pause, restart, recovery and loss of focus clear the virtual control. Steering advances on active rendered-frame time, capped at 0.25 s per frame, independently of the core's 0.05 s physics catch-up budget.

`app/drive_input.h` defines device-independent **Rate** and **Position** steering intents. A calibrated absolute wheel/gamepad axis uses Position directly and does not receive keyboard integration or automatic centring. Opt into the rbfx joystick adapter with `RD3_STEERING_JOYSTICK=0 RD3_STEERING_AXIS=0` (indexes in rbfx enumeration); `RD3_STEERING_INVERT=1` reverses it. The selected axis must already be centred and span `[-1,1]`; the adapter applies a 2% rescaled deadzone. Other controls remain on the keyboard. Missing/disconnected axes return neutral, never silently switch to another input type. This is a basic axis path, not hardware-specific wheel calibration, physical rotation matching, pedal bindings or force feedback.

Each car retains its own core steering limit from its active asset parameters; full normalized input is **not a universal road-wheel angle**. `rd3_car_steering_info` exposes the effective equivalent-bicycle angle and the two front-wheel angles at full right lock, plus wheelbase/front track. The startup log shows these for the player car. Ackermann can make the inside angle larger than the reference angle. Asset values are not certified real-car lock specifications, and no steering-wheel travel or steering ratio is invented from them. Real-car evidence and unresolved identification issues belong in `docs/vehicle-audit/`.

Run the device/control numerical tests independently of rbfx and Rust:

```sh
xmake -j2 drive-input-test
build/bin/drive-input-test
RD3_ASSETS="$PWD/assets/rd3/baked" cargo test -j2 -p rd3-bridge steering_info_matches_each_car -- --ignored
```

The app now has a main menu, pause/resume/restart flow, and a compact HUD with speed, RPM, gear and completed laps. **This flow still runs on the Rust `DriveSession` through the C ABI. The native C++ work is not yet a vehicle backend**: it currently contains only differential, spring, thermal and suspension-geometry slices. The C++ app switch is blocked on porting the asset/contact world, full vehicle state/integration, and session timing/race logic, then validating behavior against Rust. Do not treat the presence of C++ modules or a playable menu as a native physics switch.

The real-asset Rust/C ABI parity test (500 frame snapshots equal to direct core execution) is opt-in:

```sh
RD3_ASSETS="$PWD/assets/rd3/baked" xmake -r rd3-ffi-parity
```

Xmake is the project-level orchestration layer; rbfx itself is built using its upstream CMake project and pinned submodule. Core, bridge, rbfx and app builds use at most two jobs.

The C++ physics work is currently an **experimental subsystem port**, not the application physics backend yet. Run its independent numerical tests with `xmake -r rd3-native-test`; this configures the lightweight `cpp/` CMake project and does not require building rbfx. Current translated slices are differential, suspension springs and geometry, and thermal state. The app continues to use the Rust oracle/bridge until the complete vehicle/session port passes explicit parity gates.

## Current slice / limits

- The app resolves the selected Donington track's chunks and the selected car model from the original root/track manifests, then loads the listed GLBs through rbfx's `GLTFImporter`. The title-screen selector offers every manifest-listed car and keeps the chosen ID for practice and race sessions. For the car, it uses the original core's wheel-primitive partition, restores per-primitive transforms from `cars/parts.json`, and gives the four wheel groups separate nodes driven by steering/spin/compression snapshots. It drives the existing Rust `DriveSession` via the versioned C ABI. The asset trees stay separate and retain their relative directories; resource roots are not flattened. The core remains the only vehicle-physics implementation.
- rbfx's importer in the pinned revision rejects the project's baked KTX2 image URI extension. Runtime rendering therefore uses the original **decompiled PNG** GLBs/textures. This only reads existing assets and writes no derived files into the source project. The Rust core can independently continue to use `baked/`.
- Track import follows the original special handling: each chunk keeps its manifest identity, and large ground overlays (`dirt*`, `cam_fls*` materials — the misplaced dirt/finish-line patches) are stripped by default like the original merge-stage skip; set `RD3_GROUND_OVERLAYS=1` to restore them (equivalent of the original `--ground-overlays`).
- Import is synchronous at startup. The app resolves and loads all 31 chunks declared by the Donington track manifest, including the special chunks; distance-based streaming, surface/material corrections and robust large-scene loading are still outstanding. Car primitive splitting and wheel transforms are in place, but original material/effect conversion is still missing and the rendered car appearance remains incorrect.
- Linux OpenGL was run on Intel UHD 630/Mesa; the engine build includes Linux Vulkan, but Vulkan runtime has not been acceptance-tested here.
- Xmake's `rbfx-build` builds the SDK and upstream tools needed by the CMake export/install. The standalone Editor application is disabled because the current pinned upstream source fails to compile it with the installed GCC (`LightAccumulator.h` missing an `assert` declaration); this does not block the runtime app.

Build outputs, CMake install, and runtime logs/screenshots live under ignored `build/` and can be deleted/recreated. Do not put derived outputs into `vendor/rd3-core` or `/home/cyan/rd3`.
