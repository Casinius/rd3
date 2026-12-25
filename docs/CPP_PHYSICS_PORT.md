# Native C++ physics port

## Current status

The C++ code under `cpp/` is an **experimental subsystem port**, not the active vehicle backend. `app/main.cpp` still drives the Rust `rd3-core` through `bridge/`; this remains the baseline and runtime implementation until the native port meets parity gates. The original `/home/cyan/rd3` checkout is not modified.

The first translated slices are:

- `cpp/physics/differential.*`: open/LSD torque split, including bounded coupling.
- `cpp/physics/spring.*`: linear, progressive, dual-rate, helper, torsion-bar, leaf and air springs.
- `cpp/physics/thermal.*`: tire/brake thermal state, μ/pressure and fade multipliers.
- `cpp/physics/suspension_geometry.*`: wheel path and pose for eight linkage kinds.

Run them with `xmake -r rd3-native-test`. They build independently of rbfx through `cpp/CMakeLists.txt` and CTest.

## Migration gates

1. **Freeze the oracle**: keep the vendored Rust snapshot and tests. Generate checked-in, versioned trace fixtures from fixed assets, initial state, frame durations and input sequences. Include important wheel/tire diagnostics beyond the current small FFI snapshot where feasible. Record asset hashes/identity. Existing 500-frame Rust-vs-FFI equality is not a C++ golden test.
2. **Grow independently testable slices**: translate math/data contracts, thermal/tire scalar laws, and suspension geometry. Test formulas and edge semantics directly, and compare deterministic grids/traces against Rust with per-field tolerances. Do not depend on rbfx types in the core.
3. **Port geometry and contacts**: preserve OBJ surface mapping, deterministic BVH behavior, five-slice wheel contact, road-surface priority, and chassis collision semantics. Establish ray/contact fixtures before integrating vehicle dynamics.
4. **Port parameters and complete vehicle state**: retain `CarParams` derivation, drivetrain/TC, brush tire transient state, wheel state, 1 kHz substep order, integration/inertia conventions, thermal state, reset, and collision correction. A four-wheel raycast/simple tire model is not a behavior-preserving port.
5. **Port frame/session semantics**: preserve accumulator and catch-up limits, input/mode sampling, centerline projection, lap/reset rules, AI and telemetry in separate gates.
6. **Switch the app only after parity**: make native C++ the production path only after synthetic tests, real-asset parameter/contact traces, and multi-scenario vehicle traces pass. Keep Rust as an oracle until acceptance. Then compare CPU time, frame time, loading, and memory on the same machine/build/assets; C++ is not presumed faster merely because it removes FFI.

## Semantic contract to preserve

- Coordinates: Y-up, local +Z forward, +X right; wheel order `[FL, FR, RL, RR]`; document sign conventions for steering/yaw and quaternion layout.
- Physics uses fixed 1 ms substeps. `DriveSession` handles frame-delta accumulation, bounded catch-up and dropped backlog.
- Vehicle and wheel snapshots are observations, not complete restartable state; preserve hidden tire, drivetrain and thermal state.
- Preserve the exact evaluation order (including previous-substep wheel load/speed use), semi-implicit integration, normalization points, reset behavior and collision correction.
- Preserve forgiving asset input semantics (missing/null/zero distinction, string/number oddities, embedded prototype overrides) and unit conversions.
- Keep `SurfaceProbe`-like environment queries separate from rbfx scene objects. Do not replace the custom tire/vehicle solver with rbfx rigid-body simulation as an accidental shortcut.

## First numerical slices and build

Current tests cover differential conservation/mirror/saturation, spring formulas/clamps, thermal state and multiplier boundaries, and suspension geometry pose/mirroring. They are infrastructure and local slice validation only—not evidence that the entire Rust physics core has been ported. Continue using the existing `xmake -r rd3-core-test`, `xmake -r rd3-ffi-test`, `xmake -r rd3-ffi-parity` (with assets), and rbfx app tests alongside `rd3-native-test` during migration.
