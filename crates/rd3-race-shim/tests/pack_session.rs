use std::path::Path;

use rd3_race_shim::racing::{DriveMode, DriveSession};
use rd3_vehicle_data::pack::PackRoot;

fn demo_root() -> std::path::PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../packs/demo")
}

#[test]
fn demo_pack_session_starts_and_autopilot_drives() {
    let pack = PackRoot::open(demo_root()).unwrap();
    let vehicle = pack.car("demo_gt").unwrap();
    let track = pack.track("demo_ring").unwrap();
    let mut session = DriveSession::start(vehicle, &track).unwrap();

    // 起跑位置由中心线/ spawn 给出，应落在 slab 上方而不是掉落。
    let start = session.vehicle().state().position;
    assert!(start.is_finite(), "start position not finite: {start:?}");
    assert!(start.y > 0.0, "start height too low: {}", start.y);

    for _ in 0..300 {
        session.update(&track, 0.01, DriveMode::Autopilot);
    }
    let state = session.vehicle().state();
    assert!(
        state.position.is_finite(),
        "position not finite: {:?}",
        state.position
    );
    assert!(
        state.velocity.is_finite(),
        "velocity not finite: {:?}",
        state.velocity
    );
    assert!(
        state.speed_mps.is_finite() && state.speed_mps > 0.5,
        "autopilot did not move the car: speed {}",
        state.speed_mps
    );
    assert!(
        state.position.y > -1.0,
        "car fell through the track: y={}",
        state.position.y
    );
}

#[test]
fn demo_pack_manual_throttle_moves_car() {
    use rd3_sim::sim::VehicleInput;

    let pack = PackRoot::open(demo_root()).unwrap();
    let vehicle = pack.car("demo_gt").unwrap();
    let track = pack.track("demo_ring").unwrap();
    let mut session = DriveSession::start(vehicle, &track).unwrap();

    let start = session.vehicle().state().position;
    let input = VehicleInput {
        throttle: 0.6,
        ..VehicleInput::default()
    };
    for _ in 0..200 {
        session.update(&track, 0.01, DriveMode::Manual(input.clone()));
    }
    let state = session.vehicle().state();
    assert!(
        state.speed_mps > 1.0,
        "manual throttle did not accelerate: {}",
        state.speed_mps
    );
    let moved = (state.position - start).length();
    assert!(moved > 0.5, "car did not move: {moved} m");
    assert!(state.position.is_finite() && state.velocity.is_finite());
}
