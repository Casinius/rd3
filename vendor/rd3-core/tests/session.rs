//! `DriveSession`：唯一驾驶循环的确定性与计时语义。
//!
//! 这里只覆盖不依赖真实资产的契约；真实赛道的验收在 `examples/lap_probe.rs`。

use glam::Vec3;
use rd3_core::{
    assets::{CarData, Mech, MechFile},
    centerline::Centerline,
    racing::{DriveMode, DriveSession},
    sim::{FlatGround, Vehicle, VehicleInput},
};

fn test_car() -> CarData {
    CarData {
        car_id: "test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                engine_idle_speed_rad_s: Some(100.0),
                engine_max_speed_rad_s: Some(700.0),
                drive_layout: Some("Rear".into()),
                front_spring_rate_n_per_mm: Some(60.0),
                rear_spring_rate_n_per_mm: Some(70.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

fn flat_ground() -> FlatGround {
    FlatGround {
        height: 0.0,
        surface: 0,
    }
}

fn square_line() -> Centerline {
    Centerline::from_points(vec![
        Vec3::ZERO,
        Vec3::Z * 100.0,
        Vec3::new(100.0, 0.0, 100.0),
        Vec3::X * 100.0,
    ])
    .unwrap()
}

/// 同一初始状态、同一输入：两次运行必须逐位一致（回放/标定的前提）。
#[test]
fn identical_sessions_are_bit_identical() {
    let run = || {
        let ground = flat_ground();
        let mut vehicle = rd3_core::support::vehicle(&test_car());
        vehicle.place(Vec3::new(0.0, 1.0, 0.0), 0.0);
        let mut session = DriveSession::new(vehicle, None);
        let mut positions = Vec::with_capacity(500);
        for _ in 0..500 {
            let out = session.update(&ground, 0.02, DriveMode::FullThrottle);
            positions.push(out.state.position.to_array());
        }
        positions
    };
    assert_eq!(run(), run(), "同一输入两次运行的轨迹必须逐位相同");
}

/// 计圈/覆盖率必须按**已模拟的物理时间**累计：
/// 50 帧 × 20 ms = 1.000 s，而不是渲染帧的墙钟时间。
#[test]
fn timing_follows_simulated_physics_time() {
    let ground = flat_ground();
    let line = square_line();
    let (p, tangent) = line.point_at(0.0);
    let mut vehicle = rd3_core::support::vehicle(&test_car());
    vehicle.place(
        p + Vec3::Y * (vehicle.params().cg_height_m + 0.02),
        tangent.x.atan2(tangent.z),
    );
    let mut session = DriveSession::new(vehicle, Some(line));
    for _ in 0..50 {
        session.update(&ground, 0.02, DriveMode::Manual(VehicleInput::default()));
    }
    // 50 × f32(0.02) 略小于 1 s，累加器按“已跑的子步数”计时，允许差 1 个子步。
    assert!(
        (session.laps().current_seconds - 1.0).abs() < 2e-3,
        "计时应约为 1.000 s（允许 1 个 1 ms 子步），实际 {}",
        session.laps().current_seconds
    );
    assert_eq!(session.coverage().frames, 50);
    assert_eq!(session.coverage().resets, 0);
}

/// 全油门在平地上应真的加速（防止 session 把输入丢了）。
#[test]
fn full_throttle_accelerates() {
    let ground = flat_ground();
    let mut vehicle = rd3_core::support::vehicle(&test_car());
    vehicle.place(Vec3::new(0.0, 1.0, 0.0), 0.0);
    let mut session = DriveSession::new(vehicle, None);
    for _ in 0..250 {
        session.update(&ground, 0.02, DriveMode::FullThrottle);
    }
    assert!(
        session.vehicle().state().forward_speed_mps > 5.0,
        "5 秒全油门后应明显加速，实际 {} m/s",
        session.vehicle().state().forward_speed_mps
    );
}

#[test]
fn reset_to_line_clears_motion_and_preserves_progress() {
    let mut session =
        DriveSession::new(rd3_core::support::vehicle(&test_car()), Some(square_line()));
    assert!(session.place_on_line(42.0, 8.0, false));
    session.update(
        &flat_ground(),
        0.02,
        DriveMode::Manual(VehicleInput::default()),
    );
    let progress = session.progress_m();
    let lap_progress = session.laps().progress_debug();
    let lap_seconds = session.laps().current_seconds;
    let resets = session.coverage().resets;
    let (p, tangent) = session.line().unwrap().point_at(progress);
    let state = session.vehicle_mut().state_mut();
    state.position += Vec3::X * 10.0;
    state.velocity = Vec3::new(5.0, -2.0, 12.0);
    state.angular_velocity = Vec3::Y * 2.0;

    assert!(session.reset_to_line());
    let state = session.vehicle().state();
    let expected = p + Vec3::Y * (session.vehicle().params().cg_height_m + 0.02);
    assert!(state.position.distance(expected) < 1e-4);
    assert!((state.rotation * Vec3::Z).dot(tangent) > 0.999);
    assert!(state.velocity.length() < 1e-6);
    assert!(state.angular_velocity.length() < 1e-6);
    assert!(state.speed_mps.abs() < 1e-6);
    assert_eq!(session.progress_m(), progress);
    assert_eq!(session.lateral_m(), 0.0);
    assert_eq!(session.coverage().resets, resets + 1);
    assert_eq!(session.telemetry().coverage.resets, resets + 1);
    assert_eq!(session.telemetry().speed_mps, 0.0);
    assert_eq!(session.laps().progress_debug(), lap_progress);
    assert_eq!(session.laps().current_seconds, lap_seconds);
}

#[test]
fn reset_without_centerline_leaves_session_unchanged() {
    let mut vehicle = rd3_core::support::vehicle(&test_car());
    vehicle.place(Vec3::new(10.0, 1.0, 20.0), 0.0);
    vehicle.state_mut().velocity = Vec3::Z * 7.0;
    let mut session = DriveSession::new(vehicle, None);
    let before = *session.vehicle().state();
    assert!(!session.reset_to_line());
    assert_eq!(session.vehicle().state().position, before.position);
    assert_eq!(session.vehicle().state().velocity, before.velocity);
    assert_eq!(session.coverage().resets, 0);
}
