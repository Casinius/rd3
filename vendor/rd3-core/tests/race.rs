//! `RaceField`：倒计时、发车、确定性、完赛。使用合成中心线 + 平地，不依赖真实资产。

use glam::Vec3;
use rd3_core::{
    assets::{CarData, Mech, MechFile},
    centerline::Centerline,
    racing::{
        DriveSession, DriverProfile, RaceConfig, RaceField, RacePhase, Racer,
    },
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

fn square_line() -> Centerline {
    Centerline::from_points(vec![
        Vec3::ZERO,
        Vec3::Z * 100.0,
        Vec3::new(100.0, 0.0, 100.0),
        Vec3::X * 100.0,
    ])
    .unwrap()
}

fn racer(name: &str, pace: f32, offset: f32) -> Racer {
    let line = square_line();
    let (p, tangent) = line.point_at(0.0);
    let mut vehicle = Vehicle::new(&test_car());
    // AI 全油门完赛测试与 TC 默认值无关：合成车没有 vehicles.toml 条目，
    // 这里显式开启 TC，避免把“默认关闭 TC”当成赛道完成能力回归。
    vehicle.set_traction_control(true);
    vehicle.place(
        p + Vec3::Y * (vehicle.params().cg_height_m + 0.02),
        tangent.x.atan2(tangent.z),
    );
    Racer::new(
        DriverProfile::new(name)
            .with_pace(pace)
            .with_line_offset(offset),
        DriveSession::new(vehicle, Some(line)),
    )
}

fn field(laps: u32, countdown_s: f32) -> RaceField {
    RaceField::new(
        vec![racer("A", 1.0, -1.0), racer("B", 0.97, 1.0)],
        RaceConfig {
            laps,
            countdown_s,
            grid_gap_m: 6.0,
            grid_lateral_m: 1.6,
            grid_columns: 2,
        },
        400.0,
        None,
    )
}

fn positions(field: &RaceField) -> Vec<[f32; 3]> {
    field
        .racers
        .iter()
        .map(|r| r.session.vehicle().state().position.to_array())
        .collect()
}

#[test]
fn countdown_freezes_then_starts() {
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let mut field = field(1, 0.1);

    let before = positions(&field);
    let out = field.update(&ground, 0.05, VehicleInput::default());
    assert_eq!(out.phase, RacePhase::Countdown);
    assert_eq!(positions(&field), before, "倒计时期间车不能动");

    let out = field.update(&ground, 0.05, VehicleInput::default());
    assert_eq!(out.phase, RacePhase::Running);
    assert_eq!(out.race_time_s, 0.0, "绿灯那一帧还不计时");

    let out = field.update(&ground, 0.02, VehicleInput::default());
    assert!(out.race_time_s > 0.0);
    assert_ne!(positions(&field), before, "绿灯后物理应开始推进");
}

#[test]
fn grid_is_behind_the_line_and_timer_is_armed() {
    let field = field(1, 0.0);
    // 发车顺序 A（第一排左）在前，B（第一排右，纵向再退 2 m）在后。
    let standings = field.standings();
    assert_eq!(standings[0].name, "A");
    assert_eq!(standings[1].name, "B");
    for racer in &field.racers {
        let progress = racer.session.progress_m();
        assert!(
            progress > 300.0,
            "发车位应在起跑线后（s 接近总长），实际 {progress}"
        );
        assert_eq!(racer.session.laps().completed_laps, 0);
        assert!(!racer.state().position.is_nan());
    }
}

#[test]
fn identical_fields_are_bit_identical() {
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let run = || {
        let mut field = field(1, 0.0);
        for _ in 0..200 {
            field.update(&ground, 0.02, VehicleInput::default());
        }
        let standings: Vec<(u32, f32)> = field
            .standings()
            .into_iter()
            .map(|s| (s.rank, s.total_m))
            .collect();
        (positions(&field), standings)
    };
    assert_eq!(run(), run(), "同一初始状态两次比赛必须逐位一致");
}

#[test]
fn race_finishes_on_a_synthetic_circuit() {
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let mut field = field(1, 0.0);
    let mut finished = false;
    for _ in 0..(120 * 50) {
        let out = field.update(&ground, 0.02, VehicleInput::default());
        if out.phase == RacePhase::Finished {
            finished = true;
            break;
        }
    }
    assert!(
        finished,
        "两辆 AI 在 400 m 方块赛道上 120 s 内应跑完 1 圈"
    );
    for s in field.standings() {
        assert!(s.finished, "{} 应已完赛", s.name);
        assert_eq!(s.laps, 1);
    }
}