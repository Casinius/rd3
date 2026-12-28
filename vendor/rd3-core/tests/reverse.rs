//! 倒档：Q 从一档进 R，油门应让车向后；接近静止时 E 回一档。

use glam::Vec3;
use rd3_core::{
    assets::{CarData, Mech, MechFile},
    sim::{FlatGround, Vehicle, VehicleInput},
};

const DT: f32 = 0.001;

fn test_car() -> CarData {
    CarData {
        car_id: "reverse-test".into(),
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
                gear_ratio_inverse_slot_1: Some(0.09),
                gear_ratio_inverse_slot_2: Some(0.13),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

#[test]
fn reverse_gear_moves_car_backwards_and_returns_to_first() {
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let mut vehicle = rd3_core::support::vehicle(&test_car());
    let height = vehicle.params().cg_height_m + 0.02;
    vehicle.place(Vec3::new(0.0, height, 0.0), 0.0);
    for _ in 0..800 {
        vehicle.step(&ground, &VehicleInput::default(), DT);
    }

    // Q: 一档 -> 倒档（静止时）。
    vehicle.step(
        &ground,
        &VehicleInput {
            shift_down: true,
            ..Default::default()
        },
        DT,
    );
    assert_eq!(vehicle.state().gear, -1, "Q 应进入倒档");

    let z0 = vehicle.state().position.z;
    for _ in 0..2500 {
        vehicle.step(
            &ground,
            &VehicleInput {
                throttle: 0.5,
                ..Default::default()
            },
            DT,
        );
    }
    assert!(
        vehicle.state().forward_speed_mps < -0.2,
        "倒档油门应产生负前进速度: {}",
        vehicle.state().forward_speed_mps
    );
    assert!(
        vehicle.state().position.z < z0 - 0.1,
        "倒档应沿 -Z 移动: z0={z0}, z1={}",
        vehicle.state().position.z
    );

    // 刹车到接近静止，再 E 回一档。
    for _ in 0..3000 {
        vehicle.step(
            &ground,
            &VehicleInput {
                brake: 1.0,
                ..Default::default()
            },
            DT,
        );
        if vehicle.state().forward_speed_mps.abs() < 0.2 {
            break;
        }
    }
    assert_eq!(vehicle.state().gear, -1);
    vehicle.step(
        &ground,
        &VehicleInput {
            shift_up: true,
            ..Default::default()
        },
        DT,
    );
    assert_eq!(vehicle.state().gear, 1, "E 应从倒档回到一档");
}
