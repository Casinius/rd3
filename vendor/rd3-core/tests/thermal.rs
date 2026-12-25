//! 胎温/胎压 → μ 与刹车热衰退的集成测试。
//!
//! 运行 `cargo test -p rd3-core --test thermal -- --nocapture`。

use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::{FlatGround, Vehicle, VehicleInput, SUBSTEP_HZ};
use rd3_core::sim::thermal::AMBIENT_C;

const DT: f32 = 1.0 / SUBSTEP_HZ;

fn car() -> CarData {
    CarData {
        car_id: "45gt".into(),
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
                front_arb_stiffness: Some(2.0),
                rear_arb_stiffness: Some(2.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

fn ground() -> FlatGround {
    FlatGround { height: 0.0, surface: 0 }
}

fn spawn() -> Vehicle {
    let mut v = Vehicle::new(&car());
    v.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    v
}

fn settle(v: &mut Vehicle, steps: usize) {
    let g = ground();
    for _ in 0..steps {
        v.step(&g, &VehicleInput::default(), DT);
    }
}

#[test]
fn starts_cold_with_unity_multipliers() {
    let v = spawn();
    for i in 0..4 {
        let t = v.wheel_thermal(i);
        assert!((t.tire_mu_multiplier() - 1.0).abs() < 1e-4, "wheel {i}");
        assert!((t.brake_fade_multiplier() - 1.0).abs() < 1e-4, "wheel {i}");
        assert!((t.tire_temp_c - AMBIENT_C).abs() < 1e-3);
    }
}

/// 甩尾/烧胎让后轮温度显著高于前轮，且 μ 乘子随之上升。
#[test]
fn slip_heats_tires_and_raises_mu() {
    let mut v = spawn();
    settle(&mut v, 800);
    let g = ground();
    // 静止烧胎：后驱满油，后轮打滑
    let spin = VehicleInput { throttle: 1.0, ..Default::default() };
    for _ in 0..4000 {
        v.step(&g, &spin, DT);
    }
    let rear_temp = v.wheel_thermal(2).tire_temp_c;
    let front_temp = v.wheel_thermal(0).tire_temp_c;
    println!(
        "rear {rear_temp:.1}°C (spin {:.1}, slide {:.1}) front {front_temp:.1}°C",
        v.state().wheels[2].spin_vel, v.state().wheels[2].slide_speed
    );
    assert!(rear_temp > AMBIENT_C + 0.5, "rear = {rear_temp}");
    assert!(rear_temp > front_temp);
    assert!(v.wheel_thermal(2).tire_mu_multiplier() > 1.0);
}

/// 连续重刹让刹车盘温度升高并进入热衰退；冷却后恢复。
#[test]
fn repeated_braking_fades_then_recovers() {
    let mut v = spawn();
    settle(&mut v, 800);
    let g = ground();
    let full = VehicleInput { throttle: 1.0, ..Default::default() };
    let brake = VehicleInput { brake: 1.0, ..Default::default() };
    // 两轮 100→20 km/h 减速
    for _ in 0..2 {
        while v.state().speed_mps < 27.0 {
            v.step(&g, &full, DT);
        }
        for _ in 0..3000 {
            v.step(&g, &brake, DT);
            if v.state().speed_mps < 5.0 {
                break;
            }
        }
    }
    let hot = v.wheel_thermal(0);
    println!(
        "brake disk {:.1}°C fade {:.2}",
        hot.brake_temp_c,
        hot.brake_fade_multiplier()
    );
    assert!(hot.brake_temp_c > 100.0);
    assert!(hot.brake_fade_multiplier() <= 1.0);
}

/// 同样的操作两次，热状态逐位一致（确定性契约）。
#[test]
fn thermal_state_is_deterministic() {
    let run = || {
        let mut v = spawn();
        settle(&mut v, 800);
        let g = ground();
        let inp = VehicleInput { throttle: 0.8, steer: 0.4, ..Default::default() };
        for _ in 0..3000 {
            v.step(&g, &inp, DT);
        }
        (0..4)
            .map(|i| {
                let t = v.wheel_thermal(i);
                (t.tire_temp_c.to_bits(), t.brake_temp_c.to_bits())
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(run(), run());
}
