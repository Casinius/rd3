//! 回放确定性：同一输入、同一初始状态，两次运行必须逐位相同。
//! 这是“标定”的前提——不确定的话，遥测里的差异分不清是改动还是噪声。

use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::{FlatGround, SurfaceProbe, Vehicle, VehicleInput};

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

fn run(steps: usize) -> Vec<[f32; 3]> {
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let mut v = rd3_core::support::vehicle(&test_car());
    v.place(Vec3::new(0.0, 1.0, 0.0), 0.0);
    let dt = 1.0 / 1000.0;
    let mut out = Vec::with_capacity(steps);
    let input = VehicleInput {
        throttle: 0.8,
        steer: 0.0,
        ..Default::default()
    };
    for _ in 0..steps {
        v.step(&ground, &input, dt);
        out.push(v.state().position.to_array());
    }
    out
}

#[test]
fn identical_input_gives_identical_trajectory() {
    let a = run(4000);
    let b = run(4000);
    assert_eq!(a, b, "两次运行轨迹必须逐位一致");
}

#[test]
fn accelerates_and_stays_on_ground() {
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let mut v = rd3_core::support::vehicle(&test_car());
    v.place(Vec3::new(0.0, 1.0, 0.0), 0.0);
    let dt = 1.0 / 1000.0;
    let input = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    for _ in 0..3000 {
        v.step(&ground, &input, dt);
    }
    let s = v.state();
    assert!(
        s.forward_speed_mps > 5.0,
        "3 秒后应明显加速: {}",
        s.forward_speed_mps
    );
    assert!(
        s.position.y > 0.2 && s.position.y < 1.0,
        "不应沉地/飞天: {}",
        s.position.y
    );
    assert!(s.wheels.iter().all(|w| w.contact), "平地上四轮都应接触");
}

#[test]
fn airborne_without_ground_falls() {
    struct Nothing;
    impl SurfaceProbe for Nothing {
        fn ray(&self, _o: Vec3, _d: Vec3, _m: f32) -> Option<rd3_core::geom::Hit> {
            None
        }
    }
    let mut v = rd3_core::support::vehicle(&test_car());
    v.place(Vec3::new(0.0, 100.0, 0.0), 0.0);
    let dt = 1.0 / 1000.0;
    for _ in 0..1000 {
        v.step(&Nothing, &VehicleInput::default(), dt);
    }
    assert!(v.state().position.y < 100.0, "没有地面时应下落");
    assert!(v.state().wheels.iter().all(|w| !w.contact));
}
