use glam::Vec3;
use rd3_core::assets::AssetRoot;
use rd3_core::sim::{FlatGround, SUBSTEP_HZ, Vehicle, VehicleInput};
fn main() {
    let root = AssetRoot::from_env();
    let car = root.car("hc06").unwrap();
    let wheel = root.wheel_geometry("hc06").ok().flatten();
    let dims = root.body_dims("hc06").ok().flatten();
    let axle_z = root.axle_z_positions("hc06").ok().flatten();
    let mut v = rd3_core::support::vehicle_with_wheel_and_body(
        &car,
        wheel,
        dims.map(|d| d.0),
        axle_z,
        dims,
    );
    let g = FlatGround {
        height: 0.0,
        surface: 0,
    };
    v.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    for _ in 0..1500 {
        v.step(&g, &VehicleInput::default(), 1.0 / SUBSTEP_HZ);
    }
    let full = VehicleInput {
        throttle: 1.0,
        request_auto_shift: true,
        ..Default::default()
    };
    // average tractive force over 0-100
    let mut sum_fx = 0.0f64;
    let mut n = 0u64;
    let mut t100 = 0.0f32;
    for k in 0..30000 {
        v.step(&g, &full, 1.0 / SUBSTEP_HZ);
        let s = v.state();
        sum_fx += (s.wheels[0].force_long_n + s.wheels[1].force_long_n) as f64;
        n += 1;
        if s.speed_mps * 3.6 >= 100.0 {
            t100 = k as f32 * 0.001;
            break;
        }
    }
    println!("t100={:.2} avg_front_fx={:.0}N", t100, sum_fx / n as f64);
}
