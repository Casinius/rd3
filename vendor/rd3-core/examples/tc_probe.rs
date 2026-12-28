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
    for k in 0..1200 {
        v.step(&g, &full, 1.0 / SUBSTEP_HZ);
        if k % 200 == 0 {
            let s = v.state();
            let w0 = &s.wheels[0];
            println!(
                "t={:.1} v={:.1} slip_ratio={:.3} spin_vel={:.1} fx={:.0} fz={:.0} gear={}",
                k as f32 * 0.001,
                s.speed_mps * 3.6,
                w0.slip_ratio,
                w0.spin_vel,
                w0.force_long_n,
                w0.load_n,
                s.gear
            );
        }
    }
}
