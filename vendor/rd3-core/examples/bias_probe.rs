// quick probe: measure static wheel loads for hc06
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
    for _ in 0..3000 {
        v.step(&g, &VehicleInput::default(), 1.0 / SUBSTEP_HZ);
    }
    let s = v.state();
    for i in 0..4 {
        let w = &s.wheels[i];
        println!(
            "wheel{} load={:.0} fz? contact={} compression={:.4}",
            i, w.load_n, w.contact, w.compression_m
        );
    }
    println!("pos={:?} pitch?", s.position);
}
