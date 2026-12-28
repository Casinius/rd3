//! 66 车平坦地静置骑高/接触诊断。
//! `cargo run -j 2 --release -p rd3-core --example ride_probe`

use glam::Vec3;
use rd3_core::{
    assets::AssetRoot,
    sim::{FlatGround, SUBSTEP_HZ, Vehicle},
};

fn main() {
    let root = AssetRoot::from_env();
    let top = root.top().expect("manifest");
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let dt = 1.0 / SUBSTEP_HZ;
    let mut rows = Vec::new();
    for e in &top.cars {
        let car = root.car(&e.car_id).expect("car");
        let wheel = root.wheel_geometry(&e.car_id).ok().flatten();
        let dims = root.body_dims(&e.car_id).ok().flatten();
        let axles = root.axle_z_positions(&e.car_id).ok().flatten();
        let mut v = rd3_core::support::vehicle_with_wheel_and_body(
            &car,
            wheel,
            dims.map(|d| d.0),
            axles,
            dims,
        );
        let cg = v.params().cg_height_m;
        v.place(Vec3::Y * cg, 0.0);
        if e.car_id == "gara" || e.car_id == "babu" {
            let w = v.state().wheels[0];
            eprintln!(
                "{} place cg={cg:.3} wheel_y={:.3} tilt={:.3} hub={:?} comp={:.3} contact={}",
                e.car_id,
                v.state().position.y + w.hub_offset_m.y,
                w.tilt_rad,
                w.hub_offset_m,
                w.compression_m,
                w.contact
            );
        }
        for _ in 0..1500 {
            v.step(&ground, &Default::default(), dt);
        }
        let s = v.state();
        let contacts = s.wheels.iter().filter(|w| w.contact).count();
        let max_comp = s
            .wheels
            .iter()
            .map(|w| w.compression_m)
            .fold(0.0f32, f32::max);
        let min_load = s
            .wheels
            .iter()
            .map(|w| w.load_n)
            .fold(f32::INFINITY, f32::min);
        let max_load = s.wheels.iter().map(|w| w.load_n).fold(0.0f32, f32::max);
        rows.push((
            s.position.y - cg,
            e.car_id.clone(),
            v.params().mass_kg,
            contacts,
            max_comp,
            min_load,
            max_load,
            s.speed_mps,
        ));
    }
    rows.sort_by(|a, b| b.0.abs().total_cmp(&a.0.abs()));
    println!(
        "{:>8} {:6} {:>7} {:>4} {:>8} {:>8} {:>8} {:>7}",
        "dy", "car", "mass", "con", "maxComp", "minLoad", "maxLoad", "speed"
    );
    for r in rows.iter().take(25) {
        println!(
            "{:>8.4} {:6} {:>7.0} {:>4} {:>8.4} {:>8.0} {:>8.0} {:>7.3}",
            r.0, r.1, r.2, r.3, r.4, r.5, r.6, r.7
        );
    }
}
