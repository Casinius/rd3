use rd3_core::assets::AssetRoot;
use rd3_core::sim::Vehicle;
fn main() {
    let root = AssetRoot::from_env();
    for id in ["45gt", "hc06"] {
        let car = root.car(id).unwrap();
        let wheel = root.wheel_geometry(id).ok().flatten();
        let dims = root.body_dims(id).ok().flatten();
        let axle_z = root.axle_z_positions(id).ok().flatten();
        let v = rd3_core::support::vehicle_with_wheel_and_body(
            &car,
            wheel,
            dims.map(|d| d.0),
            axle_z,
            dims,
        );
        let p = v.params();
        let (kf, kr) = p.downforce_k();
        let cap = 1.2 * p.mass_kg * 9.81;
        println!(
            "{} mass={:.0} k_df=({:.1},{:.1}) df@80m/s=({:.0},{:.0})N total={:.0}N cap={:.0}N",
            id,
            p.mass_kg,
            kf,
            kr,
            kf * 6400.0,
            kr * 6400.0,
            (kf + kr) * 6400.0,
            cap
        );
    }
}
