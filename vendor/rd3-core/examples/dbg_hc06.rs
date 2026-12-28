use glam::Vec3;
use rd3_core::assets::AssetRoot;
use rd3_core::sim::{FlatGround, SUBSTEP_HZ, Vehicle, VehicleInput};
const DT: f32 = 1.0 / SUBSTEP_HZ;
fn main() {
    let root = AssetRoot::from_env();
    let car = root.car("hc06").unwrap();
    let wheel = root.wheel_geometry("hc06").ok().flatten();
    let dims = root.body_dims("hc06").ok().flatten();
    let axle_z = root.axle_z_positions("hc06").ok().flatten();
    let v = rd3_core::support::vehicle_with_wheel_and_body(
        &car,
        wheel,
        dims.map(|d| d.0),
        axle_z,
        dims,
    );
    let p = v.params();
    println!(
        "mass={} wb={:.3} cg_h={:.3} wheel_r={:.4}",
        p.mass_kg,
        p.wheelbase_m,
        p.cg_height_m,
        p.wheel_radius_avg()
    );
    println!(
        "drive={:?} downforce f/r={:.0}/{:.0}",
        p.drive,
        p.downforce_k().0,
        p.downforce_k().1
    );
    println!(
        "brush mu={:.3} width={:.4} relax=[{:.3},{:.3}] camber={:.3}",
        v.brush().profile.mu_peak,
        v.brush().profile.width_m,
        v.brush().profile.relaxation_length_long_m,
        v.brush().profile.relaxation_length_lat_m,
        v.brush().profile.camber_thrust_coeff
    );
    for g in 0..6 {
        let inv = p.gear_ratios[g];
        let ratio = 1.0 / inv;
        let v_red = p.redline_rad_s / ratio * p.wheel_radius_avg();
        println!(
            "gear{} inv={:.3} ratio={:5.2}:1 v@redline={:6.1}km/h",
            g + 1,
            inv,
            ratio,
            v_red * 3.6
        );
    }
    let g = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let mut vv = rd3_core::support::vehicle_with_wheel_and_body(
        &car,
        wheel,
        dims.map(|d| d.0),
        axle_z,
        dims,
    );
    vv.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    for _ in 0..1500 {
        vv.step(&g, &VehicleInput::default(), DT);
    }
    let full = VehicleInput {
        throttle: 1.0,
        request_auto_shift: true,
        ..Default::default()
    };
    let mut t100 = 0.0;
    for k in 0..20000 {
        vv.step(&g, &full, DT);
        if t100 == 0.0 && vv.state().speed_mps * 3.6 >= 100.0 {
            t100 = k as f32 * DT;
        }
        if k % 1000 == 0 {
            let st = vv.state();
            let w0 = st.wheels[0];
            println!(
                "t={:5.2} v={:6.1}km/h gear={} rpm={:5.0} slip={:5.2} fx={:6.0} fz={:5.0}",
                k as f32 * DT,
                st.speed_mps * 3.6,
                st.gear,
                st.rpm,
                w0.slip_ratio,
                w0.force_long_n,
                w0.load_n
            );
        }
        if vv.state().speed_mps * 3.6 > 260.0 {
            break;
        }
    }
    println!("0-100 = {:.2}s", t100);
}
