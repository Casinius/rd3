use glam::Vec3;
use rd3_core::assets::AssetRoot;
use rd3_core::sim::{FlatGround, SUBSTEP_HZ, Vehicle, VehicleInput};
const DT: f32 = 1.0 / SUBSTEP_HZ;
fn main() {
    let root = AssetRoot::from_env();
    let g = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let ids: Vec<String> = std::env::args().skip(1).collect();
    for id in ids {
        let car = root.car(&id).expect("car");
        let wheel = root.wheel_geometry(&id).ok().flatten();
        let dims = root.body_dims(&id).ok().flatten();
        let axle_z = root.axle_z_positions(&id).ok().flatten();
        let mut v = rd3_core::support::vehicle_with_wheel_and_body(
            &car,
            wheel,
            dims.map(|d| d.0),
            axle_z,
            dims,
        );
        let br = v.brush();
        println!(
            "=== {} mass={} redline={} idle={} wtq={} r={} mu={} width={} class={:?} curve={}",
            id,
            v.params().mass_kg,
            v.params().redline_rad_s,
            v.params().idle_rad_s,
            v.params().peak_torque_nm,
            v.params().wheel_radius_avg(),
            br.profile.mu_peak,
            br.profile.width_m,
            br.profile.class,
            car.curve.is_some()
        );
        println!("shape={:?}", v.params().torque_shape);
        let br = v.brush();
        println!(
            "peak_slip(3000)={} peak_slip(6000)={} peak_phi={} c_half={} width={} tread_k={}",
            br.peak_slip_ratio(3000.0),
            br.peak_slip_ratio(6000.0),
            br.shape_peak_phi,
            br.contact_half_length_m,
            br.profile.width_m,
            br.tread_stiffness_n_per_m2
        );
        // 直接扫 phi：峰值 phi 与 2x、3x 处的形状值（peak 应≈1）
        let pk = br.shape_peak_phi;
        println!(
            "  shape(pk)={:.3} shape(2pk)={:.3} shape(3pk)={:.3} shape(5pk)={:.3}",
            br.normalized_shape(pk),
            br.normalized_shape(2.0 * pk),
            br.normalized_shape(3.0 * pk),
            br.normalized_shape(5.0 * pk)
        );
        v.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
        for _ in 0..1500 {
            v.step(&g, &VehicleInput::default(), DT);
        }
        let full = VehicleInput {
            throttle: 1.0,
            ..Default::default()
        };
        for i in 0..30000 {
            let _ = &wheel;
            let _ = &dims;
            let _ = &axle_z;
            v.step(&g, &full, DT);
            if i % 50 == 0 || i < 40 || (i > 195 && i < 260) {
                let s = v.state();
                let fx: f32 = (0..4).map(|k| s.wheels[k].force_long_n).sum();

                println!(
                    "t={:.1} v={:.1}g={} rpm={:.0} sr=[{:.2},{:.2},{:.2},{:.2}] w=[{:.1},{:.1},{:.1},{:.1}] fx={:.0}",
                    i as f32 * DT,
                    s.speed_mps,
                    s.gear,
                    s.rpm,
                    s.wheels[0].slip_ratio,
                    s.wheels[1].slip_ratio,
                    s.wheels[2].slip_ratio,
                    s.wheels[3].slip_ratio,
                    s.wheels[0].spin_vel,
                    s.wheels[1].spin_vel,
                    s.wheels[2].spin_vel,
                    s.wheels[3].spin_vel,
                    fx
                );
                if i % 10 == 0 {
                    println!("    rpm={:.0} thr={:.2}", s.rpm, s.throttle);
                }
            }
            if v.state().speed_mps >= 27.78 {
                println!("t100={:.2}", i as f32 * DT);
                // 定圆侧向 g：60 km/h，扫转向角，取 |yaw_rate*v|/g 最大
                let mut max_g = 0.0f32;
                for steer in [0.05f32, 0.10, 0.15, 0.20, 0.25, 0.30, 0.40, 0.50] {
                    let inp = VehicleInput {
                        throttle: 0.5,
                        steer,
                        ..Default::default()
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
                    while vv.state().speed_mps * 3.6 < 60.0 {
                        vv.step(&g, &full, DT);
                    }
                    let mut last = 0.0f32;
                    let mut still = 0;
                    for _ in 0..30000 {
                        vv.step(&g, &inp, DT);
                        let y = vv.state().yaw_rate;
                        if (y - last).abs() < 1e-4 {
                            still += 1;
                            if still > 2000 {
                                break;
                            }
                        } else {
                            still = 0;
                        }
                        last = y;
                    }
                    let st = vv.state();
                    let gl = (st.yaw_rate * st.speed_mps).abs() / 9.81;
                    if st.speed_mps > 5.0 {
                        max_g = max_g.max(gl);
                    }
                }
                println!("maxg_lat={:.2}", max_g);
                break;
            }
            // 侧向 g 段：到 100 后切定圆（简化：转向 0.15，油门 0.3）
            if i == 9999 {
                println!("no t100");
            }
        }
    }
}
