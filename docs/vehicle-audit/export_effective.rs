// Read-only constructor audit. Does not run a driving simulation or change tuning.
use rd3_core::{assets::AssetRoot, sim::CarParams};
use serde_json::json;
fn main() {
    let root = AssetRoot::new(std::env::args().nth(1).expect("asset root"));
    let mut rows = Vec::new();
    for entry in root.top().expect("manifest").cars {
        let id = entry.car_id;
        let car = root.car(&id).expect("car data");
        let wheel = root.wheel_geometry(&id).expect("wheel geometry");
        let dims = root.body_dims(&id).expect("body dimensions");
        let z = root.axle_z_positions(&id).expect("axle positions");
        let t = rd3_core::tuning::derive_with_body(&car, wheel, dims.map(|x|x.0), z, dims);
        let p = CarParams::from_car_full(&car, wheel, dims.map(|x|x.0), z, dims);
        let axles: Vec<_> = p.axles.iter().map(|a| {
            let q = a.static_sag_m; let mr = a.motion_ratio;
            let main = |d:f32| mr*a.spring.force_n(d*mr,0.0);
            json!({"geometry":format!("{:?}",a.linkage.kind),"motion_ratio_spring_over_wheel":mr,
                "main_spring_wheel_tangent_at_static_n_m":(main(q+0.0001)-main(q-0.0001))/0.0002,
                "third_heave_spring_present":a.third.is_some(),"static_sag_m":q,
                "preload_target_n":a.preload_n,"unsprung_kg_per_wheel":a.unsprung_kg,
                "compression_low_n_s_m":a.compression.low,"compression_high_n_s_m":a.compression.high,
                "compression_knee_m_s":a.compression.knee_mps,
                "rebound_low_n_s_m":a.rebound.low,"rebound_high_n_s_m":a.rebound.high,
                "rebound_knee_m_s":a.rebound.knee_mps,
                "q_limits_m":[-a.droop.limit_m,a.bump.limit_m],"actual_limits_m":a.limits(),
                "bump_from_static_m":a.bump.limit_m-q,"droop_from_static_m":a.droop.limit_m+q,
                "tire_rate_n_m":a.tire_rate,"static_camber_rad":a.linkage.camber})
        }).collect();
        let (fl,fr) = p.front_wheel_steer(1.0);
        rows.push(json!({"car_id":id,"geometry_body_halfwidth_length_height_m":dims,
            "geometry_raw_axle_z_m":z,"geometry_wheels_available":wheel.is_some(),"tuning":t,
            "effective":{"mass_kg":p.mass_kg,"sprung_kg":p.sprung_kg,"wheelbase_m":p.wheelbase_m,
            "track_front_m":p.half_track_front_m*2.0,"track_rear_m":p.half_track_rear_m*2.0,
            "cg_z_m":p.cg_z_m,"max_steer_equivalent_rad":p.max_steer_rad,
            "max_steer_equivalent_deg":p.max_steer_rad.to_degrees(),"ackermann_factor":p.ackermann_factor,
            "full_right_steer_fl_fr_deg":[fl.to_degrees(),fr.to_degrees()],
            "static_front_fraction":(p.cg_z_m-t.axle_rear_z_m.unwrap())/p.wheelbase_m,
            "axles":axles,"susp_rest_len_m":p.susp_rest_len}}));
    }
    println!("{}",serde_json::to_string_pretty(&json!({"asset_root":root.root(),"kind":"constructor-output-not-road-test","cars":rows})).unwrap());
}
