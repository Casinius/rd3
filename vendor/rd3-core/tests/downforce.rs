//! 高速下压力运行期上限：按 80 m/s 类先验参考比例 × 自重，随 v² 增长，
//! 不再用固定 1.2× 自重一刀切。
use rd3_core::{
    assets::{CarData, Mech, MechFile},
    sim::CarParams,
};

fn aero_car(mass_kg: f32, front_df: f32, rear_df: f32) -> CarData {
    CarData {
        car_id: "test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(mass_kg),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                engine_idle_speed_rad_s: Some(100.0),
                engine_max_speed_rad_s: Some(700.0),
                drive_layout: Some("Rear".into()),
                front_downforce_n: Some(front_df),
                rear_downforce_n: Some(rear_df),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

#[test]
fn formula_and_gt_downforce_reach_class_reference_at_80ms() {
    // 质量 600 kg → 低于 700 kg，classify 为 Formula（参考上限 3.0× 自重）。
    let f = rd3_core::support::params_from_car(&aero_car(600.0, 500_000.0, 500_000.0));
    let fw = f.mass_kg * 9.81;
    let at80 = f.downforce_total_n(80.0);
    println!(
        "Formula at80={:.1} N = {:.3} weight (cap={:.1})",
        at80,
        at80 / fw,
        f.downforce_max_n
    );
    assert!(
        (at80 / fw - 3.0).abs() < 0.03,
        "Formula 80 m/s 下压力 {:.2}× 自重，应≈3.0×",
        at80 / fw
    );
    // 30 m/s 未触顶：应为 3.0× 自重的 (30/80)^2。
    let at30 = f.downforce_total_n(30.0);
    let expected30 = 3.0 * fw * (30.0 / 80.0) * (30.0 / 80.0);
    assert!(
        (at30 / expected30 - 1.0).abs() < 0.02,
        "Formula 30 m/s 下压力 {at30:.1} 应≈raw {expected30:.1}"
    );
    // 超过 80 m/s 仍停在参考上限，不再增长。
    assert!(
        (f.downforce_total_n(150.0) - at80).abs() < 1.0,
        "超过参考速度后应钳在参考上限"
    );

    // 质量 1200 kg，车身比例非 open race ⇒ GT（参考上限 1.5× 自重）。
    let g = rd3_core::support::params_from_car(&aero_car(1200.0, 500_000.0, 500_000.0));
    assert_eq!(g.mass_kg, 1200.0);
    let gw = g.mass_kg * 9.81;
    let g80 = g.downforce_total_n(80.0);
    println!(
        "GT at80={:.1} N = {:.3} weight (cap={:.1})",
        g80,
        g80 / gw,
        g.downforce_max_n
    );
    assert!(
        (g80 / gw - 1.5).abs() < 0.03,
        "GT 80 m/s 下压力 {:.2}× 自重，应≈1.5×",
        g80 / gw
    );
    let g30 = g.downforce_total_n(30.0);
    let expected_g30 = 1.5 * gw * (30.0 / 80.0) * (30.0 / 80.0);
    assert!(
        (g30 / expected_g30 - 1.0).abs() < 0.02,
        "GT 30 m/s 下压力 {g30:.1} 应≈raw {expected_g30:.1}"
    );
    // 旧 1.2× 上限在 80 m/s 会被超过：确保新上限高于它。
    assert!(g80 > 1.2 * gw);
}

#[test]
fn downforce_guards_non_finite_speed() {
    let p = rd3_core::support::params_from_car(&aero_car(600.0, 10_000.0, 10_000.0));
    assert_eq!(p.downforce_total_n(f32::NAN), 0.0);
    assert_eq!(p.downforce_total_n(f32::INFINITY), 0.0);
    assert_eq!(p.downforce_total_n(-5.0), 0.0);
    assert!(p.downforce_total_n(0.0).abs() < 1e-6);
    assert!(p.downforce_total_n(80.0).is_finite());
}
