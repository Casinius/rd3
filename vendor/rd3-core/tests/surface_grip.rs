//! 路面附着映射验收：surface-map 的 grip/frictionMultiple 不是 μ，
//! 松散路面不得高于干沥青。
use rd3_core::sim::SurfaceProps;

fn props(grip: f32, fm: f32, rough: bool, on_road: bool) -> SurfaceProps {
    SurfaceProps {
        grip,
        friction_multiple: fm,
        roll_inducement: 0.0,
        on_road,
        rough,
    }
}

#[test]
fn tarmac_is_unity_and_loose_surfaces_are_lower() {
    let tarmac = props(1.0, 0.6, false, true);
    let gravel = props(1.5, 0.8, true, false);
    let grass = props(0.9, 0.4, true, false);
    let dirt = props(0.8, 0.4, false, false);
    let concrete = props(0.0, 1.0, false, false);

    let (ts, gs, grs, ds, cs) = (
        tarmac.grip_scale(),
        gravel.grip_scale(),
        grass.grip_scale(),
        dirt.grip_scale(),
        concrete.grip_scale(),
    );
    println!(
        "grip_scale: tarmac={ts:.3} gravel={gs:.3} grass={grs:.3} dirt={ds:.3} concrete={cs:.3}"
    );
    assert!((ts - 1.0).abs() < 1e-6, "tarmac 应=1.0，实际 {ts}");
    assert!(
        (0.55..=0.70).contains(&gs),
        "gravel 应≈0.55-0.70（明显低于沥青），实际 {gs}"
    );
    assert!(
        (0.40..=0.55).contains(&grs),
        "grass 应≈0.40-0.55，实际 {grs}"
    );
    assert!(
        (0.42..=0.58).contains(&ds),
        "dirt 应≈0.5，实际 {ds}"
    );
    assert!(gs < ts && grs < ts && ds < ts, "非铺装不应高于沥青");
    assert!(grs < gs && ds < gs, "砾石应高于草地/泥地");
    assert!(cs < 0.1, "零抓地表面应接近 0，实际 {cs}");
}

#[test]
fn all_surface_map_rows_are_finite_and_not_above_tarmac() {
    // 直接用 surface-map.json 的典型数值覆盖（无资产环境也能跑）。
    let rows = [
        // name, grip, fm, rough, onRoad
        ("TARMAC", 1.0, 0.6, false, true),
        ("GRAVEL", 1.5, 0.8, true, false),
        ("GRASS", 0.9, 0.4, true, false),
        ("DIRT", 0.8, 0.4, false, false),
        ("MUD", 0.8, 0.4, false, false),
        ("SAND", 0.8, 0.4, false, false),
        ("GRAVEL_SLOW", 0.5, 0.4, true, false),
        ("SNOW", 0.7, 0.75, false, false),
        ("ICE", 0.56, 0.75, false, false),
        ("CONCRETE", 0.0, 1.0, false, false),
    ];
    for (name, grip, fm, rough, on_road) in rows {
        let s = props(grip, fm, rough, on_road).grip_scale();
        assert!(s.is_finite(), "{name} 非有限");
        assert!(s >= 0.0 && s <= 1.0, "{name} 越过沥青上限: {s}");
        if name != "TARMAC" && name != "CONCRETE" {
            assert!(s < 1.0, "{name} 不应高于 tarmac: {s}");
        }
    }
}
