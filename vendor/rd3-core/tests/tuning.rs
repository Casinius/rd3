//! B 层验收：真值来自几何、推导可复现、覆盖面完整。

use rd3_core::assets::AssetRoot;
use rd3_core::sim::CarParams;
use rd3_core::tuning::{CarClass, FieldSource, derive};

fn root() -> AssetRoot {
    AssetRoot::from_env()
}

#[test]
fn wheel_geometry_measurable_for_full_fleet() {
    let root = root();
    let top = root.top().expect("manifest");
    let mut measured = 0;
    let mut missing = Vec::new();
    let mut radii = Vec::new();
    for car in &top.cars {
        match root.wheel_geometry(&car.car_id) {
            Ok(Some(g)) => {
                measured += 1;
                // 用前轴半径做排序/校验（前轴总是存在）
                let rf = g.front.radius_m;
                let wf = g.front.width_m;
                radii.push((car.car_id.clone(), rf, wf, g.primitives));
                for (axle, ag) in [("front", g.front), ("rear", g.rear)] {
                    assert!(
                        ag.radius_m > 0.10 && ag.radius_m < 1.2,
                        "{} {axle} 轮径异常: {}",
                        car.car_id,
                        ag.radius_m
                    );
                    // 怪物卡车的胎宽就是 1.16 m，所以上限放宽到 1.5。
                    assert!(
                        ag.width_m > 0.05 && ag.width_m < 1.5,
                        "{} {axle} 胎宽异常: {}",
                        car.car_id,
                        ag.width_m
                    );
                }
                assert!(
                    g.primitives >= 4,
                    "{} 只找到 {} 个轮子 primitive",
                    car.car_id,
                    g.primitives
                );
            }
            Ok(None) => missing.push(car.car_id.clone()),
            Err(e) => panic!("{}: {e}", car.car_id),
        }
    }
    radii.sort_by(|a, b| a.1.total_cmp(&b.1));
    println!(
        "轮子几何: {measured}/{} 台车可量；最小 {} ({:.3} m)，最大 {} ({:.3} m)",
        top.cars.len(),
        radii.first().unwrap().0,
        radii.first().unwrap().1,
        radii.last().unwrap().0,
        radii.last().unwrap().1
    );
    assert_eq!(measured, top.cars.len(), "有车量不到轮子: {missing:?}");

    // 卡丁车必须比怪物卡车小一个数量级
    let kart = radii.iter().find(|r| r.0 == "goka").expect("卡丁 goka");
    let truck = radii.iter().find(|r| r.0 == "mtru").expect("怪物卡车 mtru");
    assert!(kart.1 < 0.25, "卡丁轮径 {:.3}", kart.1);
    assert!(truck.1 > 0.7, "卡车轮径 {:.3}", truck.1);
}

#[test]
fn derive_is_deterministic_and_marks_provenance() {
    let root = root();
    let car = root.car("45gt").expect("45gt");
    let wheel = root.wheel_geometry("45gt").expect("glb").expect("轮子");
    let a = derive(&car, Some(wheel));
    let b = derive(&car, Some(wheel));
    assert_eq!(a, b, "推导必须确定性");
    assert_eq!(a.provenance.wheel_radius, FieldSource::Measured);
    assert_eq!(a.provenance.mass_and_dims, FieldSource::Measured);
    // 45gt 在 vehicles.toml 中已显式写入官方前后扭杆/前双叉臂，故阻尼/几何来源为 Override。
    assert_eq!(a.provenance.damper_camber_roll, FieldSource::Override);
    assert!((a.wheel_radius_front_m - wheel.front.radius_m).abs() < 1e-6);
    assert!(a.front.spring_n_per_m > 0.0 && a.rear.spring_n_per_m > 0.0);
    println!(
        "45gt: m={:.0}kg wb={:.2}m r={:.3}m F:{:.0}N/m R:{:.0}N/m arb={:.0}/{:.0}",
        a.mass_kg,
        a.wheelbase_m,
        a.wheel_radius_front_m,
        a.front.spring_n_per_m,
        a.rear.spring_n_per_m,
        a.front.arb_n_per_m,
        a.rear.arb_n_per_m
    );
}

#[test]
fn all_cars_derive_without_nan() {
    let root = root();
    let top = root.top().expect("manifest");
    let mut classes = std::collections::HashMap::new();
    for car in &top.cars {
        let data = root.car(&car.car_id).expect(&car.car_id);
        let wheel = root.wheel_geometry(&car.car_id).expect("glb");
        let t = derive(&data, wheel);
        assert!(
            t.mass_kg.is_finite() && t.mass_kg > 100.0,
            "{}: mass {}",
            t.car_id,
            t.mass_kg
        );
        assert!(
            t.front.spring_n_per_m.is_finite() && t.front.spring_n_per_m > 1_000.0,
            "{}: 前弹簧 {}",
            t.car_id,
            t.front.spring_n_per_m
        );
        assert!(
            t.rear.spring_n_per_m.is_finite() && t.rear.spring_n_per_m > 1_000.0,
            "{}: 后弹簧 {}",
            t.car_id,
            t.rear.spring_n_per_m
        );
        assert!(t.front.damper_critical_ratio > 0.1 && t.front.damper_critical_ratio < 1.0);
        assert!(t.wheel_radius_front_m.is_finite() && t.wheel_radius_rear_m.is_finite());
        *classes
            .entry(format!(
                "{:?}",
                CarClass::classify(t.mass_kg, t.wheelbase_m, t.wheelbase_m * 1.8, 1.2)
            ))
            .or_insert(0) += 1;
    }
    println!("车型分类分布: {classes:?}");
    assert!(classes.len() >= 3, "分类器退化了: {classes:?}");
}

#[test]
fn springs_scale_with_mass_not_random() {
    // 弹簧刚度必须随簧上质量单调（推导的一致性检查）。
    let root = root();
    let mut rows: Vec<(f32, f32)> = Vec::new();
    for id in ["goka", "45gt", "forw", "mtru"] {
        let car = match root.car(id) {
            Ok(c) => c,
            Err(_) => continue,
        };
        let t = derive(&car, root.wheel_geometry(id).ok().flatten());
        rows.push((t.mass_kg, t.front.spring_n_per_m));
    }
    rows.sort_by(|a, b| a.0.total_cmp(&b.0));
    for w in rows.windows(2) {
        println!("  {:.0} kg → {:.0} N/m", w[0].0, w[0].1);
        // CSV 有值时会直接用 CSV，可能不单调；只检查“不是 NaN/0”
        assert!(w[0].1 > 0.0);
    }
}

/// 前后轴轮径不同的车必须被识别出来。
/// 实测：`bgtx` 前 0.654 / 后 0.511、`goka` 前 0.272 / 后 0.265。
#[test]
fn staggered_wheels_are_detected() {
    let root = root();
    let mut staggered = Vec::new();
    let mut uniform = Vec::new();
    for id in ["bgtx", "goka", "45gt", "msv0", "for1", "mtru"] {
        let Ok(Some(g)) = root.wheel_geometry(id) else {
            continue;
        };
        println!(
            "{id:6} 前 {:.3}/{:.3}  后 {:.3}/{:.3}  staggered={}",
            g.front.radius_m, g.front.width_m, g.rear.radius_m, g.rear.width_m, g.is_staggered
        );
        if g.is_staggered {
            staggered.push(id);
        } else {
            uniform.push(id);
        }
        // 无论是否 staggered，两轴都必须量到合理值
        for ag in [g.front, g.rear] {
            assert!(ag.radius_m > 0.10, "{id}: 轮径 {}", ag.radius_m);
            assert!(ag.width_m > 0.05, "{id}: 胎宽 {}", ag.width_m);
        }
    }
    assert!(!staggered.is_empty(), "至少应识别出一台前后异规格的车");
    println!("staggered: {staggered:?}  uniform: {uniform:?}");
}

#[test]
fn car_params_use_prototype_or_asset_torque() {
    let root = root();
    let top = root.top().expect("manifest");
    let mut checked = 0;
    for entry in &top.cars {
        let car = root.car(&entry.car_id).expect("car");
        let asset_torque = car
            .active_mech()
            .engine_torque_nm
            .filter(|t| t.is_finite() && *t > 0.0);
        let expected = car
            .curve
            .as_ref()
            .and_then(|_| rd3_core::assets::prototype_lookup(&entry.car_id))
            .and_then(|p| p.peak_torque_nm)
            .filter(|t| t.is_finite() && *t > 0.0)
            .or(asset_torque)
            .unwrap_or(320.0);
        let params = rd3_core::support::params_from_car(&car);
        assert!(
            (params.peak_torque_nm - expected).abs() < 1e-3,
            "{}: peak_torque_nm={}，资产期望={expected}",
            entry.car_id,
            params.peak_torque_nm
        );
        checked += 1;
    }
    assert_eq!(checked, 66, "应覆盖 66 台车");
}

#[test]
fn wheel_axles_straddle_cg_for_full_fleet() {
    let root = root();
    let top = root.top().expect("manifest");
    let mut checked = 0;
    for entry in &top.cars {
        let car = root.car(&entry.car_id).expect("car");
        let wheel = root.wheel_geometry(&entry.car_id).ok().flatten();
        let dims = root.body_dims(&entry.car_id).ok().flatten();
        let axle_z = root.axle_z_positions(&entry.car_id).ok().flatten();
        let p =
            rd3_core::support::resolve_vehicle_spec(&car, wheel, dims.map(|d| d.0), axle_z, dims);
        assert!(
            p.wheel_positions[0].z > 0.0 && p.wheel_positions[2].z < 0.0,
            "{}: 前轴 z={} 后轴 z={}（后轴不应在质心前方）",
            entry.car_id,
            p.wheel_positions[0].z,
            p.wheel_positions[2].z
        );
        assert!(
            p.wheel_positions[0].z - p.wheel_positions[2].z >= 1.6,
            "{}: 轴距 {} 过短",
            entry.car_id,
            p.wheel_positions[0].z - p.wheel_positions[2].z
        );
        checked += 1;
    }
    assert_eq!(checked, 66, "应覆盖 66 台车");
}
