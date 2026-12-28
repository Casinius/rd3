//! 轮心定位验收：97 个 GLB / 66 台车，每台都要有 4 个自洽的轮心。
//!
//! 判定口径（`tuning::wheel_centers_local`）：
//! * 前两组 `[FL,FR]` 在前轴（z 大），后两组 `[RL,RR]` 在后轴；
//! * 同轴左右 |x| 一致（3 cm 内，因为左右轮组 primitive 的 x 偏心不同）；
//! * 轴距 = z_front - z_rear，与物理 `wheelbase_mm` 的偏差分布只统计不硬卡
//!   ——`wheelbase_mm` 列对 18/66 台车本来就是错的，几何值才是真值。

use rd3_core::assets::AssetRoot;
use rd3_core::sim::Vehicle;

fn root() -> AssetRoot {
    AssetRoot::from_env()
}

/// 物理轮位与视觉轮心必须同源：x/z 一致（±3cm），防两边各算各的。
/// 物理 `wheel_positions` 与 `wheel_centers` 都走 `derive_with_body`，
/// 输入完全一致时 x 应逐槽相等、z 逐槽相等（y 坐标系不同，不比）。
#[test]
fn physics_wheel_x_matches_visual_centers() {
    let root = root();
    let top = root.top().expect("manifest");
    let mut checked = 0usize;
    let mut worst_x = 0.0f32;
    let mut worst_z = 0.0f32;
    let mut worst_id = String::new();

    for car in &top.cars {
        let Some(centers) = root.wheel_centers(&car.car_id).expect("wheel_centers") else {
            continue;
        };
        let car_data = root.car(&car.car_id).expect("car");
        let wheel = root.wheel_geometry(&car.car_id).ok().flatten();
        let body_dims = root.body_dims(&car.car_id).ok().flatten();
        let axle_z = root.axle_z_positions(&car.car_id).ok().flatten();
        // 与 rd3-app `PlayerCar::spawn_on_track` 完全相同的构造路径
        let vehicle = rd3_core::support::vehicle_with_wheel_and_body(
            &car_data,
            wheel,
            body_dims.map(|d| d.0),
            axle_z,
            body_dims,
        );
        for (i, c) in centers.iter().enumerate() {
            let p = vehicle.params().wheel_positions[i];
            let dx = (p.x.abs() - c.x.abs()).abs();
            let dz = (p.z - c.z).abs();
            if dx > worst_x {
                worst_x = dx;
                worst_id = car.car_id.clone();
            }
            if dz > worst_z {
                worst_z = dz;
            }
            assert!(
                dx <= 0.03,
                "{} W{} 物理|x|={:.3} vs 视觉|x|={:.3} 差 {:.3}m",
                car.car_id,
                i,
                p.x.abs(),
                c.x.abs(),
                dx
            );
            assert!(
                dz <= 0.01,
                "{} W{} 物理z={:.3} vs 视觉z={:.3}",
                car.car_id,
                i,
                p.z,
                c.z
            );
        }
        checked += 1;
    }
    println!(
        "物理 vs 视觉轮位：{checked} 台车一致；最大 |Δx|={worst_x:.4}m（{}）最大 |Δz|={worst_z:.4}m",
        worst_id
    );
    assert!(checked > 0);
}

#[test]
fn wheel_centers_cover_full_fleet() {
    let root = root();
    let top = root.top().expect("manifest");
    let mut ok = 0usize;
    let mut failed = Vec::new();
    let mut geom_vs_phys_over_5cm = 0usize;
    let mut used_axle_fallback = 0usize;
    let mut max_dev = 0.0f32;
    let mut devs: Vec<(String, f32)> = Vec::new();

    for car in &top.cars {
        // 几何轴距是否存在（决定走没走 fallback）
        let has_arch = root.axle_z_positions(&car.car_id).ok().flatten().is_some();
        if !has_arch {
            used_axle_fallback += 1;
        }
        let Some(centers) = root.wheel_centers(&car.car_id).expect("wheel_centers") else {
            failed.push(car.car_id.clone());
            continue;
        };
        ok += 1;

        let [fl, fr, rl, rr] = centers;
        // 前轴在前（+Z 车头），后轴在后
        assert!(
            fl.z > rl.z && fr.z > rr.z,
            "{} 前后轴 z 顺序错: FL.z={:.3} RL.z={:.3}",
            car.car_id,
            fl.z,
            rl.z
        );
        assert!(
            (fl.z - fr.z).abs() < 1e-4 && (rl.z - rr.z).abs() < 1e-4,
            "{} 同轴两轮 z 不一致",
            car.car_id
        );
        // 左右 |x| 一致（3 cm 容差：左右轮组 primitive 的 x 偏心不同）
        assert!(
            (fl.x.abs() - fr.x.abs()).abs() <= 0.03,
            "{} 前轴 |x| 不一致: FL={:.3} FR={:.3}",
            car.car_id,
            fl.x,
            fr.x
        );
        assert!(
            (rl.x.abs() - rr.x.abs()).abs() <= 0.03,
            "{} 后轴 |x| 不一致: RL={:.3} RR={:.3}",
            car.car_id,
            rl.x,
            rr.x
        );
        // 左右异号（除非偏心把符号吃掉——|cx| 都≈0 的车型允许同号但 |x| 要相等）
        assert!(
            fl.x.signum() != fr.x.signum() || fl.x.abs() < 0.05,
            "{} 前轴左右同号: FL.x={:.3} FR.x={:.3}",
            car.car_id,
            fl.x,
            fr.x
        );
        // y 合理性：轮心在 GLB 原点（离地 ride_height）上方一小段
        for (i, c) in centers.iter().enumerate() {
            assert!(
                c.y > -0.6 && c.y < 1.2,
                "{} W{} y={:.3} 超出合理范围",
                car.car_id,
                i,
                c.y
            );
        }

        // 几何轴距 vs 物理 wheelbase_mm 的偏差统计
        if let Ok(car_data) = root.car(&car.car_id)
            && let Some(wb_mm) = car_data.active_mech().wheelbase_mm
        {
            let geom_wb = fl.z - rl.z;
            let dev = (geom_wb - wb_mm / 1000.0).abs();
            devs.push((car.car_id.clone(), dev));
            if dev > 0.05 {
                geom_vs_phys_over_5cm += 1;
            }
            if dev > max_dev {
                max_dev = dev;
            }
        }
    }

    devs.sort_by(|a, b| b.1.total_cmp(&a.1));
    println!(
        "轮心: {ok}/{} 台车成功（失败 {failed:?}）；轮拱几何可用 {}/{}，退回轴距对半分 {}",
        top.cars.len(),
        top.cars.len() - used_axle_fallback,
        top.cars.len(),
        used_axle_fallback
    );
    println!(
        "几何轴距 vs wheelbase_mm：偏差 >5cm 的 {} 台，最大 {:.3} m",
        geom_vs_phys_over_5cm, max_dev
    );
    for (id, d) in devs.iter().take(10) {
        println!("  {id}: 偏差 {d:.3} m");
    }
    assert_eq!(ok, top.cars.len(), "有车算不出轮心: {failed:?}");
}

#[test]
fn wheel_centers_45gt_arch_positions() {
    let root = root();
    let centers = root
        .wheel_centers("45gt")
        .expect("wheel_centers")
        .expect("45gt 应有轮心");
    let [fl, fr, rl, rr] = centers;
    // 45gt 轮拱开口实测：前轴 z≈+1.35，后轴 z≈-0.95（几何真值，
    // 与 wheelbase_mm=2360mm 的 2.30m 轴距一致）
    println!("45gt centers: FL={fl:?} FR={fr:?} RL={rl:?} RR={rr:?}");
    assert!(
        (fl.z - 1.35).abs() < 0.15,
        "45gt 前轴 z={:.3} 应≈+1.35",
        fl.z
    );
    assert!(
        (rl.z - (-0.95)).abs() < 0.15,
        "45gt 后轴 z={:.3} 应≈-0.95",
        rl.z
    );
    // 同轴左右 |x| 一致（3 cm）
    assert!((fl.x.abs() - fr.x.abs()).abs() <= 0.03);
    assert!((rl.x.abs() - rr.x.abs()).abs() <= 0.03);
    // 前后轴 |x| 也应接近（45gt 四轮同距）
    assert!((fl.x.abs() - rl.x.abs()).abs() <= 0.10);
}
