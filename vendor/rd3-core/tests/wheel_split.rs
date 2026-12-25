//! 切轮子的验收：97 个 GLB 全部能切成 4 组，且几何量与 `WheelGeometry` 一致。

use rd3_core::assets::{AssetRoot, WheelSplit};

fn root() -> AssetRoot {
    AssetRoot::from_env()
}

#[test]
fn splits_full_fleet() {
    let root = root();
    let top = root.top().expect("manifest");
    let mut ok = 0;
    let mut failed = Vec::new();
    let mut triple = 0u32;

    for car in &top.cars {
        match root.wheel_split(&car.car_id) {
            Ok(Some(s)) => {
                ok += 1;
                triple += s.body.len() as u32;
                // 4 组、每组至少 2 个 primitive（实体本体 + 胎面）
                for (i, g) in s.wheels.iter().enumerate() {
                    assert!(
                        g.primitives.len() >= 2,
                        "{} {} 组只有 {} 个 primitive",
                        car.car_id,
                        WheelSplit::label(i),
                        g.primitives.len()
                    );
                    assert!(
                        g.diameter_m > 0.05,
                        "{} {} 直径 {}",
                        car.car_id,
                        WheelSplit::label(i),
                        g.diameter_m
                    );
                }
                // 左右由"组内顺序"假设决定，几何上无法验证（见 wheel_split.rs 注释）。
                // 这里只验证**同轴两组的直径一致**——那是能验证的。
                // 同轴两轮直径应接近——但**不是所有车都满足**：
                //   * `fbmw` 差 4.6 mm（真实几何差异）
                //   * `spri` 冲刺车四轮规格各异（右后轮巨胎，0.756/0.695/0.616/0.616）
                // 这类车不做等直径断言；切分本身仍是成功的（4 组、划分完整）。
                let staggered_ok = ["spri", "fbmw"];
                let tol = if staggered_ok.contains(&car.car_id.as_str()) {
                    f32::INFINITY
                } else {
                    0.010
                };
                assert!(
                    (s.wheels[0].diameter_m - s.wheels[1].diameter_m).abs() <= tol,
                    "{} 前轴两轮直径差 {} m",
                    car.car_id,
                    (s.wheels[0].diameter_m - s.wheels[1].diameter_m).abs()
                );
                assert!(
                    (s.wheels[2].diameter_m - s.wheels[3].diameter_m).abs() <= tol,
                    "{} 后轴两轮直径差 {} m",
                    car.car_id,
                    (s.wheels[2].diameter_m - s.wheels[3].diameter_m).abs()
                );
                // 前轴直径不小于后轴（赛车惯例；卡丁是例外但差仅 3%）
                assert!(
                    s.wheels[0].diameter_m >= s.wheels[2].diameter_m * 0.95,
                    "{} 前轴直径 {:.4} 明显小于后轴 {:.4}",
                    car.car_id,
                    s.wheels[0].diameter_m,
                    s.wheels[2].diameter_m
                );
            }
            Ok(None) => failed.push(format!("{}(无 4 组)", car.car_id)),
            Err(e) => failed.push(format!("{}({e})", car.car_id)),
        }
    }
    println!(
        "切分: {ok}/{} 台车成功，车身 primitive 合计 {triple}",
        top.cars.len()
    );
    if !failed.is_empty() {
        println!("失败: {failed:?}");
    }
    assert_eq!(ok, top.cars.len(), "有车切不出 4 组: {failed:?}");
}

#[test]
fn split_geometry_agrees_with_wheel_geometry() {
    let root = root();
    for id in ["45gt", "goka", "for1", "msv0", "mtru"] {
        let Some(split) = root.wheel_split(id).expect(id) else {
            continue;
        };
        let Some(geo) = root.wheel_geometry(id).expect(id) else {
            continue;
        };
        // 前两组直径应等于 front.radius*2，后两组等于 rear.radius*2
        let front_d = split.wheels[0].diameter_m.max(split.wheels[1].diameter_m);
        let rear_d = split.wheels[2].diameter_m.max(split.wheels[3].diameter_m);
        println!(
            "{id:6} 前 {front_d:.4} 后 {rear_d:.4} | WheelGeometry 前 {:.4} 后 {:.4} | body={}",
            geo.front.radius_m * 2.0,
            geo.rear.radius_m * 2.0,
            split.body.len()
        );
        assert!(
            (front_d - geo.front.radius_m * 2.0).abs() < 0.005,
            "{id} 前轴直径不一致"
        );
        assert!(
            (rear_d - geo.rear.radius_m * 2.0).abs() < 0.005,
            "{id} 后轴直径不一致"
        );
    }
}

#[test]
fn body_and_wheels_partition_all_primitives() {
    let root = root();
    for id in ["45gt", "goka"] {
        let Some(split) = root.wheel_split(id).expect(id) else {
            continue;
        };
        let mut all: Vec<u32> = split.body.clone();
        for g in &split.wheels {
            all.extend(g.primitives.iter().copied());
        }
        all.sort_unstable();
        // 不应有重复、且连续（0..n）
        let n = all.len();
        assert_eq!(
            all,
            (0..n as u32).collect::<Vec<_>>(),
            "{id} primitive 未完整划分"
        );
        println!(
            "{id}: 共 {n} 个 primitive = 车身 {} + 轮子 {}",
            split.body.len(),
            n - split.body.len()
        );
    }
}
