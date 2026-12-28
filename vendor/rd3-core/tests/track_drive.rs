//! 在**真实赛道**上开车的集成验证（无渲染）。
//! 这是“根本目标”的最小证据：车能在这条赛道上跑起来，且路面会生效。

use glam::Vec3;
use rd3_core::assets::AssetRoot;
use rd3_core::sim::{Vehicle, VehicleInput};

const DT: f32 = 1.0 / 1000.0;

#[test]
fn car_drives_on_real_track() {
    let root = AssetRoot::from_env();
    let track = root.track("uk11/rai").expect("uk11/rai");
    let car = root.car("45gt").expect("45gt");
    let wheel = root.wheel_geometry("45gt").expect("glb");
    let mut v = rd3_core::support::vehicle_with_wheel(&car, wheel);

    // 起跑点选择：要一块朝上的 TARMAC，且**周围 6 m 内仍是 TARMAC**，
    // 否则一起步就冲出路面掉进草地（uk11/rai 的 TARMAC 只占 16%）。
    let is_tarmac_at = |p: glam::Vec3| -> bool {
        track
            .raycast(p + Vec3::Y * 40.0, Vec3::NEG_Y, 80.0)
            .map(|h| track.surfaces.name(h.surface) == "TARMAC")
            .unwrap_or(false)
    };

    let (start, dir) = track
        .collision
        .tri_surface
        .iter()
        .enumerate()
        .filter_map(|(i, &s)| {
            if track.surfaces.name(s) != "TARMAC" {
                return None;
            }
            let [a, b, c] = track.collision.triangle(i as u32);
            // clocksign 绕序，法线取反
            let n = (c - a).cross(b - a).normalize_or_zero();
            if n.y <= 0.95 {
                return None;
            }
            let centroid = (a + b + c) / 3.0;
            // 检查四个方向 6 m 仍是柏油
            let clear = [
                Vec3::X * 6.0,
                Vec3::NEG_X * 6.0,
                Vec3::Z * 6.0,
                Vec3::NEG_Z * 6.0,
            ]
            .iter()
            .all(|d| is_tarmac_at(centroid + *d));
            if !clear || !is_tarmac_at(centroid) {
                return None;
            }
            let edge = (b - a).normalize_or_zero();
            Some((centroid, edge))
        })
        .next()
        .expect("赛道里应有一段足够宽的 TARMAC");

    let yaw = dir.z.atan2(dir.x);
    v.place(start + Vec3::Y * 1.2, yaw);
    println!("起跑点 {:?} 朝向 {:.2} rad", start, yaw);

    // 先落地
    for _ in 0..2000 {
        v.step(&track, &VehicleInput::default(), DT);
    }
    let landed = v.state().position;
    println!(
        "落地: {:?} y={:.3} 路面={} 四轮接触={}",
        landed,
        landed.y,
        track.surfaces.name(v.state().surface),
        v.state().wheels.iter().all(|w| w.contact)
    );
    assert!(
        v.state().wheels.iter().all(|w| w.contact),
        "落地后四轮应接触"
    );
    assert!(landed.y > 0.0, "落地高度异常");

    // 全油门 15 秒
    let input = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    let mut max_speed = 0.0f32;
    let mut surfaces = std::collections::BTreeSet::new();
    for i in 0..15_000 {
        v.step(&track, &input, DT);
        max_speed = max_speed.max(v.state().speed_mps);
        surfaces.insert(track.surfaces.name(v.state().surface).to_string());
        if i % 3000 == 0 {
            let s = v.state();
            println!(
                "t={:4.1}s v={:6.1}km/h 挡{} pos=({:.0},{:.1},{:.0}) 路面={} y={:.2}",
                i as f32 / 1000.0,
                s.speed_mps * 3.6,
                s.gear,
                s.position.x,
                s.position.y,
                s.position.z,
                track.surfaces.name(s.surface),
                s.position.y
            );
        }
    }
    let travelled = (v.state().position - landed).length();
    println!(
        "15s 后: 最高 {:.1} km/h, 位移 {:.0} m, 经过路面 {surfaces:?}",
        max_speed * 3.6,
        travelled
    );
    assert!(
        max_speed * 3.6 > 20.0,
        "15 秒内应加速到 20 km/h 以上，实测 {:.1}",
        max_speed * 3.6
    );
    // 碰撞网格只覆盖可行驶区域：全油门直行 15 秒必然冲出赛道掉下去。
    // 这不是 bug，而是“世界边界”的真实含义——物理必须能报告脱离，而不是积分到 NaN。
    if v.is_out_of_world() {
        println!("已冲出赛道边界（预期行为），验证 respawn 可恢复");
        v.respawn(landed, yaw);
        assert!(v.state().position.is_finite(), "respawn 后位置应有效");
        assert!(v.state().speed_mps < 1e-3, "respawn 后应静止");
    } else {
        assert!(v.state().position.is_finite());
    }
}

/// 车要能转向：给定固定转向跑一段，航向必须真的改变，且横向加速度在附着范围内。
#[test]
fn car_can_turn_on_real_track() {
    let root = AssetRoot::from_env();
    let car = root.car("45gt").expect("45gt");
    let wheel = root.wheel_geometry("45gt").expect("glb");
    let mut v = rd3_core::support::vehicle_with_wheel(&car, wheel);

    // 用真实资产造的车 + 平坦地面（等效 TARMAC）
    let track = rd3_core::sim::FlatGround {
        height: 0.0,
        surface: 0,
    };
    v.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    for _ in 0..2000 {
        v.step(&track, &VehicleInput::default(), DT);
    }
    let yaw0 = v.state().rotation.to_euler(glam::EulerRot::YXZ).0;

    // 加速 + 持续右转（steer 正 = 右转）
    let mut peak_lat = 0.0f32;
    for i in 0..6000 {
        let input = VehicleInput {
            throttle: 0.5,
            steer: if i > 1500 { 0.5 } else { 0.0 },
            ..Default::default()
        };
        let before = v.state().velocity;
        v.step(&track, &input, DT);
        if i > 3000 {
            let dv = (v.state().velocity - before) / DT;
            let dir = v.state().velocity.normalize_or(Vec3::Z);
            peak_lat = peak_lat.max((dv - dir * dv.dot(dir)).length());
        }
    }
    let yaw1 = v.state().rotation.to_euler(glam::EulerRot::YXZ).0;
    let turned = (yaw1 - yaw0).abs();
    println!(
        "转向测试: 航向变化 {:.1}°, 峰值横向 {:.2} m/s² ({:.2} g)",
        turned.to_degrees(),
        peak_lat,
        peak_lat / 9.81
    );
    assert!(turned > 0.2, "车几乎没转向: {turned} rad");
    // 横向加速度应该落在附着上限附近（撞击/爬墙会远超 μ·g，那是碰撞不是转弯）
    assert!(
        peak_lat.is_finite() && peak_lat < 25.0,
        "横向加速度异常（可能撞墙）: {peak_lat} m/s²"
    );
    assert!(v.state().position.is_finite());
}
