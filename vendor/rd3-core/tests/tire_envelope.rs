//! 轮胎回转面包络（圆角胎肩）与显式 lane 权重法向接触验收测试。
//!
//! 覆盖：
//! * `shoulder_radius == 0` 与旧平直薄圆盘逐项一致（几何/载荷/稳态力，容差见断言）；
//! * 平直地面圆角胎肩：lane 载荷有限非负、平滑，且匹配解析局部半径载荷；
//! * 带 camber 的圆角胎肩：载荷向低侧胎肩平滑转移，无 NaN/负载荷；
//! * 三角形网格接触：局部包络半径生效，表面优先级/单 lane 去重保持。

use glam::{Quat, Vec3};
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::tire::{
    CarcassVertical, ContactFeature, TireEnvelopeProfile, resolve_normal_contact,
};
use rd3_core::sim::{DiscPatch, FlatGround, SUBSTEP_HZ, TireInput, Vehicle, VehicleInput};

const DT: f32 = 1.0 / SUBSTEP_HZ;
const RADIUS: f32 = 0.33;
const WIDTH: f32 = 0.25;
const SLICES: [f32; 5] = [-0.4, -0.2, 0.0, 0.2, 0.4];
const GROUND: FlatGround = FlatGround {
    height: 0.0,
    surface: 0,
};

fn carcass() -> CarcassVertical {
    // 纯弹簧、零阻尼，便于逐 lane 对照解析 `k·depth·weight`。
    CarcassVertical {
        tire_rate_n_per_m: 120_000.0,
        tire_damping_n_s_per_m: 0.0,
        preload_n: 3000.0,
        unsprung_kg: 20.0,
    }
}

fn test_car() -> CarData {
    CarData {
        car_id: "45gt".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

fn approx(actual: f32, expected: f32, rel: f32, abs: f32, label: &str) {
    let tol = expected.abs().max(1.0) * rel + abs;
    assert!(
        (actual - expected).abs() <= tol,
        "{label}: actual {actual} vs expected {expected} (tol {tol})"
    );
}

#[test]
fn flat_upright_shoulder_zero_matches_legacy_disc_and_steady_force() {
    let hub_y = 0.32f32;
    let depth = RADIUS - hub_y;
    let mut legacy = DiscPatch::new(Vec3::Y * hub_y, Vec3::X, RADIUS, WIDTH);
    legacy.ground(0.0, 0);

    let profile = TireEnvelopeProfile::new(RADIUS, WIDTH, 0.0);
    let mut rounded = DiscPatch::with_profile(Vec3::Y * hub_y, Vec3::X, profile);
    rounded.ground(0.0, 0);

    assert_eq!(legacy.hits().count(), 5);
    assert_eq!(legacy.lane_weights(), [0.2; 5]);
    for (a, b) in legacy.hits().zip(rounded.hits()) {
        assert_eq!(a.slice, b.slice);
        assert!(a.depth.is_finite() && (a.depth - b.depth).abs() < 1e-7);
        assert!((a.offset_m - b.offset_m).abs() < 1e-7);
        assert_eq!(a.feature, ContactFeature::Tread);
        assert_eq!(b.feature, ContactFeature::Tread);
    }

    let c = carcass();
    let contact = resolve_normal_contact(&legacy, &c, Vec3::ZERO);
    assert!(contact.contact);
    assert_eq!(contact.contact_samples, 5);
    // 显式权重 0.2 与旧 `depth / sample_count` 一致（浮点 1 ULP 级容差）。
    approx(contact.tire_deflection_m, depth, 1e-5, 1e-7, "deflection");
    let expected_lane = c.slice_load(depth, 0.0, 5).load_n;
    let expected_total = expected_lane * 5.0;
    approx(contact.load_n, expected_total, 1e-5, 1e-4, "total load");
    for (i, slice) in contact.slices.iter().enumerate() {
        approx(slice.load_n, expected_lane, 1e-5, 1e-4, "lane load");
        assert!(slice.load_n >= 0.0 && slice.load_n.is_finite());
        assert!((slice.offset_m - WIDTH * SLICES[i]).abs() < 1e-6);
        assert_eq!(slice.feature, ContactFeature::Tread);
    }
    // 5 等宽全接触：加权接触点水平偏移抵消、落在地面；法向为 Y。
    assert!(contact.point.length() < 1e-5, "point={:?}", contact.point);
    assert!(contact.normal.distance(Vec3::Y) < 1e-5);

    // 稳态整车横向力仍与刷子解析 oracle 一致（沿用 tire_transient 的 5% 容差）。
    let mut v = rd3_core::support::vehicle(&test_car());
    v.set_tire_shoulder_radius(0.0, 0.0);
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    let speed = 30.0f32;
    let lat = speed * 0.05;
    let mut s = *v.state();
    s.velocity = Vec3::new(lat, 0.0, speed);
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = speed / v.params().wheel_radius(i);
    }
    for _ in 0..400 {
        *v.state_mut() = s;
        v.step(&GROUND, &VehicleInput::default(), DT);
    }
    let w = v.state().wheels[0];
    assert!(w.contact);
    let sum: f32 = w.slices.iter().map(|slice| slice.load_n).sum();
    assert!((sum - w.load_n).abs() <= w.load_n * 1e-4 + 1.0);
    let expected_fy = v
        .brush()
        .steady_force(TireInput {
            v_long: speed,
            v_lat: lat,
            wheel_surface_speed: speed,
            fz: w.load_n,
            surface_mu_scale: 1.0,
            camber_rad: 0.0,
        })
        .fy;
    assert!(
        (w.force_lat_n - expected_fy).abs() <= expected_fy.abs().max(1.0) * 0.05,
        "vehicle Fy {} vs steady_force {expected_fy}",
        w.force_lat_n
    );
}

#[test]
fn flat_upright_rounded_shoulder_loads_are_smooth_analytic_and_bounded() {
    let shoulder = 0.06f32;
    let hub_y = 0.30f32;
    let profile = TireEnvelopeProfile::new(RADIUS, WIDTH, shoulder);
    let c = carcass();
    let k = c.tire_rate_n_per_m;
    let depths: [f32; 5] = std::array::from_fn(|i| profile.radius_at(WIDTH * SLICES[i]) - hub_y);
    assert!(depths.iter().all(|d| *d > 0.0));
    assert!(
        depths[0] < depths[1] && depths[0] < depths[2],
        "胎肩外侧局部半径应小于平直胎面: {depths:?}"
    );

    let mut patch = DiscPatch::with_profile(Vec3::Y * hub_y, Vec3::X, profile);
    patch.ground(0.0, 0);
    assert_eq!(patch.hits().count(), 5);
    let contact = resolve_normal_contact(&patch, &c, Vec3::ZERO);
    assert!(contact.contact && contact.contact_samples == 5);

    let mut sum = 0.0f32;
    for (i, slice) in contact.slices.iter().enumerate() {
        assert!(slice.load_n.is_finite() && slice.load_n >= 0.0);
        let expected = k * depths[i] * 0.2;
        approx(slice.load_n, expected, 1e-5, 1e-4, "weighted lane load");
        sum += slice.load_n;
        let expected_feature = if i == 0 || i == 4 {
            ContactFeature::Shoulder
        } else {
            ContactFeature::Tread
        };
        assert_eq!(slice.feature, expected_feature, "lane {i}");
    }
    let analytic: f32 = depths.iter().map(|d| k * d * 0.2).sum();
    approx(sum, analytic, 1e-5, 1e-3, "rounded total load");
    assert!(contact.point.is_finite() && contact.normal.is_finite());
    assert!(contact.normal.length() > 0.99);

    // 与同穿透深度的常半径薄圆盘相比，总载荷差值应等于圆角胎肩减少的局部半径贡献。
    let flat_total = k * (RADIUS - hub_y);
    let expected_drop = k * 0.2 * 2.0 * ((RADIUS - hub_y) - depths[0]);
    approx(flat_total - sum, expected_drop, 1e-5, 1e-3, "shoulder drop");
    assert!(flat_total > sum + 1.0);

    // 小步抬高轮心：总载荷有限、非负、单调平滑下降（无不连续跳变）。
    let mut prev_total = f32::INFINITY;
    for step in 0..=60 {
        let height = 0.285 + 0.0005 * step as f32;
        let mut p = DiscPatch::with_profile(Vec3::Y * height, Vec3::X, profile);
        p.ground(0.0, 0);
        let ct = resolve_normal_contact(&p, &c, Vec3::ZERO);
        assert!(ct.load_n.is_finite() && ct.load_n >= 0.0);
        for slice in ct.slices.iter() {
            assert!(slice.load_n.is_finite() && slice.load_n >= 0.0);
        }
        assert!(
            ct.load_n <= prev_total + 1e-2,
            "载荷应随轮心抬高单调下降: {prev_total} -> {} @ {height}",
            ct.load_n
        );
        prev_total = ct.load_n;
    }
}

#[test]
fn cambered_rounded_shoulder_transfers_load_to_shoulder_without_nan() {
    let profile = TireEnvelopeProfile::new(RADIUS, WIDTH, 0.06);
    let c = carcass();
    let hub_y = 0.295f32;
    let camber = 0.08f32;
    let axis = Quat::from_rotation_z(camber) * Vec3::X;
    let mut patch = DiscPatch::with_profile(Vec3::Y * hub_y, axis, profile);
    patch.ground(0.0, 0);
    let contact = resolve_normal_contact(&patch, &c, Vec3::ZERO);
    assert!(contact.contact);
    assert!(
        contact.contact_samples >= 4,
        "{} hits",
        contact.contact_samples
    );

    for slice in contact.slices.iter() {
        assert!(slice.load_n.is_finite() && slice.load_n >= 0.0);
        if slice.load_n > 0.0 {
            assert!(slice.point.is_finite() && slice.normal.is_finite());
            assert!((slice.normal.length() - 1.0).abs() < 1e-4);
            assert!(slice.normal.y > 0.5);
            assert!(slice.point.y.abs() < 1e-4, "point={:?}", slice.point);
        }
    }
    assert!(contact.point.is_finite() && contact.normal.is_finite());
    assert!((contact.normal.length() - 1.0).abs() < 1e-4);
    assert!(contact.load_n.is_finite() && contact.load_n > 0.0);

    // +camber 让 -offset 侧更低 → 左侧载荷大于右侧；外侧胎肩低侧也被压得更重。
    let left: f32 = contact.slices[0..2].iter().map(|s| s.load_n).sum();
    let right: f32 = contact.slices[3..5].iter().map(|s| s.load_n).sum();
    assert!(left > right + 1.0, "left={left} right={right}");
    assert!(
        contact.slices[0].load_n > contact.slices[4].load_n + 0.1,
        "低侧胎肩 {} 应高于高侧 {}",
        contact.slices[0].load_n,
        contact.slices[4].load_n
    );

    // 扫描 camber 符号：载荷始终有限非负，左右镜像在数值上对称。
    let total_for = |angle: f32| -> (f32, f32, f32) {
        let axis = Quat::from_rotation_z(angle) * Vec3::X;
        let mut p = DiscPatch::with_profile(Vec3::Y * hub_y, axis, profile);
        p.ground(0.0, 0);
        let ct = resolve_normal_contact(&p, &c, Vec3::ZERO);
        assert!(ct.load_n.is_finite() && ct.load_n >= 0.0);
        for slice in ct.slices.iter() {
            assert!(slice.load_n.is_finite() && slice.load_n >= 0.0);
            assert!(slice.point.is_finite() && slice.normal.is_finite());
        }
        let left: f32 = ct.slices[0..2].iter().map(|s| s.load_n).sum();
        let right: f32 = ct.slices[3..5].iter().map(|s| s.load_n).sum();
        (ct.load_n, left, right)
    };
    let (total_pos, left_pos, right_pos) = total_for(camber);
    let (total_neg, left_neg, right_neg) = total_for(-camber);
    approx(total_pos, total_neg, 1e-4, 1e-2, "mirror total");
    assert!(left_pos > right_pos);
    assert!(right_neg > left_neg);
    approx(left_pos, right_neg, 1e-3, 1e-2, "mirror left/right");
}

fn quad_triangles(y: f32) -> [[Vec3; 3]; 2] {
    let a = Vec3::new(-1.0, y, -1.0);
    let b = Vec3::new(1.0, y, -1.0);
    let c = Vec3::new(1.0, y, 1.0);
    let d = Vec3::new(-1.0, y, 1.0);
    [[a, b, c], [a, c, d]]
}

#[test]
fn triangle_contact_uses_local_radius_and_preserves_priority_and_no_double_count() {
    let profile = TireEnvelopeProfile::new(RADIUS, WIDTH, 0.06);
    let hub_y = 0.30f32;
    let c = carcass();
    let mut patch = DiscPatch::with_profile(Vec3::Y * hub_y, Vec3::X, profile);
    let tarmac = quad_triangles(0.0);
    for tri in tarmac {
        patch.triangle_with_priority(tri, 0, 1);
    }
    assert_eq!(patch.hits().count(), 5);

    // 同一批三角形再查询一次不能产生重复 lane。
    for tri in tarmac {
        patch.triangle_with_priority(tri, 0, 1);
    }
    assert_eq!(patch.hits().count(), 5);

    let hits: Vec<_> = patch.hits().copied().collect();
    for (i, hit) in hits.iter().enumerate() {
        assert_eq!(hit.slice as usize, i);
        let expected_depth = profile.radius_at(WIDTH * SLICES[i]) - hub_y;
        assert!(
            (hit.depth - expected_depth).abs() < 1e-4,
            "lane {i}: depth {} vs local-radius depth {expected_depth}",
            hit.depth
        );
        assert_eq!(hit.surface, 0);
        let expected_feature = if i == 0 || i == 4 {
            ContactFeature::Shoulder
        } else {
            ContactFeature::Tread
        };
        assert_eq!(hit.feature, expected_feature, "lane {i}");
    }
    // 外侧 lane 深度显著小于中心 lane，证明使用了局部包络半径而非全局半径。
    assert!(hits[0].depth + 0.005 < hits[2].depth);

    // 薄草皮（高 1 cm，低优先级）不应盖过 on-road TARMAC。
    for tri in quad_triangles(0.01) {
        patch.triangle_with_priority(tri, 2, 0);
    }
    assert_eq!(patch.hits().count(), 5);
    for hit in patch.hits() {
        assert_eq!(hit.surface, 0, "薄草皮不应盖过 TARMAC priority: {hit:?}");
    }

    // 反向记录顺序：草皮先记录、TARMAC 后记录，高优先级仍应胜出。
    let mut reversed = DiscPatch::with_profile(Vec3::Y * hub_y, Vec3::X, profile);
    for tri in quad_triangles(0.01) {
        reversed.triangle_with_priority(tri, 2, 0);
    }
    for tri in quad_triangles(0.0) {
        reversed.triangle_with_priority(tri, 0, 1);
    }
    assert_eq!(reversed.hits().count(), 5);
    assert!(reversed.hits().all(|h| h.surface == 0));

    let contact = resolve_normal_contact(&patch, &c, Vec3::ZERO);
    assert!(contact.contact && contact.load_n > 0.0);
    assert!(contact.slices[0].feature == ContactFeature::Shoulder);
    assert!(contact.slices[2].feature == ContactFeature::Tread);
}
