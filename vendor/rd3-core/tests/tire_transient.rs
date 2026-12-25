//! 瞬态 contact-patch brush 的回归测试。
//!
//! 这些测试锁住 P0 的三件事：稳态力与纯滑移 brush 一致、松弛长度按 `L/v` 收敛、
//! 轻载不再被 `mu_peak` 限幅。它们不验证赛道手感，只验证模型自洽。
use glam::Vec3;
use rd3_core::{
    assets::{AssetRoot, CarData, Mech, MechFile},
    geom::Hit,
    sim::{DiscPatch, FlatGround, SUBSTEP_HZ, SurfaceProbe, Vehicle, VehicleInput},
};

const DT: f32 = 1.0 / SUBSTEP_HZ;
const SPEED: f32 = 30.0;
const GROUND: FlatGround = FlatGround {
    height: 0.0,
    surface: 0,
};

/// `45gt` 的光头胎档案 + 1200 kg 测试质量：μ_peak 1.85，L 0.12 m。
fn slick_vehicle() -> Vehicle {
    let car = CarData {
        car_id: "45gt".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let mut v = Vehicle::new(&car);
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    v
}

/// 把车夹在固定位姿上跑若干子步，返回左前轮的 `(Fz, Fy, slip_angle, slip_ratio)`。
///
/// 每个子步都把速度/轮速重新写回，因此轮胎始终看到同一个侧偏和纯滚动，
/// 只有轮胎内部状态（接触印迹变形）在演化。
fn rig(v: &mut Vehicle, angle_deg: f32, steps: usize) -> (f32, f32, f32, f32) {
    let mut s = *v.state();
    let angle = angle_deg.to_radians();
    s.velocity = Vec3::new(SPEED * angle.tan(), 0.0, SPEED);
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = SPEED / v.params().wheel_radius(i);
    }
    for _ in 0..steps {
        *v.state_mut() = s;
        v.step(&GROUND, &Default::default(), DT);
    }
    let w = v.state().wheels[0];
    (w.load_n, w.force_lat_n, w.slip_angle, w.slip_ratio)
}

/// 只用纵向滑移（轮速偏置）驱动，车身保持匀速，返回前左轮的切向状态。
fn rig_spin(v: &mut Vehicle, slip: f32, steps: usize) -> [f32; 2] {
    let mut s = *v.state();
    s.velocity = Vec3::new(0.0, 0.0, SPEED);
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = SPEED * (1.0 + slip) / v.params().wheel_radius(i);
    }
    for _ in 0..steps {
        *v.state_mut() = s;
        v.step(&GROUND, &Default::default(), DT);
    }
    v.tire_patch_deflection(0)
}

/// 夹住车身位姿，只给轮子一个固定的滑移速度，用来单独观察切向状态。
fn hold(v: &mut Vehicle, slip_speed: f32) {
    let mut s = *v.state();
    s.velocity = Vec3::ZERO;
    s.angular_velocity = Vec3::ZERO;
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = slip_speed / v.params().wheel_radius(i);
    }
    *v.state_mut() = s;
}

#[test]
fn steady_state_matches_pure_slip_brush() {
    let nominal = {
        let v = slick_vehicle();
        v.params().mass_kg * 9.81 / 4.0
    };
    for angle in [1.0, 3.0, 6.0] {
        let mut v = slick_vehicle();
        let (fz, fy, slip_angle, slip_ratio) = rig(&mut v, angle, 300);
        // 从整车的原始遥测反推 brush 看到的滑移速度，避免测试自己重算几何。
        let v_lat = slip_angle.tan() * SPEED.max(0.5);
        let v_sx = slip_ratio * SPEED.max(2.0);
        let expected = v.brush().force(v_sx, -v_lat, SPEED, fz, 1.0, nominal).fy;
        assert!(
            (fy - expected).abs() <= expected.abs().max(1.0) * 0.01,
            "angle {angle}°: vehicle Fy {fy:.3} vs brush {expected:.3} (Fz {fz:.1})"
        );
        assert!(
            v.tire_patch_deflection(0)[1].abs() > 1e-5,
            "angle {angle}°: 切向状态没有建立，稳态测试可能是假的"
        );
    }

    // 左右对称：负侧偏的侧向力应精确反号。
    for angle in [1.0, 3.0, 6.0] {
        let mut vp = slick_vehicle();
        let (_, fy_pos, ..) = rig(&mut vp, angle, 300);
        let mut vn = slick_vehicle();
        let (_, fy_neg, ..) = rig(&mut vn, -angle, 300);
        assert!(
            (fy_pos + fy_neg).abs() <= fy_pos.abs().max(1.0) * 0.01,
            "angle {angle}°: 左右不对称 {fy_pos:.3} vs {fy_neg:.3}"
        );
    }
}

#[test]
fn longitudinal_relaxation_matches_state() {
    let l = slick_vehicle().brush().profile.relaxation_length_long_m;
    let rate = SPEED / l;
    let decay = 1.0 + DT * rate;
    let expected = DT * rate / decay;

    let mut v = slick_vehicle();
    rig_spin(&mut v, 0.0, 300); // 清空纵向状态
    let _ = rig_spin(&mut v, 0.02, 1);
    let u1 = v.tire_patch_deflection(0)[0];
    let u_ss = rig_spin(&mut v, 0.02, 300)[0];
    assert!(u_ss.abs() > 1e-5, "纵向状态没有建立: {u_ss}");
    assert!(
        u1 > 0.0 && u_ss > 0.0,
        "纵向状态符号错误: 1 步 {u1:.6} / 稳态 {u_ss:.6}"
    );
    let ratio = u1 / u_ss;
    assert!(
        (ratio - expected).abs() < expected * 0.25,
        "纵向 1 步比例 {ratio:.3}，理论 {expected:.3}（L={l:.3} m）"
    );
}

#[test]
fn relaxation_follows_relaxation_length() {
    let l = slick_vehicle().brush().profile.relaxation_length_lat_m;
    let rate = SPEED / l;
    let decay = 1.0 + DT * rate;
    let expected_1 = DT * rate / decay;
    let expected_10 = 1.0 - (1.0 / decay).powi(10);

    let mut v = slick_vehicle();
    rig(&mut v, 0.0, 300); // 清空变形状态
    let (_, after_1, ..) = rig(&mut v, 0.5, 1);
    let (_, steady, ..) = rig(&mut v, 0.5, 300);
    let ratio_1 = after_1 / steady;
    assert!(
        (ratio_1 - expected_1).abs() < expected_1 * 0.25,
        "1 步比例 {ratio_1:.3}，理论 {expected_1:.3}（L={l:.3} m）"
    );

    let mut v = slick_vehicle();
    rig(&mut v, 0.0, 300);
    let (_, after_10, ..) = rig(&mut v, 0.5, 10);
    let (_, steady, ..) = rig(&mut v, 0.5, 300);
    let ratio_10 = after_10 / steady;
    assert!(
        (ratio_10 - expected_10).abs() < expected_10 * 0.2,
        "10 步比例 {ratio_10:.3}，理论 {expected_10:.3}（L={l:.3} m）"
    );
}

#[test]
fn longitudinal_and_lateral_relaxation_are_separate() {
    let v = slick_vehicle();
    let p = v.brush().profile;
    assert!(
        p.relaxation_length_lat_m > p.relaxation_length_long_m,
        "侧向松弛长度应长于纵向: long={} lat={}",
        p.relaxation_length_long_m,
        p.relaxation_length_lat_m
    );

    let ratio_long = DT * (SPEED / p.relaxation_length_long_m) / (1.0 + DT * SPEED / p.relaxation_length_long_m);
    let ratio_lat = DT * (SPEED / p.relaxation_length_lat_m) / (1.0 + DT * SPEED / p.relaxation_length_lat_m);
    assert!(
        (ratio_long - ratio_lat).abs() > 1e-4,
        "两种松弛时间常数应有可区分的单步响应: {ratio_long} vs {ratio_lat}"
    );

    let mut v = slick_vehicle();
    rig_spin(&mut v, 0.0, 200);
    let _ = rig_spin(&mut v, 0.02, 1);
    let u1_long = v.tire_patch_deflection(0)[0];
    let u_ss_long = rig_spin(&mut v, 0.02, 300)[0];
    let measured_long = u1_long / u_ss_long;
    assert!(
        (measured_long - ratio_long).abs() < ratio_long * 0.25,
        "纵向单步响应 {measured_long:.3} 应≈{ratio_long:.3}（L_long={}）",
        p.relaxation_length_long_m
    );

    let mut v = slick_vehicle();
    rig(&mut v, 0.0, 200);
    let (_, fy1, ..) = rig(&mut v, 0.5, 1);
    let (_, fy_ss, ..) = rig(&mut v, 0.5, 300);
    let measured_lat = fy1 / fy_ss;
    assert!(
        (measured_lat - ratio_lat).abs() < ratio_lat * 0.25,
        "侧向单步响应 {measured_lat:.3} 应≈{ratio_lat:.3}（L_lat={}）",
        p.relaxation_length_lat_m
    );
}

#[test]
fn light_load_keeps_load_sensitivity() {
    let mut v = slick_vehicle();
    let nominal = v.params().mass_kg * 9.81 / 4.0;
    let target = 0.5 * nominal;
    let cg = v.params().cg_height_m;
    // 抬高车身降低单轮载荷，二分找到约 0.5 F0。
    let (mut lo, mut hi) = (cg, cg + 0.2);
    for _ in 0..26 {
        let mid = 0.5 * (lo + hi);
        v.place(Vec3::Y * mid, 0.0);
        let (fz, ..) = rig(&mut v, 0.0, 2);
        if fz > target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let height = 0.5 * (lo + hi);
    v.place(Vec3::Y * height, 0.0);
    let (fz0, ..) = rig(&mut v, 0.0, 2);
    assert!(
        (fz0 / target - 1.0).abs() < 0.03,
        "夹具未能把载荷降到 0.5 F0：{fz0:.1} vs {target:.1} N"
    );

    let mut best = 0.0f32;
    let mut best_fz = fz0;
    // 印迹半长和刷毛刚度随载荷变化后峰值侧偏角会移动，按 0.25° 步长扫到 8°
    // 覆盖真正的峰值；同时记录该峰值对应的实际轮载。
    for step in 1..=32 {
        let angle = step as f32 * 0.25;
        // 每个侧偏角都重置到同一低载高度：`rig` 只重置车辆状态到调用瞬间，
        // 不重置累计的垂向阻尼状态；不重置的话载荷会随扫描角度漂移
        // （更强的载荷敏感 k 会放大这一测试夹具误差）。这里是固定载荷峰值
        // 测量，不是物理改动。
        v.place(Vec3::Y * height, 0.0);
        let (fz, fy, ..) = rig(&mut v, angle, 250);
        let ratio = -fy / fz;
        if ratio > best {
            best = ratio;
            best_fz = fz;
        }
    }
    // 轻载（< 名义载荷）时载荷敏感抬高 μ；侧向峰值再乘 lat_mu_scale。
    let expected = v.brush().mu_for_load(best_fz, nominal) * v.brush().profile.lat_mu_scale;
    assert!(
        (best / expected - 1.0).abs() < 0.03,
        "轻载侧向峰值 {best:.3}（Fz={best_fz:.1}），应≈{expected:.3}（旧 μ_peak 限幅应已不存在）"
    );
    let nominal_lat_peak = v.brush().profile.mu_peak * v.brush().profile.lat_mu_scale;
    assert!(
        best > nominal_lat_peak,
        "轻载峰值 {best:.3} 不应被压回名义侧向峰值 {nominal_lat_peak:.3}"
    );
}

#[test]
fn combined_slip_stays_inside_friction_circle() {
    let v = slick_vehicle();
    let nominal = v.params().mass_kg * 9.81 / 4.0;
    for load in [0.5, 1.0, 2.0] {
        let fz = nominal * load;
        let mu = v.brush().mu_for_load(fz, nominal);
        for kappa in [0.02, 0.1] {
            for angle in [2.0f32, 5.0, 10.0] {
                let f = v.brush().force(
                    kappa * SPEED,
                    -SPEED * angle.to_radians().tan(),
                    SPEED,
                    fz,
                    1.0,
                    nominal,
                );
                let mag = f.fx.hypot(f.fy);
                assert!(
                    mag <= mu * fz * 1.001,
                    "load {load} κ {kappa} α {angle}: |F| {mag:.1} > μFz {:.1}",
                    mu * fz
                );
            }
        }
    }
}

#[test]
fn airborne_and_place_clear_deflection() {
    let mut v = slick_vehicle();
    // 先在接地状态建立非零切向变形，再只抬高位置（不调用 place），
    // 这样才真正覆盖 step 的离地 else 分支。
    rig(&mut v, 2.0, 200);
    assert!(v.tire_patch_deflection(0).iter().any(|x| x.abs() > 1e-6));
    v.state_mut().position.y += 1.0;
    for _ in 0..10 {
        v.step(&GROUND, &Default::default(), DT);
    }
    assert_eq!(v.tire_patch_deflection(0), [0.0, 0.0]);
    assert!(!v.tire_patch_stuck(0));
    assert!(
        (0..5).all(|k| !v.tire_slice_stuck(0, k)),
        "离地后逐截面 stick 也应清零"
    );
    assert!(
        (0..4).all(|i| v.tire_patch_deflection(i) == [0.0, 0.0]),
        "离地后应四轮全部清零"
    );
    assert!(
        v.state()
            .wheels
            .iter()
            .all(|w| w.force_long_n == 0.0 && w.force_lat_n == 0.0)
    );

    // place 也必须清零。
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    rig(&mut v, 2.0, 200);
    assert!(v.tire_patch_deflection(0).iter().any(|x| x.abs() > 1e-6));
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    assert_eq!(v.tire_patch_deflection(0), [0.0, 0.0]);
    assert!(!v.tire_patch_stuck(0));
    assert!(
        (0..5).all(|k| !v.tire_slice_stuck(0, k)),
        "place 后逐截面 stick 也应清零"
    );
    assert!(
        (0..4).all(|i| v.tire_patch_deflection(i) == [0.0, 0.0]),
        "place 后应四轮全部清零"
    );
}

#[test]
fn vehicle_turn_slip_moment_opposes_yaw() {
    for steer in [0.0f32, 0.3] {
        for yaw in [0.0f32, 0.5, -0.5] {
            let mut v = slick_vehicle();
            let mut s = *v.state();
            s.velocity = Vec3::new(0.0, 0.0, 10.0);
            for (i, w) in s.wheels.iter_mut().enumerate() {
                w.spin_vel = 10.0 / v.params().wheel_radius(i);
            }
            s.angular_velocity = Vec3::Y * yaw;
            *v.state_mut() = s;
            v.step(
                &GROUND,
                &VehicleInput {
                    steer,
                    ..Default::default()
                },
                DT,
            );
            for (i, w) in v.state().wheels.iter().enumerate() {
                if yaw == 0.0 {
                    assert!(
                        w.turn_mz_nm.abs() < 1e-3,
                        "steer {steer}, wheel {i}: 零横摆 turn Mz 应为 0，实际 {}",
                        w.turn_mz_nm
                    );
                } else {
                    assert!(
                        w.turn_mz_nm * yaw < 0.0,
                        "steer {steer}, wheel {i}, yaw {yaw}: turn Mz {} 未反对横摆",
                        w.turn_mz_nm
                    );
                }
                assert!(w.turn_mz_nm.is_finite());
                assert!(w.tire_mz_nm.is_finite());
            }
        }
    }
}

#[test]
fn wheel_slices_sum_to_total_load() {
    let mut v = slick_vehicle();
    let (fz, ..) = rig(&mut v, 2.0, 300);
    let w = v.state().wheels[0];
    let sum: f32 = w.slices.iter().map(|s| s.load_n).sum();
    assert!(
        (sum - fz).abs() < fz.max(1.0) * 1e-4,
        "截面载荷和 {sum} vs 总载荷 {fz}"
    );
    assert!(
        (w.applied_normal_n - w.load_n).abs() < 1e-2,
        "实际法向支撑 {} vs load_n {}",
        w.applied_normal_n,
        w.load_n
    );
    assert_eq!(
        w.slices.iter().filter(|s| s.load_n > 0.0).count(),
        w.contact_samples as usize
    );
    let half = v.params().wheel_width(0) * 0.5;
    assert!(w.slices.iter().all(|s| s.offset_m.abs() <= half + 1e-6));
}

#[test]
fn per_slice_tire_mz_opposes_lateral_force() {
    let mut v = slick_vehicle();
    rig(&mut v, 3.0, 300);
    let w = v.state().wheels[0];
    assert!(
        w.tire_mz_nm * w.force_lat_n < 0.0,
        "总 Mz {} 应与 Fy {} 反号",
        w.tire_mz_nm,
        w.force_lat_n
    );
    assert!(w.tire_mz_nm.abs() > 0.1, "拖距力矩过小: {}", w.tire_mz_nm);
}

struct HalfContact {
    edge: f32,
}

impl SurfaceProbe for HalfContact {
    fn ray(&self, _o: Vec3, _dir: Vec3, _max: f32) -> Option<Hit> {
        None
    }

    fn wheel_contact(&self, patch: &mut DiscPatch, _scratch: &mut Vec<u32>) {
        // 只覆盖 x <= edge 的半边；左轮的负偏移截面接地，正偏移悬空。
        patch.triangle(
            [
                Vec3::new(-2.0, 0.0, -3.0),
                Vec3::new(self.edge, 0.0, -3.0),
                Vec3::new(self.edge, 0.0, 3.0),
            ],
            0,
        );
    }
}

#[test]
fn partial_contact_mixes_loaded_and_empty_slices() {
    let mut v = slick_vehicle();
    let edge = v.params().wheel_positions[0].x;
    v.step(&HalfContact { edge }, &Default::default(), DT);
    let w = v.state().wheels[0];
    assert!(w.load_n > 0.0, "半边接地应仍有载荷");
    assert!(
        (1..5).contains(&(w.contact_samples as usize)),
        "应只有部分截面接地，实际 {}",
        w.contact_samples
    );
    assert!(
        w.slices.iter().any(|s| s.load_n == 0.0),
        "悬空截面应保持零载荷"
    );
    assert!(w.force_lat_n.is_finite() && w.tire_mz_nm.is_finite());
}

#[test]
fn slice_forces_sum_to_total_under_partial_contact() {
    let mut v = slick_vehicle();
    let edge = v.params().wheel_positions[0].x;
    let mut s = *v.state();
    s.velocity = Vec3::new(1.0, 0.0, 10.0);
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = 10.0 / v.params().wheel_radius(i);
    }
    *v.state_mut() = s;
    v.step(&HalfContact { edge }, &Default::default(), DT);
    let w = v.state().wheels[0];
    assert!(
        w.slice_force_error_n.length() < 1e-2,
        "逐截面切向力和与总力不守恒: {:?}",
        w.slice_force_error_n
    );
    assert!(
        (0..5).any(|k| v.tire_slice_deflection(0, k).iter().any(|x| x.abs() > 1e-6)),
        "active 截面状态没有建立"
    );
}

#[test]
fn static_hold_keeps_elastoplastic_deflection() {
    let mut v = slick_vehicle();
    for _ in 0..500 {
        v.step(&GROUND, &Default::default(), DT);
    }

    // 先用 5 mm/s 的小滑移建立非零弹性变形，再完全停住。
    hold(&mut v, 0.005);
    for _ in 0..10 {
        hold(&mut v, 0.005);
        v.step(&GROUND, &Default::default(), DT);
    }
    let u0 = v.tire_patch_deflection(0);
    assert!(u0[0] > 1e-6, "弹性变形没有建立: {u0:?}");
    assert!(v.tire_patch_stuck(0), "小滑移下应处于 stick");
    let slice_u0: [[f32; 2]; 5] = std::array::from_fn(|k| v.tire_slice_deflection(0, k));
    assert!(
        slice_u0.iter().any(|u| u[0].abs() > 1e-6),
        "逐截面弹性变形没有建立"
    );
    assert!(
        (0..5).any(|k| v.tire_slice_stuck(0, k)),
        "至少一个 active 截面应处于 stick"
    );

    hold(&mut v, 0.0);
    v.step(&GROUND, &Default::default(), DT);
    let u_rest = v.tire_patch_deflection(0);
    let slice_u_rest: [[f32; 2]; 5] = std::array::from_fn(|k| v.tire_slice_deflection(0, k));
    let w_rest = v.state().wheels[0];
    let force_rest = (
        w_rest.force_long_n,
        w_rest.force_lat_n,
        w_rest.tire_mz_nm,
        w_rest.slice_force_error_n.length(),
    );
    assert!(v.tire_patch_stuck(0), "零滑移一步后应进入 stick");
    for _ in 0..1000 {
        hold(&mut v, 0.0);
        v.step(&GROUND, &Default::default(), DT);
    }
    assert!(v.tire_patch_stuck(0), "静止 1 s 后应保持 stick");
    let du = (v.tire_patch_deflection(0)[0] - u_rest[0]).abs();
    assert!(
        du < 1e-7,
        "静止时单点切向变形漂移 {du} m（初始 {} m）",
        u_rest[0]
    );
    let w_end = v.state().wheels[0];
    assert!(
        (w_end.force_long_n - force_rest.0).abs() < 1.0
            && (w_end.force_lat_n - force_rest.1).abs() < 1.0
            && (w_end.tire_mz_nm - force_rest.2).abs() < 1.0
            && (w_end.slice_force_error_n.length() - force_rest.3).abs() < 1e-3,
        "静止时力/力矩发生漂移: {:?} -> {:?}",
        force_rest,
        (
            w_end.force_long_n,
            w_end.force_lat_n,
            w_end.tire_mz_nm,
            w_end.slice_force_error_n.length()
        )
    );
    let slice_u_end: [[f32; 2]; 5] = std::array::from_fn(|k| v.tire_slice_deflection(0, k));
    for k in 0..5 {
        let du = (slice_u_end[k][0] - slice_u_rest[k][0]).abs()
            + (slice_u_end[k][1] - slice_u_rest[k][1]).abs();
        assert!(du < 1e-7, "截面 {k} 静止漂移 {du} m");
    }
}

#[test]
fn low_speed_slip_breaks_stiction_without_chatter() {
    let mut v = slick_vehicle();
    for _ in 0..500 {
        v.step(&GROUND, &Default::default(), DT);
    }
    for _ in 0..10 {
        hold(&mut v, 0.0);
        v.step(&GROUND, &Default::default(), DT);
    }
    assert!(v.tire_patch_stuck(0), "静止后应处于 stick");

    let mut broke_at = None;
    for i in 0..6000 {
        hold(&mut v, 0.005);
        v.step(&GROUND, &Default::default(), DT);
        if !v.tire_patch_stuck(0) {
            broke_at = Some(i);
            break;
        }
    }
    assert!(broke_at.is_some(), "恒定 5 mm/s 滑移应在屈服后破断");

    // 5 mm/s > V_RESTICK：破断后必须保持滑动，不能每步重新 stick。
    for _ in 0..1000 {
        hold(&mut v, 0.005);
        v.step(&GROUND, &Default::default(), DT);
        assert!(!v.tire_patch_stuck(0), "恒滑移下发生 stick/slip 抖动");
    }
    let w = v.state().wheels[0];
    let active = (0..5).filter(|&k| w.slices[k].load_n > 1.0).count();
    assert!(active > 0, "应至少有一个 active 截面");
    assert!(
        (0..5)
            .filter(|&k| w.slices[k].load_n > 1.0)
            .all(|k| !v.tire_slice_stuck(0, k)),
        "恒 5 mm/s 滑移下逐截面也应保持滑动"
    );
    assert!(
        w.slice_force_error_n.length() < 1e-2,
        "逐截面切向力不守恒: {:?}",
        w.slice_force_error_n
    );
}

#[test]
fn high_speed_lateral_slide_does_not_enter_stick() {
    let mut v = slick_vehicle();
    for _ in 0..100 {
        let mut s = *v.state();
        s.velocity = Vec3::new(30.0, 0.0, 0.0);
        s.angular_velocity = Vec3::ZERO;
        for w in s.wheels.iter_mut() {
            w.spin_vel = 0.0;
        }
        *v.state_mut() = s;
        v.step(&GROUND, &Default::default(), DT);
    }
    assert!(
        !v.tire_patch_stuck(0),
        "轮上 v_long≈0 但侧滑 30 m/s 时不能进入 stick"
    );
    assert!(
        (0..5).all(|k| !v.tire_slice_stuck(0, k)),
        "逐截面也不能进入 stick"
    );
}

#[test]
fn high_speed_has_no_stiction_state() {
    let mut v = slick_vehicle();
    rig(&mut v, 0.0, 300);
    assert!(!v.tire_patch_stuck(0), "30 m/s 不应进入 stick");
    assert!(
        (0..5).all(|k| !v.tire_slice_stuck(0, k)),
        "30 m/s 逐截面也不应进入 stick"
    );
}

#[test]
fn standstill_free_wheel_force_is_bounded() {
    let mut v = slick_vehicle();
    for _ in 0..500 {
        v.step(&GROUND, &Default::default(), DT);
    }
    let mut s = *v.state();
    s.velocity = Vec3::ZERO;
    s.angular_velocity = Vec3::ZERO;
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = 0.005 / v.params().wheel_radius(i);
    }
    *v.state_mut() = s;

    // 先夹住轮速，把 u 推到屈服面；再放开轮子，复现“停车后自由轮”。
    for _ in 0..2000 {
        hold(&mut v, 0.005);
        v.step(&GROUND, &Default::default(), DT);
    }
    let u_yield_side = v.tire_patch_deflection(0)[0].abs();
    assert!(u_yield_side > 1e-5, "没有建立屈服变形: {u_yield_side}");
    let mut s = *v.state();
    s.velocity = Vec3::ZERO;
    s.angular_velocity = Vec3::ZERO;
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = 0.005 / v.params().wheel_radius(i);
    }
    *v.state_mut() = s;

    let mut prev = 0.0f32;
    let mut flips = 0;
    let mut min_fx = f32::INFINITY;
    let mut max_fx = f32::NEG_INFINITY;
    for _ in 0..2000 {
        // 整车自由：不重置车身速度，让轮胎力真正推动车和轮。
        v.step(&GROUND, &Default::default(), DT);
        let fx = v.state().wheels[0].force_long_n;
        if fx * prev < 0.0 {
            flips += 1;
        }
        prev = fx;
        min_fx = min_fx.min(fx);
        max_fx = max_fx.max(fx);
    }
    let w = v.state().wheels[0];
    let nominal = v.params().mass_kg * 9.81 / 4.0;
    let f_max = v.brush().mu_for_load(w.load_n, nominal) * w.load_n;
    println!(
        "free wheel: flips={flips} fx=[{min_fx:.1}, {max_fx:.1}] fmax={f_max:.1} span/fmax={:.3}",
        (max_fx - min_fx) / f_max
    );
    assert!(
        max_fx.is_finite() && min_fx.is_finite(),
        "自由轮力出现 NaN/Inf"
    );
    assert!(
        max_fx - min_fx < f_max * 0.3,
        "停车自由轮力峰峰值 {:.1} N 超过 0.3 f_max {:.1} N（出现全幅翻转）",
        max_fx - min_fx,
        f_max * 0.3
    );
}

#[test]
fn turn_mz_fades_at_zero_speed() {
    let mut v = slick_vehicle();
    let mut s = *v.state();
    s.velocity = Vec3::ZERO;
    for w in s.wheels.iter_mut() {
        w.spin_vel = 0.0;
    }
    s.angular_velocity = Vec3::Y;
    *v.state_mut() = s;
    v.step(&GROUND, &Default::default(), DT);
    for w in v.state().wheels.iter() {
        assert!(
            w.turn_mz_nm.abs() < 1e-3,
            "零速 turn Mz 应为 0，实际 {}",
            w.turn_mz_nm
        );
        assert!(
            w.tire_mz_nm.abs() < 1e-3,
            "零速总 Mz 应为 0，实际 {}",
            w.tire_mz_nm
        );
    }
}

#[test]
fn prototype_tire_only_applies_to_real_assets() {
    let root = AssetRoot::from_env();
    let real_car = root.car("45gt").expect("45gt asset");
    assert!(real_car.curve.is_some(), "真实资产应带 engine curve");
    let real = rd3_core::sim::Vehicle::new(&real_car);
    assert!(
        (real.brush().profile.mu_peak - 0.95).abs() < 1e-6,
        "真实 45gt 应使用原型 μ=0.95，实际 {}",
        real.brush().profile.mu_peak
    );

    // 合成测试车没有 curve，不能吃原型覆盖。
    let synthetic = CarData {
        car_id: "45gt".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let v = rd3_core::sim::Vehicle::new(&synthetic);
    assert!(
        (v.brush().profile.mu_peak - 1.85).abs() < 1e-6,
        "合成 45gt 应保持 Slick μ=1.85，实际 {}",
        v.brush().profile.mu_peak
    );
}
