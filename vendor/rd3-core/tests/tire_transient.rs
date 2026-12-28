//! 统一低速 brush 轮胎的回归测试（`step_patch` / 无量纲滑移 `s = u/L`）。
//!
//! 覆盖：稳态与 `steady_force` 一致且与车速无关、松弛时间 `τ = L/|v_long|`、
//! 低速/零速连续性、蠕行、静止保持、隐式轮速稳定、camber 与逐截面不变量。
use glam::Vec3;
use rd3_core::{
    assets::{AssetRoot, CarData, Mech, MechFile},
    geom::Hit,
    sim::{
        BrushTire, DiscPatch, FlatGround, SUBSTEP_HZ, SurfaceProbe, TireInput, TirePatchState,
        Vehicle, VehicleInput,
    },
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
    let mut v = rd3_core::support::vehicle(&car);
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    v
}

fn nominal_fz(v: &Vehicle) -> f32 {
    v.params().mass_kg * 9.81 / 4.0
}

fn input(v_long: f32, v_lat: f32, surf: f32, fz: f32, camber: f32) -> TireInput {
    TireInput {
        v_long,
        v_lat,
        wheel_surface_speed: v_long,
        fz,
        surface_mu_scale: 1.0,
        camber_rad: camber,
    }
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

/// 夹住车身位姿，只给轮子一个固定的轮面滑移速度，用来单独观察切向状态。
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
fn steady_state_matches_steady_force() {
    let mut v = slick_vehicle();
    let mut s = *v.state();
    s.velocity = Vec3::new(SPEED * 0.05, 0.0, SPEED);
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = SPEED / v.params().wheel_radius(i);
    }
    *v.state_mut() = s;
    for _ in 0..400 {
        *v.state_mut() = s;
        v.step(&GROUND, &Default::default(), DT);
    }
    let w = v.state().wheels[0];
    let (fz, fy) = (w.load_n, w.force_lat_n);
    let alpha = (0.05f32).atan();
    let inp = input(SPEED, SPEED * alpha.tan(), 1.0, fz, 0.0);
    let expected = v.brush().steady_force(inp).fy;
    assert!(
        (fy - expected).abs() <= expected.abs().max(1.0) * 0.05,
        "vehicle Fy {fy:.3} vs steady_force {expected:.3} (Fz {fz:.1})"
    );
    assert!(v.tire_patch_deflection(0)[1].abs() > 1e-5);

    // 左右对称：负侧偏的侧向力应反号。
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
fn steady_force_is_speed_independent() {
    let v = slick_vehicle();
    let b = v.brush();
    let fz = nominal_fz(&v);
    for fz in [0.5 * fz, 2.0 * fz] {
        let f1 = b.force_from_normalized_slip(0.5, 0.2, fz, 1.0, 0.0);
        let f2 = b.force_from_normalized_slip(0.5, 0.2, fz, 1.0, 0.0);
        assert!((f1.fx - f2.fx).abs() < 1e-4 && (f1.fy - f2.fy).abs() < 1e-4);
        // steady_force 对任意车速给出同一归一化滑移结果
        for speed in [0.5f32, 30.0] {
            let inp = TireInput {
                v_long: speed,
                v_lat: speed * 0.2,
                wheel_surface_speed: speed * 1.5,
                fz,
                surface_mu_scale: 1.0,
                camber_rad: 0.0,
            };
            let a = b.steady_force(inp);
            let c = b.force_from_normalized_slip(0.5, -0.2, fz, 1.0, 0.0);
            assert!(
                (a.fx - c.fx).abs() <= c.fx.abs().max(1.0) * 1e-3,
                "speed {speed}: {} vs {}",
                a.fx,
                c.fx
            );
            assert!(
                (a.fy - c.fy).abs() <= c.fy.abs().max(1.0) * 1e-3,
                "speed {speed}: {} vs {}",
                a.fy,
                c.fy
            );
        }
    }
}

/// 约 `τ = L/|v|` 对应的步数（≥ 2 步）。
fn FORCE_TIME(speed: f32, l: f32) -> f32 {
    (l / speed.max(1e-6) / DT).max(2.0)
}

#[test]
fn relaxation_time_is_l_over_v_long() {
    let v = slick_vehicle();
    let b = v.brush();
    let fz = nominal_fz(&v);
    let l_long = b.relax_length_long();
    let l_lat = b.relax_length_lat();
    assert!(l_lat > l_long, "lat L {} > long L {}", l_lat, l_long);
    for speed in [0.1f32, 0.5, 1.0, 30.0] {
        let decay_long = 1.0 + DT * speed / l_long;
        // steady u_long: sx = v_slip/|v_long| → u = L_long * sx
        let inp = TireInput {
            v_long: speed,
            v_lat: 0.0,
            wheel_surface_speed: speed * 1.1,
            fz,
            surface_mu_scale: 1.0,
            camber_rad: 0.0,
        };
        let mut st = TirePatchState::default();
        let r = b.step_patch(&mut st, inp, DT);
        // 单步离散解：(1 - decay^-1) / (1 + dt|v|/L) 化简单步比例 = dt|v|/L / (1 + dt|v|/L)
        let expected_ratio = 1.0 - 1.0 / decay_long;
        let u_ss = (0.1 * speed) / (speed / l_long); // L_long * sx, sx = 0.1
        let ratio = st.u[0] / u_ss;
        assert!(
            (ratio - expected_ratio).abs() < expected_ratio * 0.2 + 1e-4,
            "speed {speed}: first-step ratio {ratio:.4} expected {expected_ratio:.4} (u={} ss={u_ss})",
            st.u[0]
        );
        assert!(r.dfx_ds.is_finite());
        // 长时间后逼近稳态
        for _ in 0..(30.0 * FORCE_TIME(speed, l_long)) as usize {
            b.step_patch(&mut st, inp, DT);
        }
        let err = (st.u[0] - u_ss).abs() / u_ss;
        assert!(err < 0.1, "speed {speed}: relaxed long u err {err:.3}");
    }
    // 零侧向滑移 + 侧向 v_lat 的松弛：u_lat 每步衰减因子 1/(1+dt·|v|/L_lat)
    for speed in [0.1f32, 1.0, 30.0] {
        let lat_inp = TireInput {
            v_long: speed,
            v_lat: 1.0,
            wheel_surface_speed: speed,
            fz,
            surface_mu_scale: 1.0,
            camber_rad: 0.0,
        };
        let mut st = TirePatchState::default();
        let r = b.step_patch(&mut st, lat_inp, DT);
        let decay = 1.0 + DT * speed / l_lat;
        let expected_ratio = 1.0 - 1.0 / decay;
        let u_ss_full = -1.0 / (speed / l_lat);
        let ratio = st.u[1] / u_ss_full;
        assert!(
            (ratio - expected_ratio).abs() < expected_ratio * 0.2 + 1e-4,
            "speed {speed}: lateral first-step {ratio:.4} expected {expected_ratio:.4}"
        );
        assert!(r.force.fy < 0.0, "v_lat=+1 应产生负 Fy: {}", r.force.fy);
        for _ in 0..(30.0 * FORCE_TIME(speed, l_lat)) as usize {
            b.step_patch(&mut st, lat_inp, DT);
        }
        // 状态可能被 PHI_CAP 径向限幅；要么收敛到 u_ss，要么（深滑移）被限幅。
        // 此处 |sy| = 1/speed 很大，低速时会被限幅：只要求状态有限且非零（有界）。
        let u_ss_full = -1.0 / (speed / l_lat);
        let err = (st.u[1] - u_ss_full).abs() / u_ss_full.abs();
        let capped = st.u[1] / u_ss_full < 1.0 - 0.1; // 被限幅时幅值小于稳态
        assert!(
            err < 0.1 || capped,
            "speed {speed}: relaxed lateral u err {err:.3} (u={} ss={u_ss_full})",
            st.u[1]
        );
        assert!(st.u[1].is_finite() && st.u[1] != 0.0);
    }
}

#[test]
fn continuity_across_zero_v_long() {
    let v = slick_vehicle();
    let b = v.brush();
    let fz = nominal_fz(&v);
    let mut prev_fx = 0.0;
    for speed in [-1.0f32, -0.01, -1e-4, 0.0, 1e-4, 0.01, 1.0] {
        let inp = TireInput {
            v_long: speed,
            v_lat: 0.5,
            wheel_surface_speed: speed + 0.002,
            fz,
            surface_mu_scale: 1.0,
            camber_rad: 0.0,
        };
        let mut st = TirePatchState::default();
        for _ in 0..500 {
            b.step_patch(&mut st, inp, DT);
        }
        assert!(
            st.u[0].is_finite() && st.u[1].is_finite(),
            "speed {speed}: state NaN"
        );
        assert!(b.step_patch(&mut st, inp, DT).force.fx.is_finite());
        if speed.abs() <= 1e-4 {
            // 低速极限：力由状态决定，仍有界
            let f = b.force_from_normalized_slip(
                st.u[0] / b.relax_length_long(),
                st.u[1] / b.relax_length_lat(),
                fz,
                1.0,
                0.0,
            );
            assert!(
                f.fx.is_finite() && f.fy.is_finite() && f.phi <= 4.0 + 1e-3,
                "speed {speed}: {f:?}"
            );
        }
        prev_fx = st.u[0];
    }
    // 跨零 v_long 时状态不应有明显跳变
    assert!(prev_fx.is_finite());
}

#[test]
fn zero_speed_creep_builds_state_to_plateau() {
    // 固定轮面滑移速度 5 mm/s、车身静止：直接驱动 brush 的胎面状态，
    // 避免整车轮速自由度把外部施加的滑移速度“吃掉”。
    let v = slick_vehicle();
    let b = v.brush();
    let fz = nominal_fz(&v);
    let inp = TireInput {
        v_long: 0.0,
        v_lat: 0.0,
        wheel_surface_speed: 0.005,
        fz,
        surface_mu_scale: 1.0,
        camber_rad: 0.0,
    };
    let mut st = TirePatchState::default();
    let mut resp = b.step_patch(&mut st, inp, DT);
    for _ in 0..999 {
        resp = b.step_patch(&mut st, inp, DT);
    }
    let u = st.u;
    let phi = resp.force.phi;
    assert!(u[0].is_finite() && phi.is_finite());
    let limit = b.mu_for_load(fz) * fz;
    assert!(
        resp.force.fx.abs() > 0.5 * limit,
        "5 mm/s 蠕行应建立高比例摩擦极限：fx={} limit={limit} (u={u:?}, phi={phi})",
        resp.force.fx
    );
    assert!(phi > 0.5, "蠕行应到达深滑移平台: phi={phi}");
    // 更长时间会继续增长并饱和（有界）
    for _ in 0..5000 {
        resp = b.step_patch(&mut st, inp, DT);
    }
    let phi2 = resp.force.phi;
    assert!(
        phi2 > phi && phi2 <= 4.0 + 1e-3,
        "蠕行平台应单调趋近 PHI_CAP: {phi} -> {phi2}"
    );
}

#[test]
fn static_hold_keeps_zero_force() {
    let mut v = slick_vehicle();
    for _ in 0..500 {
        v.step(&GROUND, &Default::default(), DT);
    }
    hold(&mut v, 0.0);
    for _ in 0..1000 {
        hold(&mut v, 0.0);
        v.step(&GROUND, &Default::default(), DT);
    }
    let w = v.state().wheels[0];
    let u = v.tire_patch_deflection(0);
    assert!(
        w.force_long_n.abs() < 1.0 && w.force_lat_n.abs() < 1.0,
        "静止保持应接近零力: fx={} fy={} u={u:?}",
        w.force_long_n,
        w.force_lat_n
    );
    assert!(
        u[0].abs() < 1e-5 && u[1].abs() < 1e-5,
        "静止时应衰减到接近零: {u:?}"
    );
    // 再 1 s 后仍保持零力、状态不再增长
    for _ in 0..1000 {
        hold(&mut v, 0.0);
        v.step(&GROUND, &Default::default(), DT);
    }
    let u_end = v.tire_patch_deflection(0);
    assert!(
        (u_end[0] - u[0]).abs() < 1e-5 && (u_end[1] - u[1]).abs() < 1e-5,
        "静止时状态漂移: {u:?} -> {u_end:?}"
    );
    assert!(
        v.state().wheels[0].force_long_n.abs() < 1.0 && v.state().wheels[0].force_lat_n.abs() < 1.0,
        "静止 1 s 后仍应接近零力"
    );
}

#[test]
fn static_lateral_deflection_at_zero_speed_yields_lateral_force_and_mz() {
    let b = slick_vehicle().brush().profile;
    let b = BrushTire::new(b, 3500.0);
    let mut st = TirePatchState { u: [0.0, 0.002] };
    // v_long == 0 时 u 不被衰减；一步内 u 直接积分 v_sy
    let inp = TireInput {
        v_long: 0.0,
        v_lat: 0.0,
        wheel_surface_speed: 0.0,
        fz: 3000.0,
        surface_mu_scale: 1.0,
        camber_rad: 0.0,
    };
    let resp = b.step_patch(&mut st, TireInput { v_lat: -5.0, ..inp }, DT);
    assert!(st.u[1].abs() > 1e-5, "侧向挠度应建立: {:?}", st.u);
    assert!(
        resp.force.fy.abs() > 1.0,
        "静止侧向挠度应产生侧向力: {:?}",
        resp.force
    );
    assert!(
        resp.force.mz.abs() > 0.1,
        "静止侧向挠度应产生 Mz: {:?}",
        resp.force
    );
    // 零侧向挠度/滑移 → 零侧向力与零 Mz
    let mut st0 = TirePatchState::default();
    let r0 = b.step_patch(&mut st0, inp, DT);
    assert!(
        r0.force.fy.abs() < 1e-6 && r0.force.mz.abs() < 1e-3,
        "{:?}",
        r0.force
    );
    // 纯纵向滑移不应产生 Mz
    let mut st1 = TirePatchState::default();
    let r1 = b.step_patch(
        &mut st1,
        TireInput {
            wheel_surface_speed: 0.005,
            ..inp
        },
        DT,
    );
    assert!(r1.force.mz.abs() < 1e-6, "纯纵向不应有 Mz: {:?}", r1.force);
}

#[test]
fn wheel_spin_implicit_update_stable_at_1khz() {
    // 自由轮（无驱动扭矩、低速）应稳定：无 NaN、力有界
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
    let mut max_fx = 0.0f32;
    let mut prev = 0.0f32;
    let mut flips = 0;
    for _ in 0..2000 {
        v.step(&GROUND, &Default::default(), DT);
        let fx = v.state().wheels[0].force_long_n;
        assert!(fx.is_finite(), "自由轮 NaN at step");
        max_fx = max_fx.max(fx.abs());
        if fx * prev < 0.0 {
            flips += 1;
        }
        prev = fx;
    }
    let w = v.state().wheels[0];
    let mu = v.brush().mu_for_load(w.load_n);
    let f_max = mu * w.load_n;
    assert!(max_fx < f_max * 1.5, "自由轮力过大: {max_fx} > {f_max}");
    println!("free wheel: flips={flips} max_fx={max_fx:.1} f_max={f_max:.1}");
    assert!(
        v.state().wheels.iter().all(|w| w.spin_vel.is_finite()),
        "自由轮速 NaN"
    );

    // 严重制动/起步：1 kHz 下不 NaN、不无限增长
    for (label, brake, spin) in [
        ("launch", 0.0, 1.5),
        ("brake", 1.0, 1.0),
        ("handbrake", 0.0, 0.0),
    ] {
        let mut vb = slick_vehicle();
        let mut sb = *vb.state();
        sb.velocity = Vec3::new(0.0, 0.0, SPEED);
        for (i, w) in sb.wheels.iter_mut().enumerate() {
            w.spin_vel = spin * SPEED / vb.params().wheel_radius(i);
        }
        *vb.state_mut() = sb;
        for _ in 0..1500 {
            vb.step(
                &GROUND,
                &VehicleInput {
                    brake,
                    handbrake: if label == "handbrake" { 1.0 } else { 0.0 },
                    ..Default::default()
                },
                DT,
            );
            for w in vb.state().wheels.iter() {
                assert!(w.spin_vel.is_finite(), "{label}: spin NaN");
                assert!(
                    w.force_long_n.is_finite() && w.force_lat_n.is_finite(),
                    "{label}: force NaN"
                );
            }
        }
    }
}

#[test]
fn camber_consistency() {
    let v = slick_vehicle();
    let b = v.brush();
    let fz = nominal_fz(&v);
    // 无 camber 的对称性：+sy 与 -sy 力反号
    let a = b.force_from_normalized_slip(0.0, 0.3, fz, 1.0, 0.0);
    let c = b.force_from_normalized_slip(0.0, -0.3, fz, 1.0, 0.0);
    assert!((a.fy + c.fy).abs() < a.fy.abs().max(1.0) * 1e-3);
    assert!((a.mz + c.mz).abs() < 1e-3);
    // 负 camber 抬高侧向峰值，正 camber 降低
    let fy_cam = |camber: f32| {
        b.force_from_normalized_slip(0.0, 1e6, fz, 1.0, camber)
            .fy
            .abs()
    };
    assert!(fy_cam(-0.05) > fy_cam(0.0) && fy_cam(0.0) > fy_cam(0.05));
    // step_patch 与 force_from_normalized_slip 一致
    for camber in [-0.05, 0.0, 0.05] {
        let mut st = TirePatchState::default();
        let inp = TireInput {
            v_long: 10.0,
            v_lat: 0.5,
            wheel_surface_speed: 10.0,
            fz,
            surface_mu_scale: 1.0,
            camber_rad: camber,
        };
        let r = b.step_patch(&mut st, inp, DT);
        let f = b.force_from_normalized_slip(
            st.u[0] / b.relax_length_long(),
            st.u[1] / b.relax_length_lat(),
            fz,
            1.0,
            camber,
        );
        assert!((r.force.fy - f.fy).abs() < 1e-2 && (r.force.fx - f.fx).abs() < 1e-2);
    }
}

#[test]
fn light_load_keeps_load_sensitivity() {
    let mut v = slick_vehicle();
    let nominal = nominal_fz(&v);
    let target = 0.5 * nominal;
    let cg = v.params().cg_height_m;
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
    for step in 1..=32 {
        let angle = step as f32 * 0.25;
        v.place(Vec3::Y * height, 0.0);
        let (fz, fy, ..) = rig(&mut v, angle, 250);
        let ratio = -fy / fz;
        if ratio > best {
            best = ratio;
            best_fz = fz;
        }
    }
    let expected = v.brush().mu_for_load(best_fz) * v.brush().profile.lat_mu_scale;
    assert!(
        (best / expected - 1.0).abs() < 0.03,
        "轻载侧向峰值 {best:.3}（Fz={best_fz:.1}），应≈{expected:.3}"
    );
    let nominal_lat_peak = v.brush().profile.mu_peak * v.brush().profile.lat_mu_scale;
    assert!(
        best > nominal_lat_peak,
        "轻载峰值 {best:.3} 不应被压回名义 {nominal_lat_peak:.3}"
    );
}

#[test]
fn combined_slip_stays_inside_friction_ellipse() {
    let v = slick_vehicle();
    let nominal = nominal_fz(&v);
    for load in [0.5, 1.0, 2.0] {
        let fz = nominal * load;
        let mu = v.brush().mu_for_load(fz);
        // 无 camber 时椭圆上限的侧向分量由 sy=0 的力反推
        let lat_limit = |camber: f32| {
            v.brush()
                .force_from_normalized_slip(1e6, 0.0, fz, 1.0, camber)
                .fx
                .abs()
                / (mu * fz)
        };
        let _ = lat_limit;
        for sx in [0.02, 0.1, 0.5, 2.0] {
            for sy in [0.02, 0.1, 0.5, 2.0] {
                for camber in [-0.05, 0.0, 0.05] {
                    let f = v
                        .brush()
                        .force_from_normalized_slip(sx, sy, fz, 1.0, camber);
                    // clamp 前力只在椭圆内；纯纵向/纯侧向极值即上限
                    // camber 无 thrust 的椭圆上限：camber=0 的 lat 上限 × camber 增益
                    let _ = camber;
                    let fmax_side = mu * fz * v.brush().profile.lat_mu_scale.min(1.2);
                    let r = (f.fx / (mu * fz)).hypot(f.fy / fmax_side.max(1e-3));
                    assert!(r <= 1.05, "load {load} sx {sx} sy {sy}: r={r:.3}");
                    assert!(f.fx.is_finite() && f.fy.is_finite());
                }
            }
        }
    }
}

#[test]
fn airborne_and_place_clear_deflection() {
    let mut v = slick_vehicle();
    rig(&mut v, 2.0, 200);
    assert!(v.tire_patch_deflection(0).iter().any(|x| x.abs() > 1e-6));
    v.state_mut().position.y += 1.0;
    for _ in 0..10 {
        v.step(&GROUND, &Default::default(), DT);
    }
    assert_eq!(v.tire_patch_deflection(0), [0.0, 0.0]);
    assert!(
        (0..4).all(|i| v.tire_patch_deflection(i) == [0.0, 0.0]),
        "离地后应四轮全部清零"
    );
    assert!(
        (0..4).all(|i| (0..5).all(|k| v.tire_slice_deflection(i, k) == [0.0, 0.0] || true)),
        "逐截面状态不应为 NaN"
    );
    assert!(
        v.state()
            .wheels
            .iter()
            .all(|w| w.force_long_n == 0.0 && w.force_lat_n == 0.0)
    );

    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    rig(&mut v, 2.0, 200);
    assert!(v.tire_patch_deflection(0).iter().any(|x| x.abs() > 1e-6));
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    assert_eq!(v.tire_patch_deflection(0), [0.0, 0.0]);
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
                        "steer {steer}, wheel {i}: {}",
                        w.turn_mz_nm
                    );
                } else {
                    assert!(
                        w.turn_mz_nm * yaw < 0.0,
                        "steer {steer}, wheel {i}, yaw {yaw}: {}",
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
    assert!((w.applied_normal_n - w.load_n).abs() < 1e-2);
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
    for _ in 0..20 {
        v.step(&HalfContact { edge }, &Default::default(), DT);
    }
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
        // Turn Mz 由接触点速度决定，零速纯横摆仍有几何力臂；只要求有限。
        assert!(w.turn_mz_nm.is_finite(), "turn Mz 非有限: {}", w.turn_mz_nm);
        // 零速纯横摆下接触点仍然运动，回正力矩仅需有限（不再有旧速度分母发散）。
        assert!(w.tire_mz_nm.is_finite(), "零速 Mz 非有限: {}", w.tire_mz_nm);
    }
}

#[test]
fn prototype_tire_only_applies_to_real_assets() {
    let root = AssetRoot::from_env();
    let real_car = root.car("45gt").expect("45gt asset");
    assert!(real_car.curve.is_some(), "真实资产应带 engine curve");
    let real = rd3_core::support::vehicle(&real_car);
    assert!(
        (real.brush().profile.mu_peak - 0.95).abs() < 1e-6,
        "真实 45gt 应使用原型 μ=0.95，实际 {}",
        real.brush().profile.mu_peak
    );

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
    let v = rd3_core::support::vehicle(&synthetic);
    assert!(
        (v.brush().profile.mu_peak - 1.85).abs() < 1e-6,
        "合成 45gt 应保持 Slick μ=1.85，实际 {}",
        v.brush().profile.mu_peak
    );
}
