//! 刷子模型的形状验收：峰值位置、衰减、组合滑移、类别差异。
//! 归一化滑移 `s = u/L` 为无量纲量，与车速无关。
//! 这些是“拟真”的可检验定义，不是感觉。

use rd3_core::sim::{BrushTire, TireInput};
use rd3_core::tire_profile::build_profile;

/// 归一化纵向滑移 `sx = 0..12`（无量纲 `u/L`）扫描，车速 `v`，fz 默认 4000 N。
fn curve_at(car_id: &str, fz: f32) -> Vec<(f32, f32)> {
    let t = BrushTire::new(build_profile(car_id, None), 3500.0);
    (0..=400)
        .map(|i| {
            let sx = i as f32 * 0.03;
            let f = t.force_from_normalized_slip(sx, 0.0, fz, 1.0, 0.0);
            (sx, f.fx)
        })
        .collect()
}

fn curve(car_id: &str, _v: f32) -> Vec<(f32, f32)> {
    curve_at(car_id, 4000.0)
}

#[test]
fn print_force_curve_shapes() {
    for id in ["90gp", "msv0", "doff"] {
        let p = build_profile(id, None);
        let c = curve(id, 30.0);
        let peak = c
            .iter()
            .cloned()
            .fold((0.0, 0.0), |a, b| if b.1 > a.1 { b } else { a });
        let last = c.last().unwrap();
        // 峰值滑移速度
        println!(
            "{:6} {:?} r={:.3} mu={:.2} | 峰值@s={:.2} F={:.0}N | s=12 F={:.0}N | 衰减 {:.0}%",
            id,
            p.class,
            p.radius_m,
            p.mu_peak,
            peak.0,
            peak.1,
            last.1,
            (1.0 - last.1 / peak.1) * 100.0
        );
        assert!(peak.0 > 0.0, "{id} 峰值不在零滑移");
        assert!(peak.1 > 0.0);
    }
}

#[test]
fn peak_then_fade_for_every_class() {
    // 每个类别都必须“先升后降”——没有衰减就是纯饱和，不是刷子
    for id in ["90gp", "bgtx", "4wdr", "msv0", "bamo", "doff", "goka"] {
        let c = curve(id, 30.0);
        let peak_idx = c
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.1.total_cmp(&b.1.1))
            .map(|(i, _)| i)
            .unwrap();
        assert!(peak_idx > 0, "{id}: 峰值在第一个点");
        assert!(
            peak_idx < c.len() - 1,
            "{id}: 力一直单调上升到上限，没有衰减（峰值 idx={peak_idx}）"
        );
        let after = c.last().unwrap().1;
        let peak = c[peak_idx].1;
        assert!(after < peak, "{id}: 末值 {after} 不小于峰值 {peak}");
    }
}

#[test]
fn slick_vs_street_vs_offroad_grip_ordering() {
    let g = |id: &str| {
        let c = curve(id, 30.0);
        c.iter().map(|x| x.1).fold(0.0f32, f32::max)
    };
    let slick = g("90gp");
    let semi = g("bgtx");
    let street = g("msv0");
    let rally = g("bamo");
    let offroad = g("doff");
    println!(
        "峰值力: 光头 {slick:.0} 半热熔 {semi:.0} 街胎 {street:.0} 拉力 {rally:.0} 越野 {offroad:.0}"
    );
    assert!(slick > semi, "光头应强于半热熔");
    assert!(semi > street, "半热熔应强于街胎");
    assert!(street > rally, "街胎应强于拉力胎");
}

#[test]
fn combined_slip_eats_longitudinal_grip() {
    // 刷子模型的核心：转向时纵向能力必然下降（摩擦圆）
    let t = BrushTire::new(build_profile("45gt", None), 3500.0);
    let straight = t.force_from_normalized_slip(0.2, 0.0, 4000.0, 1.0, 0.0);
    let turning = t.force_from_normalized_slip(0.2, 0.5, 4000.0, 1.0, 0.0);
    println!(
        "直线制动 fx={:.0} | 边转边刹 fx={:.0}（降 {:.0}%）, fy={:.0}",
        straight.fx,
        turning.fx,
        (1.0 - turning.fx / straight.fx) * 100.0,
        turning.fy
    );
    assert!(turning.fx < straight.fx * 0.95, "组合滑移应降低纵向力");
}

#[test]
fn restitution_at_peak_is_physical() {
    // 峰值滑移应落在物理合理区间：
    // 街胎 ~10-20% 滑移率，光头胎更早（峰值滑移小）
    for id in ["msv0", "90gp"] {
        let c = curve(id, 30.0);
        let peak = c
            .iter()
            .cloned()
            .fold((0.0, 0.0), |a, b| if b.1 > a.1 { b } else { a });
        // 峰值处的归一化滑移（无量纲 u/L）即峰值滑移率量级
        let peak_ratio = peak.0;
        println!(
            "{id}: 峰值归一化滑移 {:.2}（{:.1}%）",
            peak.0,
            peak_ratio * 100.0
        );
        assert!(
            peak_ratio > 0.01 && peak_ratio < 0.60,
            "{id} 峰值滑移率 {peak_ratio} 不合理"
        );
    }
}

#[test]
fn normalized_shape_peaks_at_one_before_full_slip() {
    // 归一化后峰值必须正好是 1.0（μ_peak 即实际峰值抓地），
    // 且峰值要落在全滑移（φ=1）之前。
    for id in ["90gp", "bgtx", "4wdr", "msv0", "bamo", "doff", "goka"] {
        let t = BrushTire::new(build_profile(id, None), 3500.0);
        let peak = t.normalized_shape(t.shape_peak_phi);
        println!(
            "{id}: φ_peak={:.3} shape(φ_peak)={:.4}",
            t.shape_peak_phi, peak
        );
        assert!(
            (peak - 1.0).abs() < 1e-3,
            "{id}: 归一化峰值应为 1.0，实际 {peak}"
        );
        assert!(
            t.shape_peak_phi > 0.3 && t.shape_peak_phi < 1.0,
            "{id}: 峰值应落在附着区内，φ_peak={}",
            t.shape_peak_phi
        );
    }
}

#[test]
fn static_kinetic_ratio_is_physical() {
    // μ_static / μ_kinetic：峰值与「峰值后 1.9×φ」的力之比，真实轮胎 1.05–1.6。
    for id in ["90gp", "bgtx", "4wdr", "msv0", "bamo", "doff", "goka"] {
        let t = BrushTire::new(build_profile(id, None), 3500.0);
        let peak = t.normalized_shape(t.shape_peak_phi);
        let slide_phi = (t.shape_peak_phi * 1.9).max(1.1);
        let slide = t.normalized_shape(slide_phi);
        let ratio = peak / slide.max(1e-6);
        println!(
            "{:6} {:?}: μs/μk = {:.3} (peak {:.3} @ φ={:.3}, slide {:.3} @ φ={:.3})",
            id, t.profile.class, ratio, peak, t.shape_peak_phi, slide, slide_phi
        );
        assert!(
            (1.05..1.60).contains(&ratio),
            "{id}: μs/μk = {ratio} 不合理"
        );
        assert!(slide < peak, "{id}: 峰值后没有衰减");
    }
}

fn tire(id: &str) -> BrushTire {
    BrushTire::new(build_profile(id, None), 3500.0)
}

#[test]
fn self_aligning_moment_is_pneumatic_trail() {
    // 小滑移极限：|Mz| = |Fy|·a/3。独立于实现地验证杠杆，而不是重算同一条公式。
    let t = tire("45gt");
    let a = t.contact_half_length_at(3000.0);
    let small = t.force_from_normalized_slip(0.0, 0.005, 3000.0, 1.0, 0.0);
    let expected = -small.fy * small.trail_m;
    assert!(
        (small.mz - expected).abs() < expected.abs() * 1e-4,
        "Mz 应等于 -Fy·trail: Mz {} vs {}",
        small.mz,
        expected
    );
    // 小侧向滑移的拖距应接近 a/3（用更小的 sy 趋近极限）。
    let tiny = t.force_from_normalized_slip(0.0, 1e-4, 3000.0, 1.0, 0.0);
    let a3 = a / 3.0;
    assert!(
        (tiny.trail_m - a3).abs() < a3 * 0.05,
        "小滑移拖距应趋近 a/3: {} vs {a3}",
        tiny.trail_m
    );
    assert!(small.trail_m < a3 && small.trail_m > 0.0);

    // 拖距随滑移单调缩短，且不超过 a/3。
    let f1 = t.force_from_normalized_slip(0.0, 0.05, 3000.0, 1.0, 0.0);
    let f2 = t.force_from_normalized_slip(0.0, 1.0, 3000.0, 1.0, 0.0);
    let tp1 = -f1.mz / f1.fy;
    let tp2 = -f2.mz / f2.fy;
    assert!(
        tp1 > 0.0 && tp1 <= a / 3.0 * 1.001,
        "拖距应不超过 a/3: {tp1} vs {}",
        a / 3.0
    );
    assert!(tp2 < tp1, "拖距应随滑移缩短: {tp1} -> {tp2}");

    // 左右镜像、与 Fy 反号。
    for v_lat in [-2.0, -0.5, 0.5, 2.0] {
        let f = t.force_from_normalized_slip(0.0, v_lat, 3000.0, 1.0, 0.0);
        assert!(f.mz * f.fy <= 0.0, "Mz 应与 Fy 反号: {f:?}");
        let g = t.force_from_normalized_slip(0.0, -v_lat, 3000.0, 1.0, 0.0);
        assert!(
            (f.mz + g.mz).abs() < 1e-4,
            "左右不镜像: {} vs {}",
            f.mz,
            g.mz
        );
    }
}

#[test]
fn self_aligning_moment_is_zero_without_lateral_force() {
    let t = tire("45gt");
    for v_sx in [0.05, 0.2, 0.8] {
        let f = t.force_from_normalized_slip(v_sx, 0.0, 3000.0, 1.0, 0.0);
        assert!(f.fx.abs() > 0.0);
        assert!(f.mz.abs() < 1e-6, "纯纵向不应有 Mz: {f:?}");
    }
    // 侧偏过零：Mz 随 sy 连续趋零且左右反号。
    let mut prev_mz = 0.0;
    for sy in [-1e-3f32, -1e-4, 0.0, 1e-4, 1e-3] {
        let f = t.force_from_normalized_slip(0.05, sy, 3000.0, 1.0, 0.0);
        assert!(
            f.mz.abs() <= f.fy.abs() * f.trail_m + 1e-4,
            "Mz 应为 -Fy·trail: {f:?}"
        );
        if sy == 0.0 {
            assert!(f.mz.abs() < 1e-6 && f.fy.abs() < 1e-6);
        }
        if prev_mz != 0.0 {
            assert!(f.mz.abs() < 1.0 || f.mz * prev_mz > 0.0, "Mz 不连续: {f:?}");
        }
        prev_mz = f.mz;
    }
}

#[test]
fn self_aligning_moment_fades_at_full_slide() {
    let t = tire("45gt");
    let f = t.force_from_normalized_slip(0.0, 20.0, 3000.0, 1.0, 0.0);
    assert!(f.phi > 1.0, "应已全滑移: φ={}", f.phi);
    assert!(f.mz.abs() < 1e-6, "全滑移 Mz 应趋零: {f:?}");
}

#[test]
fn peak_slip_ratio_is_consistent_across_nominal_loads() {
    // 同一个 nominal 基准必须贯穿刚度反解、μ 载荷敏感、印迹长度、峰值滑移率：
    // 任意 nominal 下，fz=nominal 处 σ_sl = 1/Cx，故峰值滑移 =
    // shape_peak_phi / Cx（设计值），且不随 nominal 改变。
    for id in ["45gt", "msv0", "doff"] {
        let profile = build_profile(id, None);
        let cx = profile.brush_stiffness_long.max(1.0);
        let mut design: Option<f32> = None;
        for nominal in [2450.0f32, 3500.0, 3800.0] {
            let t = BrushTire::new(profile, nominal);
            let peak = t.peak_slip_ratio(nominal);
            let want = t.shape_peak_phi / cx;
            assert!(
                (peak - want).abs() < want * 1e-4,
                "{id} nominal={nominal}: peak_slip={peak} 应≈设计值 {want}"
            );
            // 与 1/Cx 的关系也保持固定（差一个形状峰值因子）。
            assert!(
                (peak * cx / t.shape_peak_phi - 1.0).abs() < 1e-4,
                "{id} nominal={nominal}: peak*Cx/phi_peak 应为 1"
            );
            // 印迹半长在名义载荷处等于 a0；μ 在名义载荷处等于 μ_peak。
            assert!((t.contact_half_length_at(nominal) - t.contact_half_length_m).abs() < 1e-6);
            assert!((t.mu_for_load(nominal) - profile.mu_peak).abs() < 1e-6);
            // 侧向峰值滑移本身的基准：饱和侧向力应为有限正值（形状/μ
            // 归一化不随 nominal 漂移由上面的 contact/mu 检查覆盖）。
            let f_lat = t
                .force_from_normalized_slip(0.0, 1e5, nominal, 1.0, 0.0)
                .fy
                .abs();
            assert!(f_lat.is_finite() && f_lat > 0.0);
            if let Some(d) = design {
                assert!((peak - d).abs() < d * 1e-5);
            } else {
                design = Some(peak);
            }
        }
        assert!(design.is_some());
    }
}

#[test]
fn negative_camber_raises_and_positive_camber_lowers_lateral_mu() {
    let t = BrushTire::new(build_profile("45gt", None), 3500.0);
    let fz = 3500.0;
    let fy = |camber: f32| {
        t.force_from_normalized_slip(0.0, 50.0, fz, 1.0, camber)
            .fy
            .abs()
    };
    let zero = fy(0.0);
    let neg = fy(-0.05);
    let pos = fy(0.05);
    println!("lat force @camber -0.05/0/+0.05: {neg:.1} / {zero:.1} / {pos:.1}");
    assert!(
        neg > zero * 1.005,
        "负 camber 应抬高侧向峰值: {neg} vs {zero}"
    );
    assert!(
        pos < zero * 0.995,
        "正 camber 应惩罚侧向峰值: {pos} vs {zero}"
    );
    assert!(neg > zero && zero > pos);

    // 极大滑移（椭圆裁剪后）的侧向力上限必须随 camber 修正：
    // 纯滑移力 (= 摩擦上限) 与含 camber thrust 的合力都落在同一 camber 椭圆内。
    let peak_lat = |camber: f32| {
        // 用侧向极大滑移：需要从力反推上限，直接比较 clip 前 camber thrust 的影响
        let mu = t.mu_for_load(fz);
        let f_zero = t.force_from_normalized_slip(0.0, 1e6, fz, 1.0, 0.0);
        (mu * fz, f_zero.fy.abs())
    };
    let (_, z_zero) = peak_lat(0.0);
    for camber in [-0.05, 0.05] {
        let f = t.force_from_normalized_slip(1e3, 1e6, fz, 1.0, camber);
        let mu = t.mu_for_load(fz);
        let lat_mu = t
            .force_from_normalized_slip(0.0, 1e6, fz, 1.0, camber)
            .fy
            .abs()
            / (mu * fz);
        let r = (f.fx / (mu * fz)).hypot(f.fy / (mu * fz * lat_mu));
        assert!(
            r <= 1.0 + 1e-4,
            "camber {camber}: 合力 ({:.1}, {:.1}) 超出 camber 裁剪椭圆 r={r:.3}",
            f.fx,
            f.fy
        );
        assert!(f.fx.is_finite() && f.fy.is_finite());
    }
    let neg_clip = t
        .force_from_normalized_slip(0.0, 1e6, fz, 1.0, -0.05)
        .fy
        .abs();
    let zero_clip = z_zero;
    let pos_clip = t
        .force_from_normalized_slip(0.0, 1e6, fz, 1.0, 0.05)
        .fy
        .abs();
    assert!(
        neg_clip > zero_clip && zero_clip > pos_clip,
        "camber 裁剪上限应体现正/负差异: {neg_clip}/{zero_clip}/{pos_clip}"
    );
}
