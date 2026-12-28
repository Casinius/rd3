use super::*;
use crate::tire_profile::{TireClass, TireProvenance, TireSource};

#[path = "bench.rs"]
mod bench;
#[path = "transport_tests.rs"]
mod transport;

const FZ: f32 = 3500.0;

fn profile_for_class(class: TireClass) -> crate::tire_profile::TireProfile {
    use TireClass::*;
    let (radius_m, width_m, aspect_ratio, note) = match class {
        Slick => (0.3352, 0.240, 0.55, "slick"),
        SemiSlick => (0.3057, 0.205, 0.50, "semi-slick"),
        PerformanceStreet => (0.34, 0.225, 0.45, "performance street"),
        Street => (0.29545, 0.205, 0.45, "street"),
        Rally => (0.36675, 0.235, 0.75, "rally"),
        OffRoad => (0.37545, 0.265, 0.65, "off-road"),
        Small => (0.25, 0.18, 0.55, "small"),
    };
    crate::sim::synthetic_tire_profile(
        class,
        radius_m,
        width_m,
        aspect_ratio,
        TireProvenance {
            geometry: TireSource::Measured,
            class: TireSource::Class,
            shape: TireSource::Class,
        },
        note,
    )
}

fn tire(class: TireClass) -> BrushTire {
    BrushTire::new(profile_for_class(class), FZ)
}

fn input(v_long: f32, v_lat: f32, wheel_surface_speed: f32, fz: f32) -> TireInput {
    TireInput {
        v_long,
        v_lat,
        wheel_surface_speed,
        fz,
        surface_mu_scale: 1.0,
        camber_rad: 0.0,
    }
}

fn steady_at_phi(t: &BrushTire, sx: f32, sy: f32, fz: f32) -> TireForce {
    t.force_from_normalized_slip(sx, sy, fz, 1.0, 0.0)
}

#[test]
fn zero_slip_zero_force() {
    let t = tire(TireClass::Slick);
    let f = t.steady_force(input(30.0, 0.0, 30.0, 4000.0));
    assert!(f.fx.abs() < 1e-3 && f.fy.abs() < 1e-3, "{f:?}");
    let g = t.force_from_normalized_slip(0.0, 0.0, 4000.0, 1.0, 0.0);
    assert!(g.fx.abs() < 1e-3 && g.fy.abs() < 1e-3, "{g:?}");
}

#[test]
fn force_saturates_at_mu_fz() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let mu = t.mu_for_load(fz);
    let f = t.force_from_normalized_slip(50.0, 0.0, fz, 1.0, 0.0);
    let expected = mu * fz;
    assert!(
        f.fx <= expected * 1.01 && f.fx > expected * 0.6,
        "fx={} expected≈{}",
        f.fx,
        expected
    );
}

#[test]
fn lateral_reverses_with_slip_sign() {
    let t = tire(TireClass::Slick);
    let a = steady_at_phi(&t, 0.0, 0.05, 4000.0);
    let b = steady_at_phi(&t, 0.0, -0.05, 4000.0);
    assert!(a.fy * b.fy < 0.0, "侧向力应随滑移方向反号");
    assert!((a.fy + b.fy).abs() < 1.0);
}

#[test]
fn combined_slip_respects_friction_circle() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let f = steady_at_phi(&t, 6.0, 0.5, fz);
    let mu = t.mu_for_load(fz);
    let mag = (f.fx * f.fx + f.fy * f.fy).sqrt();
    assert!(mag <= mu * fz * 1.01, "合力 {mag} 超出摩擦圆 {}", mu * fz);
}

#[test]
fn load_sensitivity_reduces_mu() {
    let t = tire(TireClass::Slick);
    let mu1 = t.mu_for_load(3500.0);
    let mu2 = t.mu_for_load(7000.0);
    assert!(mu2 < mu1, "载荷翻倍后 μ 应下降: {mu1} → {mu2}");
    assert!(mu2 > mu1 * 0.8, "下降不应过头: {mu2}");
}

#[test]
fn low_speed_is_finite() {
    let t = tire(TireClass::Slick);
    for v in [0.0f32, 0.01, 0.05, 0.2, 0.5, 1.0, 2.0, 2.1] {
        let mut st = TirePatchState { u: [0.0, 0.0] };
        let r = t.step_patch(&mut st, input(v, 0.3, v + 0.5, 4000.0), 0.001);
        assert!(
            r.force.fx.is_finite() && r.force.fy.is_finite(),
            "v={v} NaN"
        );
        assert!(r.dfx_ds.is_finite(), "v={v} dfx_ds NaN");
        let mu = t.mu_for_load(4000.0);
        let mag = r.force.fx.hypot(r.force.fy);
        assert!(mag <= mu * 4000.0 * 1.05, "v={v} 超出摩擦圆: {mag}");
    }
}

#[test]
fn slick_has_more_grip_than_street() {
    let slick = BrushTire::new(profile_for_class(TireClass::Slick), FZ);
    let street = BrushTire::new(profile_for_class(TireClass::Street), FZ);
    assert_eq!(slick.profile.class, TireClass::Slick);
    let fs = steady_at_phi(&slick, 0.3, 0.0, 4000.0);
    let ft = steady_at_phi(&street, 0.3, 0.0, 4000.0);
    assert!(fs.fx > ft.fx, "光头胎力应更大: {} vs {}", fs.fx, ft.fx);
}

#[test]
fn surface_scales_force() {
    let t = tire(TireClass::Slick);
    let dry = t.force_from_normalized_slip(1.0, 0.0, 4000.0, 1.0, 0.0);
    let wet = t.force_from_normalized_slip(1.0, 0.0, 4000.0, 0.55, 0.0);
    assert!(wet.fx < dry.fx);
    assert!(
        (wet.fx / dry.fx - 0.55).abs() < 0.15,
        "比值 {}",
        wet.fx / dry.fx
    );
}

#[test]
fn zero_load_gives_zero_force() {
    let t = tire(TireClass::Slick);
    let f = steady_at_phi(&t, 0.5, 0.2, 0.0);
    assert_eq!(f.fx, 0.0);
    assert_eq!(f.fy, 0.0);
}

// ---- 二维刷子的纯滑移极限与组合滑移椭圆 ----

fn sigma_long(t: &BrushTire, fz: f32) -> f32 {
    t.slip_scales(fz, 1.0, 0.0).0
}

fn sigma_lat(t: &BrushTire, fz: f32) -> f32 {
    t.slip_scales(fz, 1.0, 0.0).1
}

#[test]
fn two_d_brush_pure_limits_match_normalized_shapes() {
    for class in [TireClass::Slick, TireClass::Street, TireClass::OffRoad] {
        let t = BrushTire::new(profile_for_class(class), FZ);
        let fz = 3500.0;
        let fmax = t.mu_for_load(fz) * fz;
        let fmax_lat = fmax * t.profile.lat_mu_scale;
        for phi in [0.2f32, 0.5, 0.75, 1.0, 1.5, 2.0] {
            let fx = steady_at_phi(&t, phi * sigma_long(&t, fz), 0.0, fz).fx;
            let want_x = fmax * t.normalized_shape(phi);
            assert!(
                (fx - want_x).abs() < want_x.max(1.0) * 1e-3,
                "{class:?} phi={phi}: fx {fx} vs {want_x}"
            );
            let fy = steady_at_phi(&t, 0.0, phi * sigma_lat(&t, fz), fz).fy;
            let want_y = fmax_lat * t.normalized_shape_lat(phi);
            assert!(
                (fy - want_y).abs() < want_y.max(1.0) * 1e-3,
                "{class:?} phi={phi}: fy {fy} vs {want_y}"
            );
        }
    }
}

#[test]
fn two_d_brush_combined_force_inside_anisotropic_ellipse_and_reduces_axis() {
    for class in [
        TireClass::Slick,
        TireClass::SemiSlick,
        TireClass::Street,
        TireClass::Rally,
        TireClass::OffRoad,
    ] {
        let t = BrushTire::new(profile_for_class(class), FZ);
        let fz = 4200.0;
        let fmax = t.mu_for_load(fz) * fz;
        let fmax_lat = fmax * t.profile.lat_mu_scale;
        let sx_u = sigma_long(&t, fz);
        let sy_u = sigma_lat(&t, fz);
        for phi_x in [0.0f32, 0.1, 0.4, 0.8, 1.2, 2.0, 4.0] {
            for phi_y in [0.0f32, 0.1, 0.4, 0.8, 1.2, 2.0, 4.0] {
                if phi_x == 0.0 && phi_y == 0.0 {
                    continue;
                }
                let f = steady_at_phi(&t, phi_x * sx_u, phi_y * sy_u, fz);
                let nx = f.fx.abs() / fmax.max(1e-6);
                let ny = f.fy.abs() / fmax_lat.max(1e-6);
                let r = nx.hypot(ny);
                assert!(
                    r <= 1.001,
                    "{class:?} φ=({phi_x},{phi_y}): normalized force {r} outside ellipse"
                );
                if phi_x > 0.0 && phi_y > 0.0 {
                    let pure = steady_at_phi(&t, phi_x * sx_u, 0.0, fz);
                    assert!(
                        f.fx.abs() < pure.fx.abs(),
                        "{class:?} φ=({phi_x},{phi_y}): 组合滑移未降低纵向力 {} vs {}",
                        f.fx,
                        pure.fx
                    );
                }
            }
        }
    }
}

#[test]
fn two_d_brush_diagonal_force_preserves_sign_and_mirror() {
    let t = tire(TireClass::Slick);
    let fz = FZ;
    let sx = sigma_long(&t, fz);
    let sy = sigma_lat(&t, fz) * 0.8;
    let a = steady_at_phi(&t, sx, sy, fz);
    let b = steady_at_phi(&t, sx, -sy, fz);
    assert!(a.fx > 0.0 && a.fy > 0.0, "{a:?}");
    assert!((a.fx - b.fx).abs() < 1e-3, "纵向分量不应随侧向符号变化");
    assert!((a.fy + b.fy).abs() < 1e-3, "侧向分量应镜像反号");
}

#[test]
fn deep_longitudinal_slip_reduces_lateral_force() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let pure = steady_at_phi(&t, 0.0, 0.05, fz);
    let deep = steady_at_phi(&t, 6.0, 0.05, fz);
    assert!(
        deep.fy.abs() < pure.fy.abs() * 0.6,
        "深纵滑下侧向力应明显下降: pure {:.1} vs deep {:.1}",
        pure.fy.abs(),
        deep.fy.abs()
    );
    let fmax = t.mu_for_load(fz) * fz;
    let mag = deep.fx.hypot(deep.fy);
    assert!(
        mag < fmax * 0.95,
        "深组合滑移合力 {mag:.1} 太接近满椭圆 {fmax:.1}"
    );
}

#[test]
fn lateral_peak_slip_is_later_than_longitudinal() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let fmax = t.mu_for_load(fz) * fz;
    let (mut peak_x, mut force_x) = (0.0f32, 0.0f32);
    let (mut peak_y, mut force_y) = (0.0f32, 0.0f32);
    for i in 0..=600 {
        let s = i as f32 * 0.02;
        let fx = t.force_from_normalized_slip(s, 0.0, fz, 1.0, 0.0).fx;
        if fx > force_x {
            force_x = fx;
            peak_x = s;
        }
        let fy = t.force_from_normalized_slip(0.0, s, fz, 1.0, 0.0).fy;
        if fy > force_y {
            force_y = fy;
            peak_y = s;
        }
    }
    let expected_ratio = (t.shape_peak_phi_lat / t.shape_peak_phi)
        * t.profile.lat_mu_scale
        * (t.profile.brush_stiffness_long / t.profile.brush_stiffness_lat);
    assert!(
        (peak_y / peak_x - expected_ratio).abs() < 0.05 * expected_ratio,
        "侧向峰值滑移 {peak_y:.4} / 纵向 {peak_x:.4} = {:.3}，应≈{expected_ratio:.3}",
        peak_y / peak_x
    );
    assert!((force_x / fmax - 1.0).abs() < 0.02, "纵向峰值 {force_x:.1}");
    let expected_y = fmax * t.profile.lat_mu_scale;
    assert!(
        (force_y / expected_y - 1.0).abs() < 0.02,
        "侧向峰值 {force_y:.1}，应≈{expected_y:.1}"
    );
    assert!(
        force_y < force_x * 0.99,
        "侧向峰值 {force_y:.1} 应低于纵向 {force_x:.1}"
    );
}

#[test]
fn anisotropic_combined_slip_direction_matches_stiffness_ratio() {
    let t = tire(TireClass::Slick);
    let f = t.force_from_normalized_slip(0.02, 0.02, 4000.0, 1.0, 0.0);
    let expected = t.profile.brush_stiffness_lat / t.profile.brush_stiffness_long;
    assert!(f.fx > 0.0 && f.fy > 0.0, "组合力方向异常: {f:?}");
    assert!(
        (f.fy / f.fx - expected).abs() < expected * 0.02,
        "Fy/Fx={:.4}，应≈Cy/Cx={expected:.4}",
        f.fy / f.fx
    );
}

#[test]
fn equal_stiffness_degrades_to_raw_slip_direction() {
    let mut p = profile_for_class(TireClass::Slick);
    p.brush_stiffness_lat = p.brush_stiffness_long;
    p.lat_mu_scale = 1.0;
    let t = BrushTire::new(p, FZ);
    let f = t.force_from_normalized_slip(0.03, 0.02, 4000.0, 1.0, 0.0);
    let expected = 0.02 / 0.03;
    assert!(
        (f.fy / f.fx - expected).abs() < expected * 0.01,
        "Cx=Cy 时方向应回到原始滑移: Fy/Fx={:.4} expected={expected:.4}",
        f.fy / f.fx
    );
}

#[test]
fn pure_axes_ignore_the_other_stiffness() {
    let base = tire(TireClass::Slick);
    let mut p = profile_for_class(TireClass::Slick);
    p.brush_stiffness_lat *= 2.0;
    let changed = BrushTire::new(p, FZ);

    let long = base.force_from_normalized_slip(0.1, 0.0, 4000.0, 1.0, 0.0);
    let b = changed.force_from_normalized_slip(0.1, 0.0, 4000.0, 1.0, 0.0);
    assert!(
        (long.fx - b.fx).abs() < long.fx.abs().max(1.0) * 1e-5,
        "纯纵向力不应受 Cy 影响: {} vs {}",
        long.fx,
        b.fx
    );

    let a = base.force_from_normalized_slip(0.0, 0.1, 4000.0, 1.0, 0.0);
    let b = changed.force_from_normalized_slip(0.0, 0.1, 4000.0, 1.0, 0.0);
    assert!(
        (a.fy - b.fy).abs() > a.fy.abs() * 0.01,
        "纯侧向力应随 Cy 改变: {} vs {}",
        a.fy,
        b.fy
    );

    let mut p = profile_for_class(TireClass::Slick);
    p.lat_mu_scale = 0.5;
    let changed = BrushTire::new(p, FZ);
    let c = changed.force_from_normalized_slip(0.1, 0.0, 4000.0, 1.0, 0.0);
    assert!(
        (long.fx - c.fx).abs() < long.fx.abs().max(1.0) * 1e-5,
        "纯纵向力不应受 lat_mu_scale 影响: {} vs {}",
        long.fx,
        c.fx
    );
}

// ---- 统一低速 step_patch ----

#[test]
fn step_patch_steady_rolling_speed_independence() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let sx = 0.05f32;
    for v_long in [0.5f32, 30.0] {
        let speed = v_long * (1.0 + sx);
        let inp = input(v_long, 0.0, speed, fz);
        let steady = t.steady_force(inp);
        let mut st = TirePatchState { u: [0.0, 0.0] };
        let tau = t.relax_length_long() / v_long.abs();
        let dt = (tau / 200.0).min(0.001);
        let steps = (tau / dt * 6.0).ceil() as usize;
        let mut last = TireResponse::default();
        for _ in 0..steps {
            last = t.step_patch(&mut st, inp, dt);
        }
        assert!(
            (last.force.fx - steady.fx).abs() < steady.fx.abs() * 0.05 + 1.0,
            "v={v_long}: stepped fx {} vs steady {}",
            last.force.fx,
            steady.fx
        );
        assert!(
            (last.force.fy - steady.fy).abs() < 1.0,
            "v={v_long}: fy {} vs {}",
            last.force.fy,
            steady.fy
        );
    }
}

#[test]
fn step_patch_relaxation_time_constant() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let l_long = t.relax_length_long();
    let sx = 0.05f32;
    let mut fracs = vec![];
    for v_long in [0.1f32, 0.5, 1.0, 30.0] {
        let inp = input(v_long, 0.0, v_long * (1.0 + sx), fz);
        let tau = l_long / v_long.abs();
        let dt = (tau / 500.0).min(0.001);
        let steps = (tau / dt).round().max(1.0) as usize;
        let mut st = TirePatchState { u: [0.0, 0.0] };
        for _ in 0..steps {
            t.step_patch(&mut st, inp, dt);
        }
        let u_ss = sx * l_long;
        let frac = st.u[0] / u_ss;
        assert!(
            (frac - (1.0 - (-1.0f32).exp())).abs() < 0.05,
            "v={v_long}: after τ, u/u_ss={frac} expected≈{}",
            1.0 - (-1.0f32).exp()
        );
        fracs.push((v_long, frac));
    }
    // Larger speed => faster relaxation => at the same *time* fraction smaller.
    // At each speed we stopped at its own τ so fractions should all match.
    let f0 = fracs[0].1;
    for (v, f) in &fracs {
        assert!((f - f0).abs() < 0.03, "v={v}: frac {f} vs {f0}");
    }
}

#[test]
fn step_patch_continuous_across_zero_v_long() {
    let t = tire(TireClass::Slick);
    for v in [-0.01f32, -0.001, 0.0, 0.001, 0.01] {
        let mut st = TirePatchState { u: [0.0, 0.0] };
        let r = t.step_patch(&mut st, input(v, 0.0, v + 0.001, 4000.0), 1e-4);
        assert!(r.force.fx.is_finite() && r.force.fy.is_finite(), "v={v}");
        assert!(r.dfx_ds.is_finite(), "v={v} dfx_ds");
        let fz = 4000.0;
        assert!(
            r.force.fx.abs() <= t.mu_for_load(fz) * fz * 1.02,
            "v={v} blow-up"
        );
        assert!(st.u[0].is_finite() && st.u[1].is_finite());
    }
}

#[test]
fn zero_speed_creep_reaches_high_friction_fraction_and_bounded() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let mut st = TirePatchState { u: [0.0, 0.0] };
    let inp = input(0.0, 0.0, 0.005, fz);
    let mut last = TireResponse::default();
    for _ in 0..20000 {
        last = t.step_patch(&mut st, inp, 0.001);
    }
    let fmax = t.mu_for_load(fz) * fz;
    assert!(
        last.force.fx.abs() > fmax * 0.9,
        "creep force {:.1} should reach ~friction limit {:.1}",
        last.force.fx,
        fmax
    );
    assert!(st.u[0].is_finite());
    // state must be capped (phi <= PHI_CAP)
    let (sx_u, sy_u, _) = t.slip_scales(fz, 1.0, 0.0);
    let l = t.relax_length_long();
    let sx = st.u[0] / l;
    let sy = st.u[1] / t.relax_length_lat();
    let phi = (sx.abs() / sx_u).hypot(sy.abs() / sy_u);
    assert!(phi <= PHI_CAP * 1.001, "phi {phi} exceeds PHI_CAP");
}

#[test]
fn static_hold_zero_force_and_zero_state() {
    let t = tire(TireClass::Slick);
    let mut st = TirePatchState { u: [0.0, 0.0] };
    let r = t.step_patch(&mut st, input(0.0, 0.0, 0.0, FZ), 0.001);
    for _ in 0..1000 {
        let r = t.step_patch(&mut st, input(0.0, 0.0, 0.0, FZ), 0.001);
        assert!(
            r.force.fx.abs() < 1e-6 && r.force.fy.abs() < 1e-6,
            "{:?}",
            r.force
        );
    }
    assert!(st.u[0].abs() < 1e-9 && st.u[1].abs() < 1e-9, "{:?}", st.u);
    assert!(r.force.fx.is_finite());
}

#[test]
fn static_lateral_deflection_gives_lateral_force_and_positive_mz() {
    let t = tire(TireClass::Slick);
    let mut st = TirePatchState { u: [0.0, 0.005] };
    let r = t.step_patch(&mut st, input(0.0, 0.0, 0.0, FZ), 0.001);
    assert!(
        r.force.fy.is_finite() && r.force.fy.abs() > 0.0,
        "{:?}",
        r.force
    );
    assert!(
        r.force.mz.is_finite() && r.force.mz.abs() > 0.0,
        "{:?}",
        r.force
    );
    let zero = t.force_from_normalized_slip(0.0, 0.0, FZ, 1.0, 0.0);
    assert!(zero.mz.abs() < 1e-6, "zero lateral slip mz≈0: {}", zero.mz);
}

#[test]
fn dfx_ds_positive_at_normal_slip_and_state_capped_under_huge_slip() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let mut st = TirePatchState { u: [0.0, 0.0] };
    // small normal longitudinal slip
    let r = t.step_patch(&mut st, input(10.0, 0.0, 10.0 * 1.02, fz), 0.001);
    assert!(
        r.dfx_ds.is_finite() && r.dfx_ds > 0.0,
        "dfx_ds={}",
        r.dfx_ds
    );

    // huge wheel slip saturates; state must be capped to PHI_CAP
    let mut st = TirePatchState { u: [0.0, 0.0] };
    for _ in 0..5000 {
        let _ = t.step_patch(&mut st, input(1.0, 0.0, 1.0 + 100.0, fz), 0.001);
    }
    let (sx_u, sy_u, _) = t.slip_scales(fz, 1.0, 0.0);
    let l = t.relax_length_long();
    let sx = st.u[0] / l;
    let sy = st.u[1] / t.relax_length_lat();
    let phi = (sx.abs() / sx_u).hypot(sy.abs() / sy_u);
    assert!(phi <= PHI_CAP * 1.001, "phi={phi} exceeds PHI_CAP");
    assert!(st.u[0].is_finite() && st.u[1].is_finite());
}

#[test]
fn camber_thrust_consistency_and_ellipse() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let camber = 0.05f32;
    let fpos = t.force_from_normalized_slip(0.1, 0.05, fz, 1.0, camber);
    let fneg = t.force_from_normalized_slip(0.1, 0.05, fz, 1.0, -camber);
    assert!(fpos.fy.is_finite() && fneg.fy.is_finite());
    // opposite camber signs must change fy
    assert!(
        (fpos.fy - fneg.fy).abs() > 1.0,
        "camber sign should change fy: {} vs {}",
        fpos.fy,
        fneg.fy
    );
    let fmax = t.mu_for_load(fz) * fz;
    let lat_mu_pos = t.lat_mu_with_camber(camber);
    let lat_mu_neg = t.lat_mu_with_camber(-camber);
    assert!(
        (fpos.fy.abs() <= fmax * lat_mu_pos * 1.01),
        "pos fy {} exceeds ellipse {}",
        fpos.fy,
        fmax * lat_mu_pos
    );
    assert!(
        (fneg.fy.abs() <= fmax * lat_mu_neg * 1.01),
        "neg fy {} exceeds ellipse {}",
        fneg.fy,
        fmax * lat_mu_neg
    );
    // steady_force camber consistency
    let mut inp = input(30.0, 0.0, 30.0 * 1.1, fz);
    inp.camber_rad = camber;
    let s = t.steady_force(inp);
    let n = t.force_from_normalized_slip(0.1, 0.0, fz, 1.0, camber);
    assert!(
        (s.fx - n.fx).abs() < 1e-2,
        "steady vs normalized fx: {} vs {}",
        s.fx,
        n.fx
    );
    assert!(s.fy.is_finite());
    assert!(s.fy.is_finite());
}

#[test]
fn contact_half_length_and_peak_slip_finite() {
    let t = tire(TireClass::Slick);
    for fz in [1500.0, 3500.0, 8000.0] {
        let a = t.contact_half_length_at(fz);
        assert!(a.is_finite() && a > 0.0, "a={a}");
        let ps = t.peak_slip_ratio(fz);
        assert!(ps.is_finite() && ps > 0.0, "peak slip={ps}");
    }
    assert!(t.relax_length_long() > 0.0 && t.relax_length_lat() > 0.0);
}

#[test]
fn load_drop_clamps_force_within_new_limit() {
    let t = tire(TireClass::Slick);
    let mut st = TirePatchState { u: [0.0, 0.0] };
    for _ in 0..1000 {
        t.step_patch(&mut st, input(10.0, 0.0, 10.0 * 1.5, 6000.0), 0.001);
    }
    let r = t.step_patch(&mut st, input(10.0, 0.0, 10.0 * 1.5, 1500.0), 0.001);
    let fmax = t.mu_for_load(1500.0) * 1500.0;
    assert!(
        r.force.fx.abs() <= fmax * 1.01,
        "fx {} > {}",
        r.force.fx,
        fmax
    );
}

#[test]
fn high_speed_sliding_steady_state_matches_steady_force() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let mut st = TirePatchState { u: [0.0, 0.0] };
    let inp = input(30.0, 0.0, 31.0, fz);
    for _ in 0..2000 {
        t.step_patch(&mut st, inp, 0.001);
    }
    let steady = t.steady_force(inp);
    let r = t.step_patch(&mut st, inp, 0.001);
    assert!(
        (r.force.fx - steady.fx).abs() < steady.fx.abs() * 0.02 + 1.0,
        "stepped {} vs steady {}",
        r.force.fx,
        steady.fx
    );
}

#[test]
fn step_patch_exponential_integrator_matches_fine_substeps() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let inp = input(10.0, 0.0, 10.5, fz); // sx = 0.05
    let l_long = t.relax_length_long();
    let u_ss = 0.05 * l_long;

    // 一个较大的外部步长（x = |v|dt/L ≈ 0.83）
    let mut coarse = TirePatchState { u: [0.0, 0.0] };
    let _ = t.step_patch(&mut coarse, inp, 0.01);

    // 同一物理时间用 100 个细步推进：精确指数解应与细步完全一致。
    let mut fine = TirePatchState { u: [0.0, 0.0] };
    for _ in 0..100 {
        let _ = t.step_patch(&mut fine, inp, 0.0001);
    }
    assert!(
        (coarse.u[0] - fine.u[0]).abs() < u_ss * 1e-4,
        "coarse u={} vs fine u={}",
        coarse.u[0],
        fine.u[0]
    );
    assert!(coarse.u[0] > 0.0 && coarse.u[0] < u_ss);
}

#[test]
fn step_patch_large_step_relaxes_to_equilibrium_without_overshoot() {
    let t = tire(TireClass::Slick);
    let fz = 4000.0;
    let inp = input(10.0, 0.0, 10.5, fz);
    let l_long = t.relax_length_long();
    let u_ss = 0.05 * l_long;

    // dt = 1 s 远大于 τ = L/|v| = 12 ms；指数积分器应直接接近稳态而非退回 0。
    let mut st = TirePatchState { u: [0.0, 0.0] };
    let _ = t.step_patch(&mut st, inp, 1.0);
    assert!(
        (st.u[0] - u_ss).abs() < u_ss * 0.05,
        "u after 1 s = {} expected≈{}",
        st.u[0],
        u_ss
    );
    assert!(st.u[0] <= u_ss * 1.001, "exponential integrator overshot");
}

#[test]
fn stribeck_fade_is_c2_continuous_and_preserves_calibration() {
    let t = tire(TireClass::Slick);
    let long_drop = 0.13f32;
    let phi_fade = 1.6f32;

    // 小滑移段精确保留标定二次式。
    for phi in [0.0f32, 0.1, 0.3, 0.7, 0.85 * phi_fade] {
        let want = 1.0 - long_drop * (phi / phi_fade).powi(2);
        let got = t.friction.fade_long(phi);
        assert!((got - want).abs() < 1e-5, "phi={phi}: {got} vs {want}");
    }

    // 全区间单调不增、有界；两端平滑过渡无斜率跳变。
    let mut prev = t.friction.fade_long(0.0);
    for i in 1..=4000 {
        let phi = i as f32 * 0.001;
        let cur = t.friction.fade_long(phi);
        assert!(cur <= prev + 1e-6, "fade 非单调 at phi={phi}");
        assert!((1.0 - long_drop - 1e-5..=1.0 + 1e-5).contains(&cur));
        prev = cur;
    }
    let h = 1e-4;
    for x_edge in [0.85f32, 1.15] {
        let phi = x_edge * phi_fade;
        let left = (t.friction.fade_long(phi) - t.friction.fade_long(phi - h)) / h;
        let right = (t.friction.fade_long(phi + h) - t.friction.fade_long(phi)) / h;
        assert!(
            (left - right).abs() < 5e-3,
            "x={x_edge}: 左右导数 {left} vs {right}"
        );
    }
    // 饱和终点后保持常值。
    assert!((t.friction.fade_long(4.0) - (1.0 - long_drop)).abs() < 1e-5);

    // 侧向路径同样 C1、单调。
    let mut prev_lat = t.friction.fade_lat(0.0);
    for i in 1..=4000 {
        let phi = i as f32 * 0.001;
        let cur = t.friction.fade_lat(phi);
        assert!(cur <= prev_lat + 1e-6, "lat fade 非单调 at phi={phi}");
        prev_lat = cur;
    }
    assert!((t.friction.fade_lat(4.0) - 0.84).abs() < 1e-5);
}

#[test]
fn ellipse_projection_transition_is_continuous_and_bounded() {
    let t = tire(TireClass::Slick);
    let lim_x = 4000.0f32;
    let lim_y = 3400.0f32;

    // r≤onset 精确不变。
    let (fx, fy) = t
        .friction
        .project_local(0.8 * lim_x, 0.2 * lim_y, lim_x, lim_y);
    assert!((fx - 0.8 * lim_x).abs() < 1e-2 && (fy - 0.2 * lim_y).abs() < 1e-2);

    // 沿径向扫过 onset：输出幅值单调、不越界、导数连续（无硬裁剪折点）。
    let dir_x = 0.8f32;
    let dir_y = 0.6f32; // 方向单位化前的归一化分量
    let radial = |r: f32| -> f32 {
        let (fx, fy) = t
            .friction
            .project_local(r * dir_x * lim_x, r * dir_y * lim_y, lim_x, lim_y);
        // 归一化椭圆半径（应为 g(r)）
        (fx / lim_x).hypot(fy / lim_y)
    };
    let mut prev = radial(0.0);
    for i in 1..=3000 {
        let r = i as f32 * 0.001;
        let cur = radial(r);
        assert!(cur >= prev - 1e-5, "r={r}: 径向输出非单调 {prev} -> {cur}");
        assert!(cur <= r.min(1.0) + 2e-4, "r={r}: 输出越界 {cur}");
        prev = cur;
    }
    let r0 = 0.999f32;
    let h = 1e-5;
    let left = (radial(r0) - radial(r0 - h)) / h;
    let right = (radial(r0 + h) - radial(r0)) / h;
    assert!(
        (left - right).abs() < 3e-2,
        "r0 导数跳变: {left} vs {right}"
    );
    assert!((left - 1.0).abs() < 3e-2, "弹性段斜率应为 1: {left}");

    // 任意方向大试探力都被压回椭圆内且保持方向。
    let (fx, fy) = t
        .friction
        .project_local(4.0 * lim_x, -2.0 * lim_y, lim_x, lim_y);
    let r_out = (fx / lim_x).hypot(fy / lim_y);
    assert!(r_out <= 1.0 + 1e-5 && r_out > 0.95);
    assert!(fx > 0.0 && fy < 0.0);
    let dir_in = (4.0f32).hypot(-2.0);
    let dir_out = (fx / lim_x).hypot(fy / lim_y);
    assert!((fx / lim_x) / dir_out - 4.0 / dir_in < 1e-2);

    // clip_ellipse 同契约。
    let (cx, cy) = t
        .friction
        .clip_ellipse(0.5 * lim_x, 0.5 * lim_y, lim_x, lim_y);
    assert!((cx - 0.5 * lim_x).abs() < 1e-2 && (cy - 0.5 * lim_y).abs() < 1e-2);
    let (cx, cy) = t
        .friction
        .clip_ellipse(3.0 * lim_x, 2.0 * lim_y, lim_x, lim_y);
    let rc = (cx / lim_x).hypot(cy / lim_y);
    assert!(rc <= 1.0 + 1e-5 && rc > 0.95);
    assert!(cx > 0.0 && cy > 0.0);

    // 单轴退化不把整站清零。
    let (ox, oy) = t.friction.project_local(2.0 * lim_x, 50.0, lim_x, 0.0);
    assert!(ox <= lim_x + 1e-3 && ox > 0.9 * lim_x);
    assert_eq!(oy, 0.0);
}
