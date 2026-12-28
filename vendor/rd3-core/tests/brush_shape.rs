//! Fixed-strength SLS curves at prescribed wheel speed and cold friction.
#[path = "support/sls.rs"]
mod sls;
use rd3_core::sim::{BrushTire, TireForce};
use rd3_core::tire_profile::build_profile;

fn tire(id: &str) -> BrushTire {
    BrushTire::new(build_profile(id, None), 3500.)
}
fn force(t: &BrushTire, sx: f32, sy: f32, fz: f32, camber: f32) -> TireForce {
    sls::steady(t, fz, 30., -30. * sy, 30. * (1. + sx), camber)
}

#[test]
fn fixed_strength_saturates_for_every_class() {
    for id in ["90gp", "bgtx", "4wdr", "msv0", "bamo", "doff", "goka"] {
        let t = tire(id);
        let cap = t.mu_for_load(4000.) * 4000.;
        let mut onset = None;
        for sx in (0..=60)
            .map(|i| i as f32 * 0.01)
            .chain([1., 2., 4., 8., 12.])
        {
            let fx = force(&t, sx, 0., 4000., 0.).fx;
            assert!(fx <= cap * 1.0001, "{id} sx={sx} fx={fx}");
            if sx == 0. {
                assert!(fx.abs() < 1e-3);
            } else {
                assert!(fx > 0.);
            }
            if fx >= 0.95 * cap {
                onset.get_or_insert(sx);
            }
            if sx == 12. {
                // Fresh tread still has to load at entry, even at high spin.
                assert!(fx > 0.95 * cap, "{id} fx={fx} cap={cap}");
                let mut locked = sls::Rig::new(&t, 4000., 0., 96);
                locked.drive(-30. * sx, 0., 0.);
                locked.step(0.001);
                let saturated = locked.step(0.001);
                assert!((saturated.fx / cap - 1.).abs() < 1e-3, "{id}: {saturated:?}");
            }
        }
        // Fixed μ has a plateau, so measure first 95% capacity, not an arbitrary argmax.
        let onset = onset.unwrap();
        println!(
            "{id} {:?}: 95% grip at {onset}, cap={cap} N",
            t.profile.class
        );
        if matches!(id, "msv0" | "90gp") {
            assert!(onset > 0.01 && onset < 0.60, "{id} onset={onset}");
        }
    }
}

#[test]
fn slick_vs_street_vs_offroad_grip_ordering() {
    let grip = |id| force(&tire(id), 1., 0., 4000., 0.).fx;
    let [slick, semi, street, rally, offroad] = ["90gp", "bgtx", "msv0", "bamo", "doff"].map(grip);
    println!("slick={slick} semi={semi} street={street} rally={rally} offroad={offroad}");
    assert!(slick > semi && semi > street && street > rally);
}

#[test]
fn combined_slip_eats_longitudinal_grip() {
    let t = tire("45gt");
    let straight = force(&t, 0.2, 0., 4000., 0.);
    let turning = force(&t, 0.2, 0.5, 4000., 0.);
    assert!(turning.fx > 0. && turning.fy > 0. && turning.fx < straight.fx * 0.95);
}

#[test]
fn self_aligning_moment_is_pneumatic_trail() {
    let t = tire("45gt");
    let a = t.contact_half_length_at(3000.);
    // Independent full-stick limit: integrate the constant-rate SLS ramp along
    // the patch. In the elastic limit this reduces to a/3.
    let mut total = 0.;
    let mut moment = 0.;
    for i in 0..4096 {
        let x = a as f64 * (1. - (i as f64 + 0.5) / 2048.);
        let age = (a as f64 - x) / 30.;
        let m = &t.material;
        let stress = m.k.y * age - m.k1.y * m.tau * (-age / m.tau).exp_m1();
        total += stress;
        moment += x * stress;
    }
    let ramp_trail = (-moment / total) as f32;
    let lateral = |sy| force(&t, 0., sy, 3000., 0.);
    let tiny = lateral(1e-4);
    assert!(
        (tiny.trail_m - ramp_trail).abs() < ramp_trail * 0.05,
        "{} vs {ramp_trail}",
        tiny.trail_m
    );
    let small = lateral(0.005);
    assert!(small.trail_m < a / 3. && small.trail_m > 0.);
    let partial = lateral(0.05);
    assert!(partial.trail_m > 0. && partial.trail_m <= a / 3. * 1.001);
    assert!(lateral(1.).trail_m < partial.trail_m);
    for sy in [0.005, 0.05, 0.5, 2.] {
        let f = lateral(sy);
        let g = lateral(-sy);
        assert!((f.mz + g.mz).abs() < 1e-4);
        if f.slide_ratio < 0.99 {
            assert!(f.mz * f.fy < 0., "{f:?}");
        } else {
            // Resolve the residual center-of-pressure ripple separately.
            let mut fine = sls::Rig::new(&t, 3000., 0., 512);
            fine.drive(30., -30. * sy, 30.);
            let resolved = fine.rolling(1000.);
            assert!(resolved.trail_m.abs() < 1e-4, "{resolved:?}");
            assert!((f.mz - resolved.mz).abs() < 0.05 * a * f.fy.abs());
        }
    }
    // Check the solver's reported trail directly, before averaging.
    let mut rig = sls::Rig::new(&t, 3000., 0., 96);
    rig.drive(30., -0.15, 30.);
    rig.rolling(1000.);
    let f = rig.step(0.001);
    assert!((f.mz + f.fy * f.trail_m).abs() < f.mz.abs() * 1e-4);
}

#[test]
fn self_aligning_moment_is_zero_without_lateral_force() {
    let t = tire("45gt");
    for sx in [0.05, 0.2, 0.8] {
        let f = force(&t, sx, 0., 3000., 0.);
        assert!(f.fx > 0. && f.mz.abs() < 1e-6 && f.fy.abs() < 1e-6, "{f:?}");
    }
    let mut prev = 0.;
    for sy in [-1e-3, -1e-4, 0., 1e-4, 1e-3] {
        let f = force(&t, 0.05, sy, 3000., 0.);
        if prev != 0. {
            assert!(f.mz.abs() < 1. || f.mz * prev > 0., "{f:?}");
        }
        prev = f.mz;
    }
}

#[test]
fn self_aligning_moment_fades_at_full_slide() {
    let f = force(&tire("45gt"), 0., 20., 3000., 0.);
    assert!(f.slide_ratio > 0.99 && f.trail_m.abs() < 1e-4, "{f:?}");
}

#[test]
fn nominal_load_sets_geometry_grip_and_small_slip_stiffness() {
    for id in ["45gt", "msv0", "doff"] {
        let profile = build_profile(id, None);
        let mut design = None::<f32>;
        for nominal in [2450., 3500., 3800.] {
            let t = BrushTire::new(profile, nominal);
            assert!((t.contact_half_length_at(nominal) - t.contact_half_length_m).abs() < 1e-6);
            assert!((t.mu_for_load(nominal) - profile.mu_peak).abs() < 1e-6);
            let slope = force(&t, 0.001, 0., nominal, 0.).fx / (0.001 * nominal);
            assert!(slope > 0. && slope.is_finite());
            if let Some(d) = design {
                assert!((slope / d - 1.).abs() < 0.05, "{id}: {slope} vs {d}");
            }
            design = Some(slope);
            let fy = force(&t, 0., 1., nominal, 0.).fy;
            assert!((fy / (nominal * profile.mu_peak * profile.lat_mu_scale) - 1.).abs() < 0.01);
        }
    }
}

#[test]
fn negative_camber_raises_and_positive_camber_lowers_lateral_mu() {
    let t = tire("45gt");
    let fz = 3500.;
    let fy = |camber| force(&t, 0., 1., fz, camber).fy.abs();
    let zero = fy(0.);
    assert!(fy(-0.05) > zero * 1.005 && fy(0.05) < zero * 0.995);
    for camber in [-0.05, 0.05] {
        let f = force(&t, 0.2, 1., fz, camber);
        let r = (f.fx / (t.mu_for_load(fz) * fz)).hypot(f.fy / fy(camber));
        assert!(r <= 1.0001, "camber {camber}: {f:?} r={r}");
    }
}
