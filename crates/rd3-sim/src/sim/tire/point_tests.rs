use super::*;
use crate::sim::tire::BrushTire;
use crate::tire_profile::{TireClass, TireProvenance, TireSource};

const P: f32 = 100_000.0;
const H: f32 = 0.001;

fn tire(class: TireClass) -> BrushTire {
    let profile = crate::sim::synthetic_tire_profile(
        class,
        0.32,
        0.205,
        0.5,
        TireProvenance {
            geometry: TireSource::Class,
            class: TireSource::Class,
            shape: TireSource::Class,
        },
        "point",
    );
    BrushTire::new(profile, 3500.0)
}

fn law() -> PointLaw {
    PointLaw {
        k: Vec2::splat(1e7),
        mu: Vec2::ONE,
        dynamic_ratio: 0.75,
        vc: 2.0,
        bias: 0.0,
    }
}

fn fade(law: PointLaw, velocity: Vec2) -> f32 {
    let d2 = law.dynamic_ratio.powi(2);
    (d2 + (1.0 - d2) / (1.0 + (velocity / law.vc).length_squared())).sqrt()
}

#[test]
fn nanosecond_between_edges_stays_on_the_sliding_branch() {
    let law = PointLaw {
        k: Vec2::new(12399354., 11186947.),
        mu: Vec2::new(1.4117032, 1.3141812),
        dynamic_ratio: 0.83,
        bias: 0.0062832725,
        vc: 2.,
    };
    let old = PointState {
        u: Vec2::new(0.007666044, -5.298857e-5),
        velocity: Vec2::new(0.6700149, -0.0013250526),
    };
    let step = law
        .step(
            old,
            Vec2::new(3.2537542e-10, -2.5551462e-12),
            1.2516976e-9,
            67802.57,
        )
        .unwrap();
    assert!(step.heat >= 0. && step.state.velocity.length() < 1.);
}

#[test]
fn root_on_subdivision_boundary() {
    // A reversal sample at high angular resolution: lambda ≈ 1/3, i.e. t ≈ 1/4.
    let law = PointLaw {
        k: Vec2::new(14738848., 12818253.),
        mu: Vec2::new(1., 0.9),
        ..law()
    };
    let old = PointState {
        u: Vec2::new(-0.0060210335, 0.003823211),
        ..Default::default()
    };
    let step = law
        .step(
            old,
            Vec2::new(-6.3319494e-5, 4.2212996e-5),
            0.000021106498,
            104687.734,
        )
        .unwrap();
    assert!(step.heat > 0.);
    assert!(
        ((step.stress / (law.mu * 104687.734)).length() - fade(law, step.state.velocity)).abs()
            < 2e-6
    );
}

#[test]
fn nominal_slope_and_load_scaling() {
    for class in [TireClass::Street, TireClass::Slick, TireClass::Rally] {
        let t = tire(class);
        let a = t.contact_half_length_m;
        let law = PointLaw::new(&t, t.nominal_fz, 1.0, 0.0);
        let slope = law.k * (2.0 * a * a * t.profile.width_m);
        let s = 1e-5;
        let fx = t.force_from_normalized_slip(s, 0., t.nominal_fz, 1., 0.).fx;
        let fy = t.force_from_normalized_slip(0., s, t.nominal_fz, 1., 0.).fy;
        assert!(
            (Vec2::new(fx, fy) / (slope * s) - Vec2::ONE)
                .abs()
                .max_element()
                < 0.001
        );
        let other = PointLaw::new(&t, 7000., 0.6, -0.04);
        assert_eq!(other.k, law.k);
        assert_eq!(other.mu.x, t.mu_for_load(7000.) * 0.6);
        assert_eq!(other.mu.y, other.mu.x * t.lat_mu_with_camber(-0.04));
    }
}

#[test]
fn elastic_loop_unload_and_clear() {
    let law = law().constant_mu();
    let d = Vec2::new(0.004, -0.003);
    let a = law.step(PointState::default(), d, H, P).unwrap();
    let held = law.step(a.state, Vec2::ZERO, H, P).unwrap();
    assert_eq!(held.state.u, d);
    assert_eq!(held.stress, a.stress);
    let back = law.step(held.state, -d, H, P).unwrap();
    assert_eq!(a.heat + held.heat + back.heat, 0.0);
    assert_eq!(a.iterations + held.iterations + back.iterations, 0);
    assert_eq!(a.work + held.work + back.work, 0.0);
    let low = law.step(a.state, Vec2::ZERO, H, P * 0.2).unwrap();
    assert!((low.stress.length() - P * 0.2).abs() < 0.1);
    assert!(low.heat > 0.0 && low.release > 0.0);
    let clear = law.step(low.state, d, H, 0.0).unwrap();
    assert_eq!(clear.stress, Vec2::ZERO);
    assert_eq!(clear.state.u, Vec2::ZERO);
    assert_eq!(clear.state.velocity, Vec2::ZERO);
    assert_eq!(clear.heat, 0.0);
    assert!((a.work - low.release - low.heat - clear.release).abs() < 1e-4);
}

#[test]
fn combined_normal_return_and_mirror() {
    let law = PointLaw {
        k: Vec2::new(2e7, 0.8e7),
        mu: Vec2::new(1., 0.65),
        ..law()
    };
    let d = Vec2::new(0.024, -0.013);
    let a = law.step(PointState::default(), d, H, P).unwrap();
    let ds = d - a.state.u;
    let n = a.stress / (law.mu * law.mu);
    assert!((ds.normalize() - n.normalize()).length() < 2e-6);
    assert!((ds - H * a.state.velocity).length() < 1e-8);
    assert!((ds.length() - a.slip_m).abs() < 1e-8);
    assert!((a.heat - a.stress.dot(ds)).abs() < 0.001);
    assert!(((a.stress / (law.mu * P)).length() - fade(law, ds / H)).abs() < 2e-6);
    for mirror in [Vec2::new(-1., 1.), Vec2::new(1., -1.)] {
        let b = law.step(PointState::default(), d * mirror, H, P).unwrap();
        assert_eq!(a.stress * mirror, b.stress);
        assert_eq!(a.state.velocity * mirror, b.state.velocity);
        assert_eq!(a.heat, b.heat);
    }
}

#[test]
fn continuation_inside_static_and_at_boundary() {
    let law = law();
    let v = Vec2::X * 4.0;
    let old = PointState {
        u: Vec2::X * (fade(law, v) * P / law.k.x),
        velocity: v,
    };
    for h in [H / 4., H / 8.] {
        let mut state = old;
        for _ in 0..32 {
            let a = law.step(state, v * h, h, P).unwrap();
            assert!(a.stress.x < P);
            assert!((a.state.velocity.x - 4.).abs() < 0.001, "{a:?}");
            assert_eq!(a.jumps, 0);
            state = a.state;
        }
    }
    // 相同试探挠度，静止起步选小根，而续滑不能选 λ=0。
    let h = H / 4.;
    let boundary = Vec2::X * (P / law.k.x);
    let moving = PointState {
        velocity: Vec2::X * 9.,
        ..old
    };
    let a = law.step(moving, boundary - moving.u, h, P).unwrap();
    assert!(a.state.velocity.x > 8., "{a:?}");
    let d = boundary * 1.001;
    let b = law.step(PointState::default(), d, h, P).unwrap();
    assert!(b.state.velocity.x > 0. && b.state.velocity.x < 0.1, "{b:?}");
    let c = law.step(moving, d - moving.u, h, P).unwrap();
    assert!(c.state.velocity.x > 8., "{c:?}");
}

#[test]
fn slows_to_stick_and_reverses() {
    let law = law();
    for h in [H, H * 0.5] {
        let mut state = PointState::default();
        for i in 0..200 {
            let v = (12.0 - i as f32 * 0.1).max(0.0);
            let s = law.step(state, Vec2::X * (v * h), h, P).unwrap();
            assert!(s.heat >= 0. && s.stress.x <= P * 1.00001);
            state = s.state;
        }
        assert_eq!(state.velocity, Vec2::ZERO);
        let positive = law.step(state, Vec2::X * 0.02, h, P).unwrap();
        let reverse = law.step(positive.state, -Vec2::X * 0.04, h, P).unwrap();
        assert!(reverse.state.velocity.x < 0. && reverse.stress.x < 0. && reverse.heat > 0.);
    }
}

#[test]
fn camber_and_degenerate_axis() {
    let t = tire(TireClass::Street);
    let law = PointLaw::new(&t, 3500., 1., 0.04);
    let initial = law.step(PointState::default(), Vec2::ZERO, H, P).unwrap();
    assert!(initial.stress.y < 0.0);
    assert_eq!(initial.heat, 0.0);
    let a = law.step(initial.state, Vec2::Y * 0.001, H, P).unwrap();
    assert!((a.work - a.bias_work - law.energy(a.state)).abs() < 1e-5);
    let mut one = law;
    one.mu.y = 0.;
    let b = one.step(a.state, Vec2::splat(0.05), H, P).unwrap();
    assert_eq!(b.stress.y, 0.0);
    assert!(b.stress.x > 0.0 && b.stress.x <= P);
    assert_eq!(b.release, law.energy(a.state));
    assert!(law.step(a.state, Vec2::ZERO, 0., P).is_err());
    assert!(law.step(a.state, Vec2::NAN, H, P).is_err());
}

#[test]
fn branch_end_retries_and_counts_jump() {
    let law = law();
    let step = law
        .step(PointState::default(), Vec2::X * 0.0105, H * 0.25, P)
        .unwrap();
    assert!(step.jumps > 0 && step.state.velocity.x > 4.0, "{step:?}");
    let stopped = law.step(step.state, -Vec2::X * 0.004, H * 0.25, P).unwrap();
    assert_eq!(stopped.state.velocity, Vec2::ZERO);
    assert!(stopped.stress.x > 0.0 && stopped.stress.x < P);
}

#[test]
fn rate_surface_across_short_residences() {
    let law = PointLaw::new(&tire(TireClass::Street), 3500., 1., -0.06);
    let bias = Vec2::Y * law.bias * P;
    let limits = law.mu * P;
    for h in [1e-7, 1e-5, 0.0000625, 0.00025, 0.0005, H, 1. / 600.] {
        for n in [Vec2::X, Vec2::Y, Vec2::new(-0.6, 0.8)] {
            for speed in [0., 0.05, 2., 20.] {
                let velocity = (n / law.mu).normalize() * speed;
                let old = PointState {
                    velocity,
                    u: (limits * n * fade(law, velocity) - bias) / law.k,
                };
                for i in 0..=500 {
                    let r = 0.75 + i as f32 * 0.001;
                    let d = (limits * n * r - bias) / law.k - old.u;
                    let s = law
                        .step(old, d, h, P)
                        .unwrap_or_else(|e| panic!("{e:?}: {h} {r} {old:?}"));
                    let norm = (s.stress / limits).length();
                    assert!(s.heat >= 0. && norm <= 1.00001);
                    if s.state.velocity != Vec2::ZERO {
                        assert!((norm - fade(law, s.state.velocity)).abs() < 5e-6, "{s:?}");
                    }
                }
            }
        }
    }
}

#[test]
fn energy_loop_refines() {
    let law = law().constant_mu();
    let residual = |n: u32| {
        let mut state = PointState::default();
        let mut stress = Vec2::ZERO;
        let mut error = 0.0;
        let mut scale = 0.0;
        for delta in [0.025, -0.05, 0.025] {
            let d = Vec2::X * (delta / n as f32);
            for _ in 0..n {
                let s = law.step(state, d, 0.1 / n as f32, P).unwrap();
                let work = 0.5 * (stress + s.stress).dot(d);
                assert!((work - s.work).abs() < 0.001);
                error += work - s.heat - s.release;
                scale += work.abs();
                state = s.state;
                stress = s.stress;
            }
        }
        (error - law.energy(state)).abs() / scale
    };
    assert!(residual(128) < residual(32));
    assert!(residual(128) < 0.01);
}
