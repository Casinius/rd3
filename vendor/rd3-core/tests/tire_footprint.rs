//! SLS footprint transport, hysteresis, pneumatic trail and speed convergence.
#[path = "support/pose.rs"]
mod pose;
#[path = "support/sls.rs"]
mod sls;
use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::{BrushTire, FlatGround, SUBSTEP_HZ, Vehicle, VehicleInput};
use rd3_core::tire_profile::build_profile;
use sls::{Rig, steady};

const FZ: f32 = 3500.0;
const V_LONG: f32 = 10.;

fn tire() -> BrushTire {
    BrushTire::new(build_profile("45gt", None), FZ)
}

#[test]
fn footprint_steady_matches_refined_wheel_across_load_camber_combined() {
    let t = tire();
    let cases = [
        (0.02f32, 0.0f32),
        (0.05, 0.0),
        (0.1, 0.0),
        (-0.05, 0.0),
        (0.0, 0.05),
        (0.0, 0.1),
        (0.0, -0.1),
        (0.05, 0.1),
        (-0.05, 0.08),
        (0.1, -0.1),
        (0.02, 0.02),
    ];
    for fz in [1500.0f32, FZ, 7000.0] {
        for camber in [-0.05f32, 0.0, 0.05] {
            for &(sx, sy) in cases.iter() {
                let ws = V_LONG * (1.0 + sx);
                let v_lat = -sy * V_LONG;
                let got = steady(&t, fz, V_LONG, v_lat, ws, camber);
                let mut reference = Rig::new(&t, fz, camber, 192);
                reference.drive(V_LONG, v_lat, ws);
                let want = reference.rolling(4000.);
                let tol_x = want.fx.abs().max(1.0) * 0.05;
                let tol_y = want.fy.abs().max(1.0) * 0.05;
                assert!(
                    (got.fx - want.fx).abs() <= tol_x,
                    "fz={fz} cam={camber} sx={sx} sy={sy}: fx {} vs refined {}",
                    got.fx,
                    want.fx
                );
                assert!(
                    (got.fy - want.fy).abs() <= tol_y,
                    "fz={fz} cam={camber} sx={sx} sy={sy}: fy {} vs refined {}",
                    got.fy,
                    want.fy
                );
                assert!(got.fx.is_finite() && got.fy.is_finite() && got.mz.is_finite());
                let mu = t.mu_for_load(fz);
                // 侧向上限最多 1.2×（lat_mu_scale × camber gain 的代码上限）。
                let r = (got.fx / (mu * fz)).hypot(got.fy / (mu * fz * 1.2));
                assert!(r <= 1.02, "fz={fz} cam={camber} sx={sx} sy={sy}: r={r}");
            }
        }
    }
}

#[test]
fn footprint_material_follows_wheel_rotation_not_chassis_speed() {
    let t = tire();
    for (vx, ws) in [(0., 10.), (10., 0.)] {
        let mut rig = Rig::new(&t, 7000., 0., 96);
        rig.step(0.001);
        let before = rig.wheel.state().active(0).to_vec();
        assert!(!before.is_empty());
        rig.drive(vx, 0., ws);
        let f = rig.mean(0.001, 50);
        let now = rig.wheel.state().active(0);
        assert!(!now.is_empty());
        if ws == 0. {
            assert_eq!(now, before.as_slice());
            assert!(f.fx < 0.);
        } else {
            assert!(now.iter().all(|id| !before.contains(id)));
            assert!(f.fx > 0.);
        }
    }
}

#[test]
fn footprint_zero_lateral_mu_preserves_longitudinal_grip() {
    let mut profile = build_profile("45gt", None);
    profile.lat_mu_scale = 0.;
    let t = BrushTire::new(profile, FZ);
    let want = steady(&tire(), 4000., 10., 0., 12., 0.);
    for vy in [0., 1.] {
        let got = steady(&t, 4000., 10., vy, 12., 0.);
        assert!(got.fx > 50. && got.fy.abs() < 1e-3);
        assert!((got.fx - want.fx).abs() <= want.fx.abs() * 0.08 + 2.);
    }
}

#[test]
fn camber_thrust_is_centered_and_reverse_flips_trail() {
    let t = tire();
    let run = |vx, vy, camber| steady(&t, 4000., vx, vy, vx, camber);
    let cam = run(10., 0., 0.05);
    assert!(cam.fy.abs() > 1. && cam.mz.abs() < 1e-3, "{cam:?}");
    // At 10% lateral slip the fixed-strength interface can already be
    // saturated. Reversing both velocities still mirrors Fy and preserves Mz.
    let forward = run(10., -1., 0.);
    let reverse = run(-10., 1., 0.);
    assert!(forward.fy > 1. && reverse.fy < -1.);
    assert!((forward.fy + reverse.fy).abs() < forward.fy * 0.01);
    assert!((forward.mz - reverse.mz).abs() < 1.);
    for vy in [-0.5, -0.2] {
        let f = run(10., vy, 0.);
        let rev = run(-10., -vy, 0.);
        assert!(
            f.fy > 1. && rev.fy < -1. && f.mz < -1. && rev.mz < -1.,
            "{f:?} {rev:?}"
        );
        assert!(rev.trail_m < 0. && f.trail_m > 0.);
        assert!(run(10., vy, 0.05).mz * f.mz > 0.);
    }
}

#[test]
fn footprint_direction_reversal_has_distributed_hysteresis_and_resticks() {
    let t = tire();
    let mut rig = Rig::new(&t, 4000., 0., 96);
    rig.drive(10., 1., 10.);
    let a = rig.rolling(1000.);
    assert!(a.fy < 0. && rig.wheel.state().mean_deflection(0)[1] < 0.);
    rig.drive(10., -1., 10.);
    let first = rig.step(0.001);
    assert!(first.fy < 0. || first.fy.abs() < a.fy.abs() * 0.2);
    // |Mz| > a |Fy| requires opposite traction signs in the patch.
    let mut mixed = false;
    for i in 0..200 {
        let f = rig.step(0.0001);
        mixed |= f.mz.abs() > t.contact_half_length_at(4000.) * f.fy.abs();
        if i == 49 {
            assert!(f.fy > first.fy);
        }
    }
    assert!(mixed);
    let b = rig.rolling(1000.);
    assert!(b.fy > 0. && (b.fy + a.fy).abs() < a.fy.abs() * 0.05 + 1.);
    let c = rig.mean(0.001, 400);
    assert!((c.fy - b.fy).abs() < b.fy.abs() * 0.02 + 1.);
}

#[test]
fn footprint_pneumatic_trail_decays_and_can_reverse() {
    let t = tire();
    let small = steady(&t, 4000., 10., -0.2, 10., 0.);
    assert!(small.fy > 0. && small.mz < 0. && small.trail_m > 0.001);
    let deep = steady(&t, 4000., 10., -8., 10., 0.);
    assert!(deep.mz.abs() < small.mz.abs() * 0.05 + 1.);
    let mut rig = Rig::new(&t, 4000., 0., 96);
    rig.drive(10., 0.5, 10.);
    rig.mean(0.001, 500);
    rig.drive(10., -0.5, 10.);
    assert!((0..120).any(|_| {
        let f = rig.step(0.001);
        f.fy.abs() > 200. && f.mz * f.fy > 0.
    }));
}

#[test]
fn footprint_stable_at_600_and_1000_hz_low_speed_and_standstill() {
    let t = tire();
    let fz = 4000.0;
    let mu = t.mu_for_load(fz);
    for dt in [1.0 / 1000.0f32, 1.0 / 600.0f32] {
        for (v_long, v_lat, ws) in [
            (0.0f32, 0.0f32, 0.0f32),
            (0.0, 0.0, 0.005),
            (0.001, 0.3, 0.003),
            (0.05, 0.3, 0.05),
            (0.5, 0.5, 0.5),
            (-0.5, -0.5, -0.5),
        ] {
            let mut rig = Rig::new(&t, fz, 0., 96);
            rig.drive(v_long, v_lat, ws);
            let mut last = Default::default();
            for _ in 0..1500 {
                last = rig.step(dt);
            }
            let mag = last.fx.hypot(last.fy);
            assert!(
                mag <= mu * fz * 1.02 + 1.0,
                "dt={dt} v={v_long} lat={v_lat} ws={ws}: force {mag} exceeds friction {}",
                mu * fz
            );
            assert!(
                rig.wheel
                    .state()
                    .mean_deflection(0)
                    .iter()
                    .all(|x| x.is_finite())
            );
        }
    }
}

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

const GROUND: FlatGround = FlatGround {
    height: 0.0,
    surface: 0,
};

#[test]
fn vehicle_high_speed_matches_rolling_sls() {
    for speed in [12.0f32, 25.0, 40.0, 55.0, 75.0] {
        let mut v = slick_vehicle();
        let angle = 3.0f32.to_radians();
        let mut s = *v.state();
        s.velocity = Vec3::new(speed * angle.tan(), 0.0, speed);
        for (i, w) in s.wheels.iter_mut().enumerate() {
            w.spin_vel = speed / v.params().wheel_radius(i);
        }
        for _ in 0..350 {
            pose::hold_pose(&mut v, s);
            v.step(&GROUND, &Default::default(), 1.0 / SUBSTEP_HZ);
        }
        let w = v.state().wheels[0];
        assert!(w.force_lat_n.is_finite() && w.tire_mz_nm.is_finite());
        let expected = steady(v.brush(), w.load_n, speed, speed * angle.tan(), speed, 0.).fy;
        assert!(expected < 0.);
        assert!(
            (w.force_lat_n - expected).abs() <= expected.abs().max(1.0) * 0.10,
            "speed {speed}: vehicle Fy {} vs rolling SLS {}",
            w.force_lat_n,
            expected
        );
    }
}

#[test]
fn vehicle_low_speed_stable_at_600_and_1000_hz_including_wheel_spin() {
    for dt in [1.0 / SUBSTEP_HZ, 1.0 / 600.0] {
        // 静态保持：零力、零状态、无 NaN。
        let mut v = slick_vehicle();
        for _ in 0..300 {
            v.step(&GROUND, &VehicleInput::default(), dt);
        }
        for _ in 0..600 {
            v.step(&GROUND, &VehicleInput::default(), dt);
            for w in v.state().wheels.iter() {
                assert!(w.spin_vel.is_finite());
                assert!(w.force_long_n.is_finite() && w.force_lat_n.is_finite());
                assert!(w.force_long_n.abs() < 1.0 && w.force_lat_n.abs() < 1.0);
            }
        }
        // 低速/制动/手刹：隐式轮速不 NaN、力有界。
        for (label, input) in [
            (
                "launch",
                VehicleInput {
                    throttle: 1.0,
                    ..Default::default()
                },
            ),
            (
                "brake",
                VehicleInput {
                    brake: 1.0,
                    ..Default::default()
                },
            ),
            (
                "handbrake",
                VehicleInput {
                    handbrake: 1.0,
                    ..Default::default()
                },
            ),
        ] {
            let mut vb = slick_vehicle();
            let mut sb = *vb.state();
            sb.velocity = Vec3::new(0.0, 0.0, 10.0);
            for (i, w) in sb.wheels.iter_mut().enumerate() {
                w.spin_vel = 10.0 / vb.params().wheel_radius(i);
            }
            *vb.state_mut() = sb;
            for _ in 0..400 {
                vb.step(&GROUND, &input, dt);
                for w in vb.state().wheels.iter() {
                    assert!(w.spin_vel.is_finite(), "dt={dt} {label}: spin NaN");
                    assert!(w.force_long_n.is_finite() && w.force_lat_n.is_finite());
                    let fmax = vb.brush().mu_for_load(w.load_n.max(1.0)) * w.load_n.max(1.0);
                    assert!(
                        w.force_long_n.abs() < fmax * 1.5 + 500.0,
                        "dt={dt} {label}: fx {} > {}",
                        w.force_long_n,
                        fmax
                    );
                }
            }
        }
    }
}

#[test]
fn footprint_coarse_sweep_matches_fine_reference() {
    let t = tire();
    let run = |hz: usize| {
        let mut rig = Rig::new(&t, 4000., 0., 96);
        rig.drive(40., -0.2, 40.2);
        let dt = 1. / hz as f32;
        rig.mean(dt, hz / 2);
        rig.mean(dt, hz / 2)
    };
    let f_fine = run(2000);
    let f_coarse = run(200);
    assert!(
        (f_coarse.fx - f_fine.fx).abs() <= f_fine.fx.abs() * 0.05 + 2.0,
        "coarse fx {} vs fine {}",
        f_coarse.fx,
        f_fine.fx
    );
    assert!(
        (f_coarse.fy - f_fine.fy).abs() <= f_fine.fy.abs() * 0.05 + 2.0,
        "coarse fy {} vs fine {}",
        f_coarse.fy,
        f_fine.fy
    );
}
