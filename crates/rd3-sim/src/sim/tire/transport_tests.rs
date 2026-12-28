use super::lagrangian::{LagrangianWheel, LaneInput, WheelInput};
use super::*;
use std::f32::consts::TAU;

fn rig() -> (BrushTire, LagrangianWheel, WheelInput) {
    let t = tire(TireClass::Street);
    let w = LagrangianWheel::new(&t, t.profile.radius_m, 96).unwrap();
    let lane = LaneInput {
        load_n: FZ / 5.,
        width_m: t.profile.width_m / 5.,
        ..Default::default()
    };
    (
        t,
        w,
        WheelInput {
            lanes: [lane; 5],
            fz: FZ,
            camber: 0.,
            spin: 0.,
            dt: 0.001,
        },
    )
}

#[test]
fn lock_spin_revisit_and_unload() {
    let (t, mut w, mut i) = rig();
    assert_eq!(w.advance(&t, &i, 0.).unwrap().force.fx, 0.);
    let ids = w.state().active(0).to_vec();
    i.lanes[0].v_long = 20.;
    for _ in 0..4 {
        let s = w.advance(&t, &i, 0.).unwrap();
        assert_eq!(w.state().active(0), ids);
        assert!(s.force.fx < 0. && s.heat_j > 0.);
        assert_eq!(w.state().history(1, 0).heat_j, 0.);
    }
    let history = w.state().history(0, 0);
    let omega = TAU / (32. * i.dt);
    i.lanes[0].v_long = omega * t.profile.radius_m;
    for n in 0..32 {
        let s = w.advance(&t, &i, omega).unwrap();
        i.spin = (i.spin + s.delta_angle).rem_euclid(TAU);
        if n == 15 {
            assert!(!w.state().active(0).contains(&0));
        }
    }
    assert_eq!(w.state().active(0), ids);
    assert!(w.state().mean_deflection(0)[0].abs() < 1e-5);
    assert!(w.state().history(0, 0).contact_s > history.contact_s);
    i.lanes[1].load_n = 0.;
    w.advance(&t, &i, 0.).unwrap();
    assert!(w.state().active(1).is_empty());
    assert!(!w.state().active(0).is_empty());
    let saved = w.state().history(0, 0);
    w.clear_contact();
    assert!(w.state().active(0).is_empty());
    assert_eq!(w.state().history(0, 0), saved);
    i.lanes[0].v_long = 0.;
    assert_eq!(w.advance(&t, &i, 0.).unwrap().force.fx, 0.);
}

#[test]
fn probes_and_errors_do_not_commit() {
    let (t, mut w, mut i) = rig();
    let mut other = rig().1;
    for n in 0..16 {
        let omega = if n < 8 { 60. } else { -60. };
        for v in [0., -400., 30., 500.] {
            w.evaluate(&t, &i, omega, v).unwrap();
        }
        let mut invalid = i;
        invalid.lanes[3].width_m = f32::NAN;
        assert!(w.advance(&t, &invalid, omega).is_err());
        let s = w.advance(&t, &i, omega).unwrap();
        let reference = other.advance(&t, &i, omega).unwrap();
        assert_eq!(s.force.fx, reference.force.fx);
        assert_eq!(s.heat_j, reference.heat_j);
        for id in 0..96 {
            assert_eq!(w.state().history(2, id), other.state().history(2, id));
        }
        i.spin += s.delta_angle;
    }
}

#[test]
fn through_patch_contributes_impulse_and_local_heat() {
    let (t, mut w, mut i) = rig();
    i.spin = -0.65;
    i.lanes[0].surface_thermal = 0.5;
    let s = w.advance(&t, &i, 1300.).unwrap();
    assert!(s.swept > 150 && s.force.fx > 1000. && s.heat_j > 0. && s.release_j > 0.);
    assert!(s.lanes[0].fx < s.lanes[1].fx * 0.6);
    assert!((s.normal_impulse / (FZ * i.dt) - 1.).abs() < 1e-5);
    assert!(!w.state().active(2).contains(&0));
    let transit = w.state().history(2, 0);
    assert!(transit.heat_j > 0.);
    assert!(
        (transit.contact_s - 2. * t.contact_half_length_at(FZ) / (1300. * t.profile.radius_m))
            .abs()
            < 1e-8
    );
    let mut heat = 0.;
    for lane in 0..5 {
        for id in 0..96 {
            heat += w.state().history(lane, id).heat_j;
        }
    }
    assert!((heat / s.heat_j - 1.).abs() < 1e-5);
}

#[test]
fn analytic_impulse_rate_matches_centered_sls_probes() {
    for (speed, side, omega) in [(18., 0.1, 56.), (12., -3., 82.), (-22., 1., -69.)] {
        let (t, mut w, mut i) = rig();
        i.spin = 0.015;
        i.camber = 0.02;
        for (k, lane) in i.lanes.iter_mut().enumerate() {
            lane.v_long = speed;
            lane.v_lat = side;
            lane.surface_thermal = 0.7 + 0.06 * k as f32;
            lane.yaw_rate = 0.45;
        }
        for _ in 0..8 {
            i.spin += w.advance(&t, &i, omega).unwrap().delta_angle;
        }
        let mut rates = [glam::Vec2::ZERO; 5];
        let base = w
            .evaluate_refined(&t, &i, omega, omega, 1., Some(&mut rates))
            .unwrap();
        let eps = 0.02;
        let force = |s: lagrangian::Step| (0..5).map(|k| i.tangent(&s, k).0).sum::<glam::Vec3>();
        let plus = w.evaluate(&t, &i, omega, omega + eps).unwrap();
        let minus = w.evaluate(&t, &i, omega, omega - eps).unwrap();
        assert_eq!(plus.swept, base.swept);
        assert_eq!(minus.swept, base.swept);
        let fd = (force(plus) - force(minus)) / (2. * eps);
        let rate = i.project_rates(rates);
        assert!(
            rate.distance(fd) < 0.05 + 0.02 * fd.length(),
            "{omega}: {rate} vs {fd}"
        );
    }
}

#[test]
fn brake_crossing_relinearizes_and_commits_only_the_final_impulse() {
    let (t, mut w, i) = rig();
    let mut reference = w.clone();
    let rot = rotation::Rotation {
        omega: 0.4,
        torque: 0.,
        brake_capacity: 1500.,
        inertia: 1.,
        forward: glam::Vec3::Z,
    };
    let s = w.solve(&t, &i, rot).unwrap();
    assert_eq!(s.omega, 0.);
    assert!(s.differences > 0 && s.residual_nms.abs() < 2e-4);
    let exact = reference.evaluate(&t, &i, rot.omega, s.omega).unwrap();
    reference.commit_candidate();
    assert_eq!(s.step.heat_j, exact.heat_j);
    assert_eq!(s.step.force.fx, exact.force.fx);
    assert_eq!(w.state().stored_j(), reference.state().stored_j());
    assert_eq!(w.state().time_s(0), i.dt as f64);
}

#[test]
fn free_wheel_torque_and_brake_hold() {
    use super::rotation::Rotation;
    let (t, mut wheel, mut input) = rig();
    let r = t.profile.radius_m;
    let mut rot = Rotation {
        omega: 0.,
        torque: 0.,
        brake_capacity: 0.,
        inertia: 1.2,
        forward: glam::Vec3::Z,
    };
    for index in 0..475 {
        if index == 10 {
            for lane in &mut input.lanes {
                lane.v_long = 12.;
            }
            rot.omega = 14. / r;
        }
        if index == 370 {
            rot.brake_capacity = 1800.;
        }
        let s = wheel.solve(&t, &input, rot).unwrap();
        let residual = rot.inertia * (s.omega - rot.omega)
            - input.dt * (rot.torque - r * s.step.force.fx - s.brake_nm);
        assert!(residual.abs() < 0.0003, "{index}: {residual}");
        if index < 10 {
            assert_eq!(s.omega, 0.);
            assert_eq!(s.step.heat_j, 0.);
        }
        if index == 369 {
            assert!((s.omega * r - 12.).abs() < 0.03);
        }
        if index >= 450 {
            assert_eq!(s.omega, 0.);
        }
        rot.omega = s.omega;
        input.spin = (input.spin + s.step.delta_angle).rem_euclid(TAU);
    }
}

#[test]
fn reversal_is_not_a_stationary_contact() {
    let (t, mut w, i) = rig();
    let out = w.evaluate(&t, &i, 600., -600.).unwrap();
    assert_eq!(out.delta_angle, 0.);
    assert!(out.heat_j > 0. && out.release_j > 0.);
    assert!(out.swept > 70);
}

#[test]
fn mirror_and_moving_patch() {
    let (t, mut w, mut i) = rig();
    i.lanes[0].v_lat = 1.;
    let s = w.evaluate(&t, &i, 100., 100.).unwrap();
    let r = w.evaluate(&t, &i, -100., -100.).unwrap();
    assert!((s.force.fx + r.force.fx).abs() < 0.02);
    assert!((s.force.fy - r.force.fy).abs() < 0.02);
    assert!((s.force.mz + r.force.mz).abs() < 0.002);
    w.advance(&t, &i, 0.).unwrap();
    i.lanes[0].center_angle = 1.;
    w.advance(&t, &i, 0.).unwrap();
    assert!(!w.state().active(0).contains(&0));
    assert!(w.state().active(1).contains(&0));
}

#[test]
fn flight_recovery_and_rotated_landing_ledger() {
    let (t, mut w, mut i) = rig();
    i.lanes[0].v_long = 1.;
    for _ in 0..3 {
        w.advance(&t, &i, 0.).unwrap();
    }
    i.lanes[0].v_long = 0.;
    let m = w.state().material;
    let before = w.state().stored_j();
    i.lanes[0].width_m *= 0.5;
    let resized = w.advance(&t, &i, 0.).unwrap();
    assert!(before > 0.);
    assert!((resized.geometry_j as f64 + 0.5 * before).abs() < 1e-6 * before);

    let mut air = i;
    air.fz = 0.;
    let stored = w.state().stored_j();
    let launch = w.advance(&t, &air, 0.).unwrap();
    let free = w.state().stored_j();
    assert!(free > 0. && launch.release_j > 0. && launch.visco_heat_j > 0.);
    assert!((stored - free - (launch.release_j + launch.heat_j) as f64).abs() < 1e-6 * stored);
    assert!(w.state().active(0).is_empty());

    // No further releases in flight. Keep a measurable residual for the frame change.
    air.dt = (8. * m.free_tau()) as f32;
    let flight = w.advance(&t, &air, 0.).unwrap();
    let remaining = free * (-2. * air.dt as f64 / m.free_tau()).exp();
    assert!((w.state().stored_j() - remaining).abs() < 1e-8 * remaining);
    assert!((flight.heat_j as f64 + remaining - free).abs() < 1e-6 * free);
    assert_eq!(flight.release_j, 0.);
    assert_eq!(flight.heat_j, flight.visco_heat_j);

    // The residual was purely longitudinal. After a quarter turn its zero-traction
    // energy scales with lateral stiffness, then the restored width doubles it.
    i.lanes[0].basis.forward = glam::Vec3::X;
    i.lanes[0].basis.right = -glam::Vec3::Z;
    i.lanes[0].width_m *= 2.;
    let rotated = remaining * m.k.y / m.k.x;
    let mut long_flight = w.clone();
    let landing = w.advance(&t, &i, 0.).unwrap();
    assert!((landing.basis_j as f64 - (rotated - remaining)).abs() < 1e-6 * remaining);
    assert!((landing.geometry_j as f64 - rotated).abs() < 1e-6 * rotated);
    assert_eq!(landing.force.fx, 0.);
    assert_ne!(landing.force.fy, 0.);
    let accounted = w.state().stored_j() + landing.heat_j as f64 + landing.release_j as f64;
    assert!((accounted - 2. * rotated).abs() < 1e-6 * rotated);

    air.dt = 1.;
    let tail = long_flight.advance(&t, &air, 0.).unwrap();
    assert!((tail.heat_j as f64 - remaining).abs() < 1e-6 * remaining);
    let cold = long_flight.advance(&t, &i, 0.).unwrap();
    assert_eq!(cold.heat_j, 0.);
    assert_eq!(cold.force.fx, 0.);
    assert_eq!(cold.force.fy, 0.);
    assert!(long_flight.state().stored_j() < 1e-25);
}

#[test]
fn reset_discards_contact_and_free_energy_without_heat() {
    let (t, mut w, mut i) = rig();
    i.lanes[0].v_long = 2.;
    i.lanes[1].v_lat = 1.;
    w.advance(&t, &i, 0.).unwrap();
    i.lanes[0].load_n = 0.;
    w.advance(&t, &i, 0.).unwrap();
    let saved = w.state().clone();
    assert!(saved.lanes[0].energy(saved.material) > 0. && saved.active(0).is_empty());
    assert!(saved.lanes[1].energy(saved.material) > 0. && !saved.active(1).is_empty());
    w.evaluate(&t, &i, 150., -150.).unwrap();
    assert_eq!(w.clear_contact(), saved.stored_j());
    assert_eq!(w.clear_contact(), 0.);
    assert_eq!(w.state().discarded_j, saved.stored_j());
    assert_eq!(w.state().stored_j(), 0.);
    for lane in 0..5 {
        assert!(w.state().active(lane).is_empty());
        for id in 0..96 {
            assert_eq!(w.state().history(lane, id), saved.history(lane, id));
        }
    }
    let restart = w.advance(&t, &rig().2, 0.).unwrap();
    assert_eq!(restart.heat_j, 0.);
    assert_eq!(restart.release_j, 0.);
    assert_eq!(w.state().stored_j(), 0.);
}

#[test]
fn rejected_candidates_preserve_recovery_and_clone_replay() {
    let (t, mut w, mut i) = rig();
    i.lanes[1].v_lat = 1.;
    let initial = w.advance(&t, &i, 300.).unwrap();
    i.spin += initial.delta_angle;
    let mut reference = w.clone();
    for omega in [-300., 0., 180., -180.] {
        for probe in [500., -300., 500., 0.] {
            w.evaluate(&t, &i, omega, probe).unwrap();
        }
        // Reject after four lanes have already run their trial.
        let mut invalid = i;
        invalid.lanes[4].width_m = f32::NAN;
        assert!(w.advance(&t, &invalid, omega).is_err());
        let expected = reference.advance(&t, &i, omega).unwrap();
        let actual = w.advance(&t, &i, omega).unwrap();
        assert_eq!(actual.force.fx, expected.force.fx);
        assert_eq!(actual.force.fy, expected.force.fy);
        assert_eq!(actual.visco_heat_j, expected.visco_heat_j);
        assert_eq!(actual.friction_heat_j, expected.friction_heat_j);
        assert_eq!(actual.release_j, expected.release_j);
        assert_eq!(w.state().stored_j(), reference.state().stored_j());
        for lane in 0..5 {
            assert_eq!(w.state().time_s(lane), reference.state().time_s(lane));
            assert_eq!(w.state().active(lane), reference.state().active(lane));
            for id in 0..96 {
                assert_eq!(
                    w.state().history(lane, id),
                    reference.state().history(lane, id)
                );
            }
        }
        i.spin += actual.delta_angle;
    }
}
