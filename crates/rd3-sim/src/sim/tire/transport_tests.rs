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
    assert_eq!(w.state().mean_deflection(0), [0.; 2]);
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
    let (t, w, mut i) = rig();
    let mut w = w.with_constant_mu();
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
