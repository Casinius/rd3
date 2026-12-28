//! SLS transient response, vehicle wheel rotation and load transfer.
#[path = "support/pose.rs"]
mod pose;
#[path = "support/sls.rs"]
mod sls;
use glam::Vec3;
use rd3_core::{
    assets::{AssetRoot, CarData, Mech, MechFile},
    geom::Hit,
    sim::{DiscPatch, FlatGround, SUBSTEP_HZ, SurfaceProbe, Vehicle, VehicleInput},
};
use sls::{Rig, steady};

const DT: f32 = 1.0 / SUBSTEP_HZ;
const SPEED: f32 = 30.0;
const GROUND: FlatGround = FlatGround {
    height: 0.0,
    surface: 0,
};

/// `45gt` 的光头胎档案 + 1200 kg 测试质量：μ_peak 1.85。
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
        pose::hold_pose(v, s);
        v.step(&GROUND, &Default::default(), DT);
    }
    let w = v.state().wheels[0];
    (w.load_n, w.force_lat_n, w.slip_angle, w.slip_ratio)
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
fn vehicle_matches_uniform_sls() {
    let mut v = slick_vehicle();
    let (fz, fy, ..) = rig(&mut v, 0.05f32.atan().to_degrees(), 400);
    let expected = sls::front_wheel(&v, fz, SPEED, SPEED * 0.05).fy;
    assert!(
        expected < 0. && (fy - expected).abs() <= expected.abs().max(1.) * 0.05,
        "{fy} vs {expected}"
    );
    assert!(v.tread(0).unwrap().mean_deflection(2)[1].abs() > 1e-5);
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
fn sls_stiffens_with_shorter_residence() {
    let v = slick_vehicle();
    let b = v.brush();
    for load in [0.5, 2.] {
        let fz = load * nominal_fz(&v);
        let run = |speed| steady(b, fz, speed, 0.001 * speed, 1.001 * speed, 0.);
        let slow = run(0.5);
        let fast = run(30.);
        assert!(
            fast.fx > slow.fx && slow.fx > 0. && fast.fy < slow.fy && slow.fy < 0.,
            "{slow:?} vs {fast:?}"
        );
    }
}

#[test]
fn held_shear_relaxes_to_equilibrium_on_material_time_scale() {
    let v = slick_vehicle();
    let b = v.brush();
    let mut r = Rig::new(b, nominal_fz(&v), 0., 96);
    let tau = b.material.tau as f32;
    r.drive(-0.001, 0.001, 0.);
    r.step(tau);
    r.drive(0., 0., 0.);
    // Successive equal windows have the same equilibrium term; the
    // Maxwell contribution decays by exp(-1), even for step-mean force.
    let a = r.step(tau);
    let c = r.step(tau);
    let d = r.step(tau);
    for (x, y, z) in [(a.fx, c.fx, d.fx), (-a.fy, -c.fy, -d.fy)] {
        assert!(x > y && y > z && z > 0.);
        assert!(
            ((y - z) / (x - y) - (-1f32).exp()).abs() < 1e-3,
            "{x} {y} {z}"
        );
    }
}

#[test]
fn continuity_across_zero_v_long() {
    let v = slick_vehicle();
    let b = v.brush();
    let fz = nominal_fz(&v);
    let cap = b.mu_for_load(fz) * fz;
    let mut near = None::<(f32, f32)>;
    for speed in [-1., -0.01, -1e-4, 0., 1e-4, 0.01, 1.] {
        let mut r = Rig::new(b, fz, 0., 96);
        r.drive(speed, 0.5, speed + 0.002);
        r.mean(DT, 500);
        let f = r.step(DT);
        assert!(
            r.wheel
                .state()
                .mean_deflection(0)
                .iter()
                .all(|x| x.is_finite())
        );
        assert!(f.fy < 0. && f.fx.hypot(f.fy) <= cap * 1.2);
        if speed.abs() <= 1e-4 {
            if let Some((x, y)) = near {
                assert!((f.fx - x).hypot(f.fy - y) < 0.01 * cap);
            }
            near = Some((f.fx, f.fy));
        }
    }
}

#[test]
fn zero_speed_creep_builds_state_to_plateau() {
    let v = slick_vehicle();
    let b = v.brush();
    let fz = nominal_fz(&v);
    let cap = b.mu_for_load(fz) * fz;
    let mut r = Rig::new(b, fz, 0., 96);
    r.drive(0., 0., 0.005);
    r.mean(DT, 999);
    let first = r.step(DT);
    assert!(first.fx > 0.5 * cap, "{first:?} cap={cap}");
    r.mean(DT, 4999);
    let last = r.step(DT);
    assert!(
        last.fx >= first.fx - 1. && last.fx > 0.95 * cap && last.fx <= 1.0001 * cap,
        "{first:?} {last:?}"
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
    let u = v.tread(0).unwrap().mean_deflection(2);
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
    let u_end = v.tread(0).unwrap().mean_deflection(2);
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
fn static_lateral_deflection_yields_force_without_artificial_trail() {
    let v = slick_vehicle();
    let mut r = Rig::new(v.brush(), 3000., 0., 96);
    let rest = r.step(DT);
    assert!(rest.fy.abs() < 1e-6 && rest.mz.abs() < 1e-3);
    r.drive(0., -5., 0.);
    let f = r.step(DT);
    assert!(r.wheel.state().mean_deflection(0)[1] > 1e-5);
    assert!(f.fy > 1. && f.mz.abs() < 1e-3);
    r.drive(0., 0., 0.);
    assert!(r.step(DT).fy > 1.);
    let mut long = Rig::new(v.brush(), 3000., 0., 96);
    long.drive(0., 0., 0.005);
    assert!(long.step(DT).mz.abs() < 1e-6);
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
    let run = |vy, cam| steady(b, fz, 10., vy, 10., cam);
    let a = run(-3., 0.);
    let c = run(3., 0.);
    assert!((a.fy + c.fy).abs() < a.fy.abs().max(1.) * 1e-3);
    assert!((a.mz + c.mz).abs() < 1e-3);
    let peak = |cam| run(-10., cam).fy;
    assert!(peak(-0.05) > peak(0.) && peak(0.) > peak(0.05));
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
        for sx in [0.02, 0.1, 0.5, 2.0] {
            for sy in [0.02, 0.1, 0.5, 2.0] {
                for camber in [-0.05, 0.0, 0.05] {
                    let f = steady(v.brush(), fz, SPEED, -sy * SPEED, SPEED * (1. + sx), camber);
                    let p = v.brush().profile;
                    let fmax_side =
                        mu * fz * (p.lat_mu_scale * (1. - camber * p.camber_gain)).min(1.2);
                    let r = (f.fx / (mu * fz)).hypot(f.fy / fmax_side.max(1e-3));
                    assert!(r <= 1.0001, "load {load} sx {sx} sy {sy}: r={r:.3}");
                    assert!(f.fx.is_finite() && f.fy.is_finite());
                }
            }
        }
    }
}

#[test]
fn airborne_unloads_and_place_resets_all_four_wheels() {
    let mut v = slick_vehicle();
    for i in 0..4 {
        assert!(v.tread(i).is_some() && v.tread_solution(i).is_some());
    }
    assert!(v.tread(4).is_none() && v.tread_solution(4).is_none());
    rig(&mut v, 2., 200);
    assert!(v.tread(0).unwrap().mean_deflection(2)[1].abs() > 1e-6);
    v.state_mut().position.y += 1.;
    let mut stored = v.tread(0).unwrap().stored_j();
    for _ in 0..10 {
        v.step(&GROUND, &Default::default(), DT);
        let next = v.tread(0).unwrap().stored_j();
        assert!(next > 0. && next < stored);
        let step = &v.tread_solution(0).unwrap().step;
        assert_eq!(step.friction_heat_j, 0.);
        assert!(step.visco_heat_j > 0.);
        stored = next;
    }
    for (i, w) in v.state().wheels.iter().enumerate() {
        assert!(w.force_long_n == 0. && w.force_lat_n == 0.);
        let t = v.tread(i).unwrap();
        assert!((0..5).all(|k| t.active(k).is_empty()));
    }
    v.place(Vec3::Y * v.params().cg_height_m, 0.);
    rig(&mut v, 2., 200);
    assert!(v.tread(0).unwrap().mean_deflection(2)[1].abs() > 1e-6);
    let before = v.tread(0).unwrap().history(2, 0);
    assert!(before.contact_s > 0.);
    v.place(Vec3::Y * v.params().cg_height_m, 0.);
    assert_eq!(v.tread(0).unwrap().history(2, 0), before);
    for i in 0..4 {
        let t = v.tread(i).unwrap();
        assert_eq!(t.stored_j(), 0.);
        for k in 0..5 {
            assert!(t.active(k).is_empty());
            assert_eq!(t.mean_deflection(k), [0., 0.]);
        }
    }
}

#[test]
fn vehicle_turn_slip_moment_opposes_yaw() {
    for steer in [0.0f32, 0.3] {
        // turn_mz includes pneumatic trail. Prescribe pure rolling at the
        // tested wheel center so the only slip gradient is due to yaw.
        let input = VehicleInput {
            steer,
            ..Default::default()
        };
        let mut fixture = slick_vehicle();
        fixture.step(&GROUND, &input, DT);
        for (i, contact) in fixture.state().wheels.iter().enumerate() {
            let forward = glam::Quat::from_rotation_y(contact.steer) * Vec3::Z;
            for yaw in [0.0f32, 0.5, -0.5] {
                let mut v = slick_vehicle();
                let mut s = *v.state();
                s.angular_velocity = Vec3::Y * yaw;
                s.velocity = 10. * forward - s.angular_velocity.cross(contact.point - s.position);
                for (k, w) in s.wheels.iter_mut().enumerate() {
                    w.spin_vel = 10. / v.params().wheel_radius(k);
                }
                *v.state_mut() = s;
                v.step(&GROUND, &input, DT);
                let w = &v.state().wheels[i];
                assert!(w.contact);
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
        (0..5).any(|k| v
            .tread(0)
            .unwrap()
            .mean_deflection(k)
            .iter()
            .any(|x| x.abs() > 1e-6)),
        "active 截面状态没有建立"
    );
}

#[test]
fn turn_moment_is_finite_at_zero_speed() {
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
