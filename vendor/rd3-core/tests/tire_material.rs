//! Integration diagnostics for the SLS solver. No external assets.
use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::{FlatGround, Vehicle, VehicleInput};

const GROUND: FlatGround = FlatGround {
    height: 0.,
    surface: 0,
};
fn car() -> Vehicle {
    let mut v = rd3_core::support::vehicle(&CarData {
        car_id: "45gt".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    });
    v.place(Vec3::Y * v.params().cg_height_m, 0.);
    v
}

#[test]
fn material_commit_heat_and_respawn() {
    let mut v = car();
    for k in 0..4 {
        assert_eq!(v.tread(k).unwrap().time_s(0), 0.);
        assert_eq!(v.tread_solution(k).unwrap().step.heat_j, 0.);
    }
    let dt = 0.001;
    for _ in 0..300 {
        v.step(&GROUND, &VehicleInput::default(), dt);
    }
    v.state_mut().wheels[0].spin_vel = 80.;
    let mut temperature = v.wheel_thermal(0);
    let airspeed = v.state().velocity.length();
    let spin = v.state().wheels[0].spin;
    let before = v.tread(0).unwrap().history(2, 0);
    v.step(&GROUND, &VehicleInput::default(), dt);
    let s = v.tread_solution(0).unwrap();
    assert!(s.step.heat_j > 0.);
    assert_eq!(s.step.heat_j, s.step.friction_heat_j + s.step.visco_heat_j);
    assert!(s.residual_nms.abs() <= 3e-4);
    for k in 0..4 {
        for lane in 0..5 {
            assert_eq!(v.tread(k).unwrap().time_s(lane), 301. * dt as f64);
        }
    }
    assert_eq!(
        v.state().wheels[0].spin,
        (spin + s.step.delta_angle).rem_euclid(std::f32::consts::TAU)
    );
    temperature.step_with_airspeed(s.step.heat_j / dt, 0., airspeed, dt);
    assert_eq!(v.wheel_thermal(0).tire_temp_c, temperature.tire_temp_c);
    let history = v.tread(0).unwrap().history(2, 0);
    assert!(history.heat_j > before.heat_j);
    assert!((history.contact_s - before.contact_s - dt).abs() < 1e-6);
    v.place(Vec3::Y * 100., 0.);
    assert_eq!(v.state().wheels[0].spin, 0.);
    assert_eq!(v.wheel_thermal(0).tire_temp_c, temperature.tire_temp_c);
    assert_eq!(v.tread(0).unwrap().history(2, 0), history);
    assert_eq!(v.tire_patch_deflection(0), [0.; 2]);
    assert!(v.tread(0).unwrap().active(2).is_empty());
    v.state_mut().wheels[0].spin_vel = 40.;
    v.step(&GROUND, &VehicleInput::default(), dt);
    assert_eq!(v.state().wheels[0].spin, 40. * dt);
    assert_eq!(v.tread(0).unwrap().history(2, 0), history);
}

#[test]
#[ignore = "SLS-C-v1 stationary force and 100-0 km/h migration report"]
fn migration_car() {
    for dt in [0.001, 1. / 600.] {
        let mut v = car();
        let mut peak = [0f32; 2];
        for i in 0..900 {
            v.step(&GROUND, &VehicleInput::default(), dt);
            if i >= 300 {
                for w in v.state().wheels {
                    peak[0] = peak[0].max(w.force_long_n.abs());
                    peak[1] = peak[1].max(w.force_lat_n.abs());
                }
            }
        }
        let start = v.state().position.z;
        let speed = 100. / 3.6;
        v.set_velocity(Vec3::Z * speed);
        for k in 0..4 {
            let r = v.params().wheel_radius(k);
            v.state_mut().wheels[k].spin_vel = speed / r;
        }
        let brake = VehicleInput {
            brake: 1.,
            ..Default::default()
        };
        for _ in 0..10000 {
            v.step(&GROUND, &brake, dt);
            if v.state().velocity.z < 0.1 {
                break;
            }
        }
        assert!(v.state().velocity.z < 0.1);
        eprintln!(
            "SLS-C-v1 dt={dt} stationary_peak_N={peak:?} brake_m={}",
            v.state().position.z - start
        );
    }
}
