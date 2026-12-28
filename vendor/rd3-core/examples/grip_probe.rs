//! Reproducible tire bench. Run `python3 tools/grip_probe.py [car_id]` from the workspace.
use glam::Vec3;
use rd3_core::{
    assets::AssetRoot,
    sim::{FlatGround, SUBSTEP_HZ, TireInput, Vehicle, VehicleState, nominal_load_n},
};
use std::{
    fs,
    io::{BufWriter, Write},
    path::PathBuf,
};

const SPEED: f32 = 30.0;
const DT: f32 = 1.0 / SUBSTEP_HZ;

fn build(root: &AssetRoot, id: &str) -> Vehicle {
    let car = root.car(id).expect("car");
    let wheel = root.wheel_geometry(id).expect("wheel geometry");
    let dims = root.body_dims(id).ok().flatten();
    let axles = root.axle_z_positions(id).ok().flatten();
    rd3_core::support::vehicle_with_wheel_and_body(&car, wheel, dims.map(|d| d.0), axles, dims)
}

// Clamp the test rig at the same position, speed and spin for each millisecond.
// Retain the vehicle's internal tire lag between steps. Measure FL, using pure
// lateral slip so rolling resistance does not enter Fy. This is not a road test.
fn rig(v: &mut Vehicle, pose: VehicleState, angle: f32, steps: usize) -> (f32, f32) {
    let mut s = pose;
    s.velocity = Vec3::new(SPEED * angle.to_radians().tan(), 0.0, SPEED);
    for (i, w) in s.wheels.iter_mut().enumerate() {
        w.spin_vel = SPEED / v.params().wheel_radius(i);
    }
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    for _ in 0..steps {
        *v.state_mut() = s;
        v.step(&ground, &Default::default(), DT);
    }
    let w = v.state().wheels[0];
    (w.load_n, -w.force_lat_n)
}

fn main() -> std::io::Result<()> {
    let id = std::env::args().nth(1).unwrap_or_else(|| "45gt".into());
    let out = PathBuf::from("target/grip").join(&id);
    fs::create_dir_all(&out)?;
    let csv = |name: &str| BufWriter::new(fs::File::create(out.join(name)).unwrap());
    let root = AssetRoot::from_env();
    let mut v = build(&root, &id);
    let nominal = nominal_load_n(v.params());
    let tire = *v.brush();
    println!(
        "{id} {:?} F0={nominal:.2} N, mu={}, Cx={}, Cy={}, L_long={} m, L_lat={} m",
        tire.profile.class,
        tire.profile.mu_peak,
        tire.profile.brush_stiffness_long,
        tire.profile.brush_stiffness_lat,
        tire.profile.relaxation_length_long_m,
        tire.profile.relaxation_length_lat_m
    );
    let mut curves = csv("curves.csv");
    writeln!(
        curves,
        "load_ratio,fz_n,kappa,alpha_deg,fx_n,fy_n,mz_nm,phi"
    )?;
    for ratio in [0.5, 1.0, 2.0] {
        let fz = nominal * ratio;
        for k in [0.0, 0.02, 0.04, 0.08] {
            for i in 0..=1200 {
                let angle = i as f32 * 0.01;
                let f = tire.steady_force(TireInput {
                    v_long: k * SPEED,
                    v_lat: -angle.to_radians().tan() * SPEED,
                    wheel_surface_speed: SPEED,
                    fz,
                    surface_mu_scale: 1.0,
                    camber_rad: 0.0,
                });
                writeln!(
                    curves,
                    "{ratio},{fz},{k},{angle},{},{},{},{}",
                    f.fx, f.fy, f.mz, f.phi
                )?;
            }
        }
        for i in 1..=2500 {
            let k = i as f32 * 0.0001;
            let f = tire.steady_force(TireInput {
                v_long: k * SPEED,
                v_lat: -0.0,
                wheel_surface_speed: SPEED,
                fz,
                surface_mu_scale: 1.0,
                camber_rad: 0.0,
            });
            writeln!(
                curves,
                "{ratio},{fz},{k},0,{},{},{},{}",
                f.fx, f.fy, f.mz, f.phi
            )?;
        }
    }
    let mut loads = csv("rig.csv");
    writeln!(loads, "ratio,fz_n,alpha_deg,brush_mu,vehicle_mu")?;
    for i in 4..=40 {
        let target = nominal * i as f32 / 20.0;
        let h = v.params().cg_height_m;
        let (mut lo, mut hi) = (h - 0.08, h + 0.08);
        for _ in 0..22 {
            let mid = (lo + hi) * 0.5;
            v.place(Vec3::Y * mid, 0.0);
            let pose = *v.state();
            if rig(&mut v, pose, 0.0, 1).0 > target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        v.place(Vec3::Y * ((lo + hi) * 0.5), 0.0);
        let pose = *v.state();
        let (fz, _) = rig(&mut v, pose, 0.0, 1);
        assert!(
            (fz / target - 1.0).abs() < 0.001,
            "fixture could not reach {target} N"
        );
        let peak = (0..=3000)
            .map(|j| {
                let angle = j as f32 * 0.01;
                let f = tire.steady_force(TireInput {
                    v_long: SPEED,
                    v_lat: -SPEED * angle.to_radians().tan(),
                    wheel_surface_speed: SPEED,
                    fz,
                    surface_mu_scale: 1.0,
                    camber_rad: 0.0,
                });
                (angle, -f.fy)
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap();
        let (_, vehicle_fy) = rig(&mut v, pose, peak.0, 150);
        writeln!(
            loads,
            "{},{fz},{},{},{}",
            i as f32 / 20.0,
            peak.0,
            peak.1 / fz,
            vehicle_fy / fz
        )?;
    }
    for vy in [-1e-5, -0.0, 0.0, 1e-5] {
        let f = tire.steady_force(TireInput {
            v_long: 0.01 * SPEED,
            v_lat: -vy,
            wheel_surface_speed: SPEED,
            fz: nominal,
            surface_mu_scale: 1.0,
            camber_rad: 0.0,
        });
        println!("k=1% vlat={vy:+} m/s Fy={:+.5} N Mz={:+.6} Nm", f.fy, f.mz);
    }
    let mut fleet = csv("fleet.csv");
    writeln!(fleet, "id,class,fz_n,peak_pct,peak_deg,mu")?;
    for entry in root.top().expect("manifest").cars {
        let car = build(&root, &entry.car_id);
        let t = car.brush();
        let fz = nominal_load_n(car.params());
        // Equivalent slips kappa and tan(alpha) share the same brush input.
        let (slip, mu) = (0..=10000)
            .map(|j| {
                let s = j as f32 * 0.0001;
                let f = t.steady_force(TireInput {
                    v_long: s * SPEED,
                    v_lat: 0.0,
                    wheel_surface_speed: SPEED,
                    fz,
                    surface_mu_scale: 1.0,
                    camber_rad: 0.0,
                });
                (s, f.fx / fz)
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
            .unwrap();
        writeln!(
            fleet,
            "{},{:?},{fz},{},{},{mu}",
            entry.car_id,
            t.profile.class,
            slip * 100.0,
            slip.atan().to_degrees()
        )?;
    }
    Ok(())
}
