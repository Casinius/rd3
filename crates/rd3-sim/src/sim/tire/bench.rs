//! Flat, equal-width/equal-load five-lane tire rig. No world queries, heat feedback or rolling resistance.
use super::*;
use crate::sim::vehicle::footprint_blend_weight;
use std::{
    fs::File,
    hint::black_box,
    io::{BufWriter, Write},
    time::Instant,
};

#[derive(Clone, Copy, Debug)]
enum Model {
    Analytic,
    Distributed,
    Mixed,
}
const MODELS: [Model; 3] = [Model::Analytic, Model::Distributed, Model::Mixed];

#[derive(Clone, Copy)]
struct Frame {
    input: TireInput,
    yaw: f32,
    dt: f32,
}
fn frame(fz: f32, vx: f32, vy: f32, ws: f32) -> Frame {
    Frame {
        input: input(vx, vy, ws, fz),
        yaw: 0.,
        dt: 0.001,
    }
}

#[derive(Clone)]
struct Rig {
    tire: BrushTire,
    model: Model,
    patch: TirePatchState,
    lanes: [FootprintSliceState; 5],
}
impl Rig {
    fn new(tire: BrushTire, model: Model) -> Self {
        Self {
            tire,
            model,
            patch: Default::default(),
            lanes: Default::default(),
        }
    }

    // A sequence of prescribed frames specifies ω via ωR; the radius is fixed per rig.
    fn prescribed(&mut self, frame: Frame) -> TireForce {
        let Frame { input: i, yaw, dt } = frame;
        let t = &self.tire;
        if matches!(self.model, Model::Analytic) {
            return t.step_patch(&mut self.patch, i, dt).force;
        }
        let a = t.contact_half_length_at(i.fz);
        let v = i.v_long.abs();
        let mixed = matches!(self.model, Model::Mixed);
        let weight = if mixed {
            t.step_patch(&mut self.patch, i, dt);
            footprint_blend_weight(a, v, dt)
        } else {
            1.
        };
        let mut out = TireForce::default();
        for (k, state) in self.lanes.iter_mut().enumerate() {
            let offset = (k as f32 - 2.) * 0.2 * t.profile.width_m;
            let vx = i.v_long - yaw * offset;
            let lane = FootprintInput {
                v_long: vx,
                v_lat_grad: yaw,
                fz_slice: i.fz * 0.2,
                ..i.into()
            };
            let dist = t.step_footprint_slice(state, lane, dt);
            let mut fx = dist.fx * weight;
            let mut fy = dist.fy * weight;
            let mut mz = dist.mz * weight;
            if mixed {
                // Flat-road reduction of Vehicle::step, including transverse velocity gradient.
                let sx = self.patch.u[0] / t.relax_length_long()
                    + if v > 1e-6 { (i.v_long - vx) / v } else { 0. };
                let sy = self.patch.u[1] / t.relax_length_lat();
                let force =
                    |s| t.force_from_normalized_slip(sx, s, i.fz, i.surface_mu_scale, i.camber_rad);
                let fb = force(sy);
                let mut local = if vx < 0. { -fb.mz } else { fb.mz };
                if v > 1e-6 && yaw.abs() > 1e-9 && weight < 1. {
                    let slope = (force(sy + 0.001).fy - force(sy - 0.001).fy) / 0.002;
                    local -= a * a / 3. * slope * yaw / v;
                }
                let scale = 0.2 * (1. - weight);
                fx += scale * fb.fx;
                fy += scale * fb.fy;
                mz += scale * local;
            }
            out.fx += fx;
            out.fy += fy;
            out.mz += mz - offset * fx;
        }
        out
    }

    // Separate free-wheel experiment. Same ±ε speed probes as the legacy wheel update.
    fn free(&mut self, mut f: Frame, omega: &mut f32, torque: f32, inertia: f32) -> TireForce {
        let r = self.tire.profile.radius_m;
        let ws = *omega * r;
        let eps = (ws.abs() * 0.001).max(0.002);
        let trial = |speed| {
            let mut copy = f;
            copy.input.wheel_surface_speed = speed;
            self.clone().prescribed(copy).fx
        };
        let mut slope = (trial(ws + eps) - trial(ws - eps)) / (2. * eps);
        if slope < 0. || !slope.is_finite() {
            let l = self.tire.relax_length_long();
            let d = self.tire.state_response(&self.patch, f.input).dfx_ds;
            slope = d.max(0.) * f.dt / (l + f.dt * f.input.v_long.abs());
        }
        *omega += f.dt * (torque - r * trial(ws)) / (inertia + f.dt * r * r * slope);
        f.input.wheel_surface_speed = *omega * r;
        self.prescribed(f)
    }
}

#[test]
fn prescribed_replay_and_mixed_limits() {
    let t = tire(TireClass::Street);
    for model in MODELS {
        let run = || {
            let mut rig = Rig::new(t, model);
            [0., 10., 50., 83.333, -10., 0.].map(|vx| {
                let mut f = frame(FZ, vx, 0.5, vx + 1.);
                f.yaw = 0.12;
                f.input.camber_rad = -0.02;
                f.input.surface_mu_scale = 0.8;
                let x = rig.prescribed(f);
                assert!(x.fx.is_finite() && x.fy.is_finite() && x.mz.is_finite());
                [x.fx, x.fy, x.mz]
            })
        };
        assert_eq!(run(), run());
    }
    for (vx, model) in [(10., Model::Distributed), (85., Model::Analytic)] {
        let f = frame(FZ, vx, -1., vx + 0.8);
        let mut mixed = Rig::new(t, Model::Mixed);
        let mut pure = Rig::new(t, model);
        for _ in 0..60 {
            let x = mixed.prescribed(f);
            let y = pure.prescribed(f);
            assert!(
                (x.fx - y.fx).abs() < 0.01
                    && (x.fy - y.fy).abs() < 0.01
                    && (x.mz - y.mz).abs() < 0.001
            );
        }
    }
}

#[test]
fn street_migration_anchors() {
    for (model, expected_fx, expected_mz) in [
        (Model::Analytic, 1975.726, 29.086),
        (Model::Distributed, 2802.174, 1.646),
        (Model::Mixed, 2802.174, 29.086),
    ] {
        let mut rig = Rig::new(tire(TireClass::Street), model);
        for step in 0..=20 {
            let vx = (20. - step as f32) * 0.1;
            let force = rig.prescribed(frame(FZ, vx, 0., vx + 0.3));
            if step == 20 {
                assert!((force.fx - expected_fx).abs() < 0.1);
            }
        }
        let mut rig = Rig::new(tire(TireClass::Street), model);
        let force = (0..250)
            .map(|_| rig.prescribed(frame(FZ, 300. / 3.6, 4., 90.)))
            .last()
            .unwrap();
        assert!((force.mz - expected_mz).abs() < 0.01);
    }
}

#[test]
fn free_wheel_returns_to_rolling() {
    for model in MODELS {
        let mut rig = Rig::new(tire(TireClass::Street), model);
        let mut omega = 0.;
        for _ in 0..600 {
            rig.free(frame(FZ, 15., 0., 0.), &mut omega, 0., 1.2);
        }
        assert!(
            (omega * rig.tire.profile.radius_m - 15.).abs() < 0.01,
            "{model:?}: {omega}"
        );
    }
}

#[test]
#[ignore = "release CSV capture; set TIRE_OUT to an output directory"]
fn capture_legacy_tire() -> std::io::Result<()> {
    let dir = std::path::PathBuf::from(std::env::var_os("TIRE_OUT").expect("set TIRE_OUT"));
    std::fs::create_dir_all(&dir)?;
    let csv = |name| File::create(dir.join(name)).map(BufWriter::new);
    let mut curves = csv("curves.csv")?;
    let mut stats = csv("metrics.csv")?;
    let mut times = csv("wheel.csv")?;
    writeln!(
        curves,
        "class,model,fz_N,case,step,vx,vy,omega_R,fx_N,fy_N,mz_Nm,p_proxy_W"
    )?;
    writeln!(
        stats,
        "class,model,fz_N,axis,slope_N,peak_N,peak_slip,post_N,t63_ms,d63_m"
    )?;
    writeln!(times, "class,model,fz_N,case,p50_ns,p95_ns")?;
    for class in [TireClass::Street, TireClass::Slick, TireClass::Rally] {
        let t = tire(class);
        for model in MODELS {
            for fz in [FZ / 4., FZ / 2., FZ, 2. * FZ] {
                let prefix = format!("{class:?},{model:?},{fz}");
                let mut record = |name: &str, n: usize, f: Frame, x: TireForce| {
                    let i = f.input;
                    let p = x.fx.hypot(x.fy) * (i.wheel_surface_speed - i.v_long).hypot(i.v_lat);
                    assert!((x.fx + x.fy + x.mz + p).is_finite());
                    writeln!(
                        curves,
                        "{prefix},{name},{n},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{p:.4}",
                        i.v_long, i.v_lat, i.wheel_surface_speed, x.fx, x.fy, x.mz
                    )
                };
                for (name, x, y) in [("long", 1., 0.), ("lat", 0., 1.), ("combined", 0.8, 0.6)] {
                    let slip = |s: f32| frame(fz, 20., -20. * s * y, 20. * (1. + s * x));
                    let project = |f: TireForce| x * f.fx + y * f.fy;
                    let mut steady = |s: f32| -> std::io::Result<f32> {
                        let mut rig = Rig::new(t, model);
                        let f = slip(s);
                        for _ in 0..199 {
                            rig.prescribed(f);
                        }
                        let out = rig.prescribed(f);
                        record(name, 200, f, out)?;
                        Ok(project(out))
                    };
                    let slope = (steady(0.001)? - steady(-0.001)?) / 0.002;
                    let mut peak = (0., 0.);
                    for j in 0..=40 {
                        let s = j as f32 * 0.005;
                        let value = steady(s)?;
                        if value > peak.0 {
                            peak = (value, s);
                        }
                    }
                    let post = steady(0.5)?;
                    let mut rig = Rig::new(t, model);
                    let mut previous = 0.;
                    let mut response = Vec::new();
                    let reverse = format!("reverse_{name}");
                    for step in 1..=400 {
                        let f = slip(if step <= 200 { 0.04 } else { -0.04 });
                        let out = rig.prescribed(f);
                        if step == 200 {
                            previous = project(out);
                        }
                        if step > 200 {
                            response.push(project(out));
                        }
                        if matches!(step, 200..=205 | 210 | 215 | 220 | 230 | 250 | 300 | 400) {
                            record(&reverse, step, f, out)?;
                        }
                    }
                    let threshold = previous + 0.63 * (response[199] - previous);
                    let ms = response.iter().position(|&p| p <= threshold).unwrap() + 1;
                    writeln!(
                        stats,
                        "{prefix},{name},{slope:.3},{:.3},{:.3},{post:.3},{ms},{:.3}",
                        peak.0,
                        peak.1,
                        ms as f32 * 0.02
                    )?;
                }
                for (name, vx, vy, ws) in [
                    ("stick", 20., 0., 20.),
                    ("slide", 20., 2., 23.),
                    ("lock", 20., 0., 0.),
                    ("burnout", 0., 0., 20.),
                    ("blend", 45., 1., 46.),
                    ("fast", 300. / 3.6, 4., 90.),
                ] {
                    let f = frame(fz, vx, vy, ws);
                    let mut rig = Rig::new(t, model);
                    for n in 1..=250 {
                        let out = rig.prescribed(f);
                        if matches!(n, 1 | 5 | 20 | 250) {
                            record(name, n, f, out)?;
                        }
                    }
                    let mut ns = [0u128; 1000];
                    for elapsed in &mut ns {
                        let start = Instant::now();
                        black_box(rig.prescribed(black_box(f)));
                        *elapsed = start.elapsed().as_nanos();
                    }
                    ns.sort_unstable();
                    writeln!(times, "{prefix},{name},{},{}", ns[499], ns[949])?;
                }
                let mut rig = Rig::new(t, model);
                for step in 0..=40 {
                    let v = (20. - step as f32) * 0.1;
                    let f = frame(fz, v, 0., v + 0.3);
                    record("zero_crossing", step + 1, f, rig.prescribed(f))?;
                }
                let mut rig = Rig::new(t, model);
                let mut omega = 0.;
                for n in 1..=600 {
                    let mut f = frame(fz, 15., 0., 0.);
                    let out = rig.free(f, &mut omega, 0., 1.2);
                    f.input.wheel_surface_speed = omega * t.profile.radius_m;
                    if matches!(n, 1 | 10 | 25 | 50 | 100 | 200 | 400 | 600) {
                        record("free", n, f, out)?;
                    }
                }
            }
        }
    }
    curves.flush()?;
    stats.flush()?;
    times.flush()
}
