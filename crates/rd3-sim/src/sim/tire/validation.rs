//! M5 prescribed-speed rig. Run `capture_lagrangian` ignored in release with TIRE_OUT set.
//! Keep the M5 single-strip, prescribed-speed protocol; SLS extensions have separate files.
use super::*;
use crate::sim::{
    thermal::ThermalState,
    tire::{
        lagrangian::{LagrangianWheel, LaneInput, Step, WheelInput},
        sls,
    },
};
use glam::DVec2;
use std::{
    f32::consts::TAU,
    fs::File,
    io::{BufWriter, Result, Write},
};

const MODEL: &str = "SLS-C-v1";
const CLASSES: [TireClass; 3] = [TireClass::Street, TireClass::Slick, TireClass::Rally];
const STANDARD: usize = 96;
const SECTORS: [usize; 6] = [64, STANDARD, 128, 192, 512, 1024];

struct Rig {
    tire: BrushTire,
    wheel: LagrangianWheel,
    spin: f32,
    dt: f32,
    thermal: Option<ThermalState>,
    width_scale: Option<f32>, // Some selects the five-lane fixture
}

impl Rig {
    fn new(tire: BrushTire, sectors: usize, hz: usize, phase_pitch: f32) -> Self {
        Self {
            wheel: LagrangianWheel::new(&tire, tire.profile.radius_m, sectors).unwrap(),
            tire,
            spin: phase_pitch * TAU / sectors as f32,
            dt: 1. / hz as f32,
            thermal: None,
            width_scale: None,
        }
    }

    fn standard(t: BrushTire, feedback: bool) -> Self {
        let mut rig = Self::new(t, STANDARD, 1000, 0.);
        rig.thermal = feedback.then(ThermalState::cold);
        rig
    }

    fn temperature(&self) -> f32 {
        self.thermal.unwrap_or_default().tire_temp_c
    }

    fn step(&mut self, i: TireInput) -> Step {
        let mu = self
            .thermal
            .as_ref()
            .map_or(1., ThermalState::tire_mu_multiplier);
        let strip = LaneInput {
            load_n: i.fz,
            width_m: self.tire.profile.width_m,
            v_long: i.v_long,
            v_lat: i.v_lat,
            surface_thermal: mu,
            ..Default::default()
        };
        let mut lanes = [LaneInput::default(); 5];
        let mut camber = 0.;
        if let Some(width) = self.width_scale {
            camber = 0.04;
            for (k, lane) in lanes.iter_mut().enumerate() {
                *lane = LaneInput {
                    load_n: i.fz * [0.1, 0.2, 0.3, 0.25, 0.15][k],
                    width_m: strip.width_m * width / 5.,
                    yaw_rate: 0.7,
                    surface_thermal: mu * [0.35, 0.5, 0.75, 0.9, 1.][k],
                    ..strip
                };
            }
        } else {
            lanes[2] = strip;
        }
        let frame = WheelInput {
            lanes,
            fz: i.fz,
            camber,
            spin: self.spin,
            dt: self.dt,
        };
        let omega = i.wheel_surface_speed / self.tire.profile.radius_m;
        let out = self.wheel.advance(&self.tire, &frame, omega).unwrap();
        self.spin = (self.spin + out.delta_angle).rem_euclid(TAU);
        for (lane, j) in lanes.iter().zip(out.lane_normal_impulse) {
            let expected = lane.load_n as f64 * self.dt as f64;
            if lane.load_n > 1. && lane.width_m > 0. {
                assert!(
                    (j as f64 / expected - 1.).abs() <= 1e-5,
                    "{j} vs {expected}"
                );
            } else {
                assert_eq!(j, 0.);
            }
        }
        let f = out.force;
        if self.width_scale.is_some() {
            // The aggregate alone can hide a dropped or invalid lane.
            for lane in out.lanes {
                assert!(lane.fx.is_finite() && lane.fy.is_finite() && lane.mz.is_finite());
                assert!(
                    lane.fx.hypot(lane.fy) > 0.,
                    "loaded sliding lane produced no force"
                );
            }
        }
        assert!(
            [
                f.fx,
                f.fy,
                f.mz,
                out.heat_j,
                out.release_j,
                out.normal_impulse,
                out.friction_heat_j,
                out.visco_heat_j,
                out.numerical_j,
                out.abs_numerical_j,
                out.abs_work_j,
                out.geometry_j,
                out.basis_j,
                out.work_j,
                out.bias_work_j,
                out.elastic_change_j,
                self.spin
            ]
            .into_iter()
            .all(f32::is_finite)
        );
        assert!(out.friction_heat_j >= -1e-7 && out.visco_heat_j >= -1e-7);
        assert!(
            (out.heat_j - (out.friction_heat_j + out.visco_heat_j)).abs()
                <= 1e-6 + 1e-5 * out.heat_j.abs()
        );
        if let Some(state) = &mut self.thermal {
            state.step_with_airspeed(out.heat_j / self.dt, 0., i.v_long.hypot(i.v_lat), self.dt);
            assert!(state.tire_temp_c.is_finite());
        }
        out
    }
}

#[derive(Default)]
struct Window {
    fx: f64,
    fy: f64,
    mz: f64,
    heat: f64,
    release: f64,
    normal: f64,
    max_normal_err: f64,
    min_heat: f32,
    friction: f64,
    visco: f64,
    work: f64,
    bias: f64,
    stored: f64,
    numerical: f64,
    abs_numerical: f64,
    abs_work: f64,
    geometry: f64,
    basis: f64,
    initial: f64,
    iterations: u64,
    subdivisions: u64,
    swept: u64,
}

impl Window {
    fn measure(rig: &mut Rig, i: TireInput, steps: usize) -> Self {
        let mut w = Self {
            min_heat: f32::INFINITY,
            ..Self::default()
        };
        let expected = (i.fz * rig.dt) as f64;
        for _ in 0..steps {
            let s = rig.step(i);
            w.fx += s.force.fx as f64;
            w.fy += s.force.fy as f64;
            w.mz += s.force.mz as f64;
            w.heat += s.heat_j as f64;
            w.min_heat = w.min_heat.min(s.heat_j);
            w.release += s.release_j as f64;
            w.normal += s.normal_impulse as f64;
            w.friction += s.friction_heat_j as f64;
            w.visco += s.visco_heat_j as f64;
            w.work += s.work_j as f64;
            w.bias += s.bias_work_j as f64;
            w.stored += s.elastic_change_j as f64;
            w.numerical += s.numerical_j as f64;
            w.abs_numerical += s.abs_numerical_j as f64;
            w.abs_work += s.abs_work_j as f64;
            w.geometry += s.geometry_j as f64;
            w.basis += s.basis_j as f64;
            w.iterations += s.iterations as u64;
            w.subdivisions += s.subdivisions as u64;
            w.swept += s.swept as u64;
            if expected > 0. {
                w.max_normal_err = w
                    .max_normal_err
                    .max((s.normal_impulse as f64 / expected - 1.).abs());
            }
        }
        w.fx /= steps as f64;
        w.fy /= steps as f64;
        w.mz /= steps as f64;
        w
    }
}

// Keep both refinement axes independent, including the two finest levels on each.
// Five milliseconds is an integer number of steps at *all* four rates. Each row
// in a sequence continues the same wheel; discontinuities occur at window edges.
fn convergence(csv: &mut impl Write, energy: &mut impl Write) -> Result<()> {
    let t = tire(TireClass::Street);
    let force = (t.mu_for_load(FZ) * FZ) as f64;
    let moment = force * t.contact_half_length_at(FZ) as f64;
    writeln!(
        csv,
        "case,start_ms,end_ms,sectors,hz,axis,ref_sectors,ref_hz,fz_N,vx,vy,omega_R,fx_N,fy_N,mz_Nm,jx_Ns,jy_Ns,jz_Nms,normal_Ns,max_normal_rel_err,heat_J,min_step_heat_J,release_J,force_err_pct_nom,mz_err_pct_nom,delta_heat_J,heat_err_pct_ref"
    )?;
    writeln!(
        energy,
        "case,start_ms,end_ms,sectors,hz,axis,ref_sectors,ref_hz,initial_stored_J,work_J,bias_work_J,delta_stored_J,release_J,geometry_J,basis_J,enum_J,abs_enum_J,abs_work_J,enum_limit_J,enum_ok,ref_abs_enum_J,df_J,dv_J,heat_J,ref_df_J,ref_dv_J,ref_heat_J,df_ok,dv_ok,heat_ok,iterations,subdivisions,swept"
    )?;
    let roll = input(20., 0., 20., FZ);
    let slide = input(20., 2., 23., FZ);
    let reverse = input(20., -2., 17., FZ);
    let light = input(20., 2., 23., FZ / 4.);
    let fast = input(300. / 3.6, 4., 90., FZ);
    // Synthetic stress case, not a road speed: 0.36 m of tread travel per ms.
    let cross = input(300. / 3.6, 4., 360., FZ);
    let air = input(20., 0., 20., 0.);
    let rates = [600, 1000, 4000, 8000];
    for (name, ms, frames) in [
        ("rolling", 5, &[roll][..]),
        (
            "reversal",
            5,
            &[slide, slide, slide, reverse, reverse, reverse],
        ),
        ("load_edges", 5, &[slide, slide, light, slide, light, slide]),
        ("fast", 5, &[fast, fast]),
        ("cross", 5, &[cross, air, roll]),
        // Isolate the very first 1 kHz step rather than diluting it in a longer mean.
        ("cross_first", 1, &[cross]),
    ] {
        let rates = if ms == 1 { &rates[1..] } else { &rates[..] };
        let mut runs = Vec::new();
        for n in SECTORS.into_iter().chain([2048]) {
            for &hz in rates {
                if n == 2048 && hz != 8000 {
                    continue;
                }
                let mut rig = Rig::new(t, n, hz, 0.);
                let steps = hz * ms / 1000;
                let mut stored = 0_f64;
                let windows: Vec<_> = frames
                    .iter()
                    .map(|&i| {
                        let mut w = Window::measure(&mut rig, i, steps);
                        w.initial = stored;
                        stored += w.stored;
                        w
                    })
                    .collect();
                runs.push((n, hz, windows));
            }
        }
        for (n, hz, windows) in &runs {
            let fine = if *hz == 8000 { 2048 } else { 1024 };
            for (axis, rn, rh) in [("time", *n, 8000), ("space", fine, *hz)] {
                let axis = if (*n, *hz) != (rn, rh) {
                    axis
                } else if (rn, rh) == (2048, 8000) && axis == "time" {
                    // Keep the finest raw window once, including its signed impulses.
                    "reference"
                } else {
                    continue;
                };
                let (_, _, refs) = runs.iter().find(|(a, b, _)| (*a, *b) == (rn, rh)).unwrap();
                for (k, (w, r)) in windows.iter().zip(refs).enumerate() {
                    let i = frames[k];
                    let start = k * ms;
                    let end = start + ms;
                    let dt = ms as f64 / 1000.;
                    let df = 100. * (w.fx - r.fx).hypot(w.fy - r.fy) / force;
                    let dm = 100. * (w.mz - r.mz).abs() / moment;
                    // A fresh run starts empty. Add carried inventory for the unload/re-entry windows only.
                    let inventory = if name == "cross" && k > 0 {
                        w.initial.max(0.)
                    } else {
                        0.
                    };
                    let limit = residual_limit(w.abs_work + inventory);
                    writeln!(
                        energy,
                        "{name},{start},{end},{n},{hz},{axis},{rn},{rh},{},{},{},{},{},{},{},{},{},{},{limit},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                        w.initial,
                        w.work,
                        w.bias,
                        w.stored,
                        w.release,
                        w.geometry,
                        w.basis,
                        w.numerical,
                        w.abs_numerical,
                        w.abs_work,
                        w.abs_numerical <= limit,
                        r.abs_numerical,
                        w.friction,
                        w.visco,
                        w.heat,
                        r.friction,
                        r.visco,
                        r.heat,
                        heat_ok(w.friction, r.friction),
                        heat_ok(w.visco, r.visco),
                        heat_ok(w.heat, r.heat),
                        w.iterations,
                        w.subdivisions,
                        w.swept
                    )?;
                    let dh = w.heat - r.heat;
                    let heat_pct = if r.heat > 0. {
                        (100. * dh.abs() / r.heat).to_string()
                    } else {
                        String::new()
                    };
                    writeln!(
                        csv,
                        "{name},{start},{end},{n},{hz},{axis},{rn},{rh},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{df},{dm},{dh},{heat_pct}",
                        i.fz,
                        i.v_long,
                        i.v_lat,
                        i.wheel_surface_speed,
                        w.fx,
                        w.fy,
                        w.mz,
                        w.fx * dt,
                        w.fy * dt,
                        w.mz * dt,
                        w.normal,
                        w.max_normal_err,
                        w.heat,
                        w.min_heat,
                        w.release
                    )?;
                }
            }
        }
    }
    Ok(())
}

const PHASE_CASES: [(&str, f32, f32, f32); 3] = [
    ("combined", 20., -0.6, 20.8),
    ("fast", 300. / 3.6, 4., 90.),
    ("cross", 300. / 3.6, 4., 360.),
];

// Pool all steady 1 ms observations, not just phase means (which hide ripple).
fn phases(csv: &mut impl Write) -> Result<()> {
    writeln!(
        csv,
        "case,fz_N,sectors,phase_pitch,fx_N,fy_N,mz_Nm,jx_Ns,jy_Ns,heat_J,release_J,pooled_fx_pp_pct_nom,pooled_fy_pp_pct_nom,pooled_mz_pp_pct_nom"
    )?;
    let t = tire(TireClass::Street);
    let scale = t.mu_for_load(FZ) * FZ;
    for (name, vx, vy, ws) in PHASE_CASES {
        for fz in [FZ, FZ / 4.] {
            let i = input(vx, vy, ws, fz);
            for n in SECTORS {
                let mut lo = [f32::INFINITY; 3];
                let mut hi = [f32::NEG_INFINITY; 3];
                let mut rows = Vec::new();
                for p in 0..8 {
                    let phase = p as f32 / 8.;
                    let mut rig = Rig::new(t, n, 1000, phase);
                    // At least one complete patch transit before sampling.
                    let warmup = (2000. * t.contact_half_length_at(fz) / ws).ceil() as usize + 2;
                    for _ in 0..warmup {
                        rig.step(i);
                    }
                    let mut sum = [0_f64; 5];
                    for _ in 0..10 {
                        let s = rig.step(i);
                        let f = s.force;
                        for (j, v) in [f.fx, f.fy, f.mz, s.heat_j, s.release_j]
                            .into_iter()
                            .enumerate()
                        {
                            sum[j] += v as f64;
                            if j < 3 {
                                lo[j] = lo[j].min(v);
                                hi[j] = hi[j].max(v);
                            }
                        }
                    }
                    rows.push((phase, sum));
                }
                let pp = |j: usize| 100. * (hi[j] - lo[j]) / scale;
                for (phase, [x, y, m, h, r]) in rows {
                    writeln!(
                        csv,
                        "{name},{fz},{n},{phase},{},{},{},{},{},{h},{r},{},{},{}",
                        x / 10.,
                        y / 10.,
                        m / 10.,
                        x / 1000.,
                        y / 1000.,
                        pp(0),
                        pp(1),
                        pp(2) / t.contact_half_length_at(FZ)
                    )?;
                }
            }
        }
    }
    Ok(())
}

/// Elastic limit of the same SLS code against the isolated phase-I constant-μ
/// trace. Compare forces and trail on the first two small-slip steps per axis;
/// point::tests checks the change in quadrature at yield separately.
#[test]
fn elastic_limit_matches_frozen_small_slip() {
    let mut t = tire(TireClass::Street);
    t.material.k = rubber::reference_stiffness(&t.profile, FZ, t.contact_half_length_m);
    t.material.k1 = DVec2::ZERO;
    let trace = include_str!("../../../../../docs/tire/m6/B/curves.csv");
    for axis in ["long", "lat", "combined"] {
        let mut rows = trace
            .lines()
            .map(|line| line.split(',').collect::<Vec<_>>())
            .filter(|cols| cols[0] == "Street" && cols[3] == axis);
        for _ in 0..2 {
            let row = rows.next().unwrap();
            let value = |i: usize| row[i].parse::<f32>().unwrap();
            let i = input(value(5), value(6), value(7), value(2));
            let mut rig = Rig::standard(t, false);
            let mut s = Step::default();
            for _ in 0..row[4].parse::<usize>().unwrap() {
                s = rig.step(i);
            }
            assert_eq!(s.visco_heat_j, 0.);
            let f = s.force;
            for (actual, expected) in [(f.fx, value(8)), (f.fy, value(9)), (f.mz, value(10))] {
                assert!(
                    (actual - expected).abs() <= 0.002 * (1. + expected.abs()),
                    "{axis} {actual} vs {expected}"
                );
            }
        }
    }
}

// M0 nominal protocol, including its final-step (not smoothed) samples. Keep
// metrics.csv column-compatible; p_slip_W remains the physical heat input (Df + Dv).
fn calibration(
    stats: &mut impl Write,
    curves: &mut impl Write,
    matrix: &mut impl Write,
    sweep: &mut impl Write,
) -> Result<()> {
    writeln!(
        stats,
        "class,model,fz_N,axis,slope_N,peak_N,peak_slip,post_N,t63_ms,d63_m"
    )?;
    writeln!(
        curves,
        "class,model,fz_N,case,step,vx,vy,omega_R,fx_N,fy_N,mz_Nm,p_slip_W"
    )?;
    let header = "class,model,fz_N,feedback,rho,tau_s,axis,slope_N,peak_N,peak_slip,post_N,t63_ms,d63_m,peak_mz_Nm,peak_step_df_J,peak_step_dv_J,peak_C,post_mz_Nm,post_step_df_J,post_step_dv_J,post_C,before_reverse_N,after_reverse_N,reverse_200ms_df_J,reverse_200ms_dv_J,reverse_end_mz_Nm,reverse_end_C";
    writeln!(matrix, "{header}")?;
    writeln!(sweep, "{header}")?;
    let mut run = |class: TireClass,
                   t: BrushTire,
                   fz: f32,
                   feedback: bool,
                   nominal: bool,
                   report: &mut dyn Write|
     -> Result<()> {
        let rho = t.material.k1.x / t.material.k.x;
        let tau = t.material.tau;
        let prefix = format!("{class:?},{MODEL},{fz}");
        let mut record = |name: &str, step: usize, i: TireInput, s: Step| -> Result<()> {
            if !nominal {
                return Ok(());
            }
            let f = s.force;
            writeln!(
                curves,
                "{prefix},{name},{step},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4},{:.4}",
                i.v_long,
                i.v_lat,
                i.wheel_surface_speed,
                f.fx,
                f.fy,
                f.mz,
                s.heat_j * 1000.
            )
        };
        for (name, x, y) in [("long", 1., 0.), ("lat", 0., 1.), ("combined", 0.8, 0.6)] {
            let slip = |s: f32| input(20., -20. * s * y, 20. * (1. + s * x), fz);
            let project = |f: TireForce| x * f.fx + y * f.fy;
            let mut steady = |s: f32| -> Result<(f32, Step, f32)> {
                let mut rig = Rig::standard(t, feedback);
                let i = slip(s);
                for _ in 0..199 {
                    rig.step(i);
                }
                let out = rig.step(i);
                let value = project(out.force);
                record(name, 200, i, out)?;
                Ok((value, out, rig.temperature()))
            };
            let slope = (steady(0.001)?.0 - steady(-0.001)?.0) / 0.002;
            let mut peak = (f32::NEG_INFINITY, 0., Step::default(), 0.);
            for j in 0..=40 {
                let s = j as f32 * 0.005;
                let (value, out, temp) = steady(s)?;
                if value > peak.0 {
                    peak = (value, s, out, temp);
                }
            }
            let (post, deep, deep_temp) = steady(0.5)?;
            let mut rig = Rig::standard(t, feedback);
            let mut response = [0.; 201];
            let mut df = 0_f64;
            let mut dv = 0_f64;
            let mut end_mz = 0.;
            let reverse = format!("reverse_{name}");
            for step in 1..=400 {
                let i = slip(if step <= 200 { 0.04 } else { -0.04 });
                let out = rig.step(i);
                if step > 200 {
                    df += out.friction_heat_j as f64;
                    dv += out.visco_heat_j as f64;
                    end_mz = out.force.mz;
                }
                if step >= 200 {
                    response[step - 200] = project(out.force);
                }
                if matches!(step, 200..=205 | 210 | 215 | 220 | 230 | 250 | 300 | 400) {
                    record(&reverse, step, i, out)?;
                }
            }
            let delta = response[200] - response[0];
            let threshold = response[0] + 0.63 * delta;
            let ms = (1..=200).find(|&k| delta != 0. && (response[k] - threshold) * delta >= 0.);
            let timing =
                ms.map_or_else(|| ",".to_owned(), |k| format!("{k},{:.3}", k as f32 * 0.02));
            if nominal {
                writeln!(
                    stats,
                    "{prefix},{name},{slope:.3},{:.3},{:.3},{post:.3},{timing}",
                    peak.0, peak.1
                )?;
            }
            let p = peak.2;
            writeln!(
                report,
                "{prefix},{feedback},{rho},{tau},{name},{slope},{},{},{post},{timing},{},{},{},{},{},{},{},{},{},{},{df},{dv},{end_mz},{}",
                peak.0,
                peak.1,
                p.force.mz,
                p.friction_heat_j,
                p.visco_heat_j,
                peak.3,
                deep.force.mz,
                deep.friction_heat_j,
                deep.visco_heat_j,
                deep_temp,
                response[0],
                response[200],
                rig.temperature()
            )?;
        }
        Ok(())
    };
    for feedback in [false, true] {
        for class in CLASSES {
            for ratio in [0.25, 0.5, 1., 2.] {
                run(
                    class,
                    tire(class),
                    FZ * ratio,
                    feedback,
                    !feedback && ratio == 1.,
                    matrix,
                )?;
            }
        }
    }
    // Isolate material sensitivity at the Street nominal point. Reconstruct Kref
    // from the selected calibration once, not from the previous sweep row.
    let mut t = tire(TireClass::Street);
    let a = t.contact_half_length_at(FZ) as f64;
    let reference = t.material.k / sls::Material::calibrated(DVec2::ONE, a, sls::RHO, sls::TAU_S).k;
    for rho in [0.1, 0.25, 0.5, 1.] {
        for ms in [0.5, 1., 2., 4., 8., 16.] {
            t.material = sls::Material::calibrated(reference, a, rho, ms * 0.001);
            run(TireClass::Street, t, FZ, false, false, sweep)?;
        }
    }
    Ok(())
}

// Offline TC feed-forward fit. Mean longitudinal force over multiple sector pitches
// after two complete patch transits. Select the rising side at 99% of the peak.
fn traction(csv: &mut impl Write) -> Result<()> {
    writeln!(
        csv,
        "class,load_ratio,vx,peak_fraction,peak_slip,rising_99_slip"
    )?;
    for class in [
        TireClass::Street,
        TireClass::Slick,
        TireClass::Rally,
        TireClass::SemiSlick,
        TireClass::PerformanceStreet,
        TireClass::OffRoad,
        TireClass::Small,
    ] {
        let t = tire(class);
        for ratio in [0.25, 1., 2.] {
            let fz = FZ * ratio;
            for vx in [10., 20., 60.] {
                let mut samples = [0.; 60];
                let mut peak = (0., 0.);
                for (j, f) in samples.iter_mut().enumerate() {
                    let slip = (j + 1) as f32 * 0.005;
                    let i = input(vx, 0., vx * (1. + slip), fz);
                    let mut rig = Rig::new(t, STANDARD, 1000, 0.);
                    let warm = (4000. * t.contact_half_length_at(fz) / vx).ceil() as usize;
                    Window::measure(&mut rig, i, warm);
                    *f = Window::measure(&mut rig, i, 24).fx as f32 / (t.mu_for_load(fz) * fz);
                    if *f > peak.0 {
                        peak = (*f, slip);
                    }
                }
                let rising =
                    (1 + samples.iter().position(|&f| f >= peak.0 * 0.99).unwrap()) as f32 * 0.005;
                writeln!(
                    csv,
                    "{class:?},{ratio},{vx},{:.4},{:.3},{rising:.3}",
                    peak.0, peak.1
                )?;
            }
        }
    }
    Ok(())
}

// Near-zero comparisons use a fixed absolute energy floor, not a percentage of zero.
const ZERO_J: f64 = 1e-6;
fn residual_limit(denominator: f64) -> f64 {
    if denominator == 0. {
        ZERO_J
    } else {
        0.01 * denominator
    }
}

fn heat_ok(value: f64, reference: f64) -> bool {
    (value - reference).abs() <= (reference.abs() * 0.03).max(ZERO_J)
}

// Match revolution boundaries with one short final step. Never reset spin or
// material history. Keep the tail in the heat ledger, not the 1 ms ripple pool.
// Periodicity is an observable check, not direct access to private ID state.
fn periodic(csv: &mut impl Write) -> Result<()> {
    writeln!(
        csv,
        "case,fz_N,sectors,phase_pitch,revs,periodic,max_force_drift_pct_nom,max_mz_drift_pct_nom,df_J,dv_J,delta_df_J,delta_dv_J,pooled_fx_pp_pct_nom,pooled_fy_pp_pct_nom,pooled_mz_pp_pct_nom"
    )?;
    let t = tire(TireClass::Street);
    let scale = t.mu_for_load(FZ) * FZ;
    let a = t.contact_half_length_at(FZ);
    // Limit the long runs to production and its doubled resolution. The M5
    // short runs and convergence windows retain the dense spatial references.
    for (name, vx, vy, ws) in PHASE_CASES {
        for fz in [FZ, FZ / 4.] {
            let i = input(vx, vy, ws, fz);
            let period = TAU * t.profile.radius_m / ws;
            let whole = (period / 0.001).floor() as usize;
            let tail = period - whole as f32 * 0.001;
            for n in [STANDARD, 2 * STANDARD] {
                let mut lo = [f32::INFINITY; 3];
                let mut hi = [f32::NEG_INFINITY; 3];
                let mut rows = Vec::new();
                for p in 0..8 {
                    let phase = p as f32 / 8.;
                    let mut rig = Rig::new(t, n, 1000, phase);
                    let mut trace = vec![[0_f32; 3]; whole];
                    let mut previous = [0_f64; 2];
                    let mut stable = 0;
                    for rev in 1..=10 {
                        let mut heat = [0_f64; 2];
                        let mut df = 0_f32;
                        let mut dm = 0_f32;
                        for k in 0..=whole {
                            if k == whole && tail <= 0. {
                                break;
                            }
                            rig.dt = if k == whole { tail } else { 0.001 };
                            let s = rig.step(i);
                            heat[0] += s.friction_heat_j as f64;
                            heat[1] += s.visco_heat_j as f64;
                            if let Some(old) = trace.get_mut(k) {
                                let f = s.force;
                                df = df.max((f.fx - old[0]).hypot(f.fy - old[1]));
                                dm = dm.max((f.mz - old[2]).abs());
                                *old = [f.fx, f.fy, f.mz];
                            }
                        }
                        let delta = [heat[0] - previous[0], heat[1] - previous[1]];
                        // Require two consecutive turns within 0.1% of nominal
                        // force/moment and 0.1% of each preceding heat integral.
                        let repeats = rev > 1
                            && df <= 0.001 * scale
                            && dm <= 0.001 * scale * a
                            && (0..2).all(|j| delta[j].abs() <= (0.001 * previous[j]).max(ZERO_J));
                        stable = if repeats { stable + 1 } else { 0 };
                        if stable >= 2 || rev == 10 {
                            rows.push((phase, rev, stable >= 2, df, dm, heat, delta));
                            break;
                        }
                        previous = heat;
                    }
                    for sample in trace {
                        for j in 0..3 {
                            lo[j] = lo[j].min(sample[j]);
                            hi[j] = hi[j].max(sample[j]);
                        }
                    }
                }
                let pp = |j: usize| 100. * (hi[j] - lo[j]) / scale;
                for (phase, rev, ok, df, dm, [fr, vi], [dfr, dvi]) in rows {
                    writeln!(
                        csv,
                        "{name},{fz},{n},{phase},{rev},{ok},{},{},{fr},{vi},{dfr},{dvi},{},{},{}",
                        100. * df / scale,
                        100. * dm / (scale * a),
                        pp(0),
                        pp(1),
                        pp(2) / a
                    )?;
                }
            }
        }
    }
    Ok(())
}

// A straight, already locked wheel supporting fz/g. Integrate its translational
// speed only; no brake controller, weight transfer, drag or rolling resistance.
fn locked_stop(csv: &mut impl Write, class: TireClass, fz: f32, feedback: bool) -> Result<()> {
    let mut rig = Rig::standard(tire(class), feedback);
    let mut v = 100_f64 / 3.6;
    let mut x = 0.;
    let mut df = 0.;
    let mut dv = 0.;
    for k in 0..15000 {
        let s = rig.step(input(v as f32, 0., 0., fz));
        let dt = rig.dt as f64;
        let next = v + dt * s.force.fx as f64 * 9.81 / fz as f64;
        let fraction = if next <= 0. { v / (v - next) } else { 1. };
        x += 0.5 * (v + next.max(0.)) * dt * fraction;
        df += s.friction_heat_j as f64;
        dv += s.visco_heat_j as f64;
        if next <= 0. {
            // Heat and temperature through the full final accepted millisecond.
            return writeln!(
                csv,
                "{class:?},{MODEL},{fz},{feedback},100,{},{x},{df},{dv},{}",
                (k as f64 + fraction) * dt,
                rig.temperature()
            );
        }
        v = next;
    }
    Err(std::io::Error::other(format!(
        "locked stop did not finish: {class:?} {fz} N feedback={feedback}"
    )))
}

fn cases(csv: &mut impl Write, stops: &mut impl Write) -> Result<()> {
    writeln!(
        stops,
        "class,model,fz_N,feedback,start_kmh,locked_stop_s,locked_stop_m,df_J,dv_J,end_C"
    )?;
    writeln!(
        csv,
        "class,model,fz_N,feedback,case,width_scale,start_ms,end_ms,vx,vy,omega_R,fx_N,fy_N,mz_Nm,max_normal_rel_err,df_J,dv_J,heat_J,work_J,bias_work_J,delta_stored_J,release_J,geometry_J,basis_J,enum_J,abs_enum_J,abs_work_J,end_C"
    )?;
    for feedback in [false, true] {
        for class in CLASSES {
            for ratio in [0.25, 0.5, 1., 2.] {
                let fz = FZ * ratio;
                locked_stop(stops, class, fz, feedback)?;
                for (name, vx, vy, ws) in [
                    ("static", 0., 0., 0.),
                    ("creep", 0.1, 0., 0.11),
                    ("reverse_roll", -20., 1., -21.),
                    ("long", 20., 0., 22.),
                    ("lat", 20., -2., 20.),
                    ("combined", 20., -1.2, 21.6),
                    ("lock", 20., 0., 0.),
                    ("burnout", 0., 0., 20.),
                    ("fast", 300. / 3.6, 4., 90.),
                    ("five_lane", 20., -1.2, 21.6),
                ] {
                    let mut rig = Rig::standard(tire(class), feedback);
                    let i = input(vx, vy, ws, fz);
                    for (k, width) in [1., 0.65, 1.].into_iter().enumerate() {
                        // Narrow and reopen the same loaded strips, without a reset.
                        if name == "five_lane" {
                            rig.width_scale = Some(width);
                        }
                        let w = Window::measure(&mut rig, i, 100);
                        if name == "static" {
                            assert!(
                                w.fx.abs().max(w.fy.abs()).max(w.mz.abs()) < 1e-5
                                    && w.heat.abs() <= ZERO_J
                            );
                        }
                        writeln!(
                            csv,
                            "{class:?},{MODEL},{fz},{feedback},{name},{},{},{},{vx},{vy},{ws},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
                            rig.width_scale.unwrap_or(1.),
                            100 * k,
                            100 * (k + 1),
                            w.fx,
                            w.fy,
                            w.mz,
                            w.max_normal_err,
                            w.friction,
                            w.visco,
                            w.heat,
                            w.work,
                            w.bias,
                            w.stored,
                            w.release,
                            w.geometry,
                            w.basis,
                            w.numerical,
                            w.abs_numerical,
                            w.abs_work,
                            rig.temperature()
                        )?;
                    }
                }
            }
        }
    }
    Ok(())
}

// Stationary footprint: equal and opposite displacements, no area/basis or
// pressure change. Sum the final complete cycle, not signed half-cycle errors.
fn cycles(csv: &mut impl Write) -> Result<()> {
    writeln!(
        csv,
        "case,sectors,hz,work_J,delta_stored_J,release_J,df_J,dv_J,heat_J,enum_J,abs_enum_J,abs_work_J,limit_J,enum_ok,ledger_gap_J"
    )?;
    for (name, v) in [("stick", 0.001), ("slide", 2.)] {
        for n in SECTORS {
            for hz in [600, 1000, 4000, 8000] {
                let mut rig = Rig::new(tire(TireClass::Street), n, hz, 0.);
                let half = hz / 100; // 10 ms
                let forward = input(-v, 0., 0., FZ);
                let back = input(v, 0., 0., FZ);
                for _ in 0..10 {
                    Window::measure(&mut rig, forward, half);
                    Window::measure(&mut rig, back, half);
                }
                let a = Window::measure(&mut rig, forward, half);
                let b = Window::measure(&mut rig, back, half);
                let err = a.abs_numerical + b.abs_numerical;
                let work = a.abs_work + b.abs_work;
                let limit = residual_limit(work);
                let balance =
                    |w: &Window| w.work - w.bias - w.stored - w.heat - w.release - w.numerical;
                let df = a.friction + b.friction;
                if name == "stick" {
                    assert!(df.abs() <= ZERO_J);
                }
                writeln!(
                    csv,
                    "{name},{n},{hz},{},{},{},{df},{},{},{},{err},{work},{limit},{},{}",
                    a.work + b.work,
                    a.stored + b.stored,
                    a.release + b.release,
                    a.visco + b.visco,
                    a.heat + b.heat,
                    a.numerical + b.numerical,
                    err <= limit,
                    balance(&a) + balance(&b)
                )?;
            }
        }
    }
    Ok(())
}

#[test]
#[ignore = "release CSV capture; set TIRE_OUT to an output directory"]
fn capture_lagrangian() -> Result<()> {
    let dir = std::path::PathBuf::from(std::env::var_os("TIRE_OUT").expect("set TIRE_OUT"));
    std::fs::create_dir_all(&dir)?;
    let frozen = std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../docs/tire/m5");
    if frozen.exists() && dir.canonicalize()? == frozen.canonicalize()? {
        return Err(std::io::Error::other("do not overwrite M5 inputs"));
    }
    let csv = |name| File::create(dir.join(name)).map(BufWriter::new);
    let mut meta = csv("run.txt")?;
    writeln!(
        meta,
        "model={MODEL} rho={} tau_s={} standard_sectors={STANDARD} hz=1000 near_zero_J={ZERO_J}",
        sls::RHO,
        sls::TAU_S
    )?;
    writeln!(
        meta,
        "Source: docs/TIRE_SLS_PLAN.md M7/M8/M10; synthetic profiles from tire/tests.rs. C only; no independent post-peak evidence supplied to justify D."
    )?;
    writeln!(
        meta,
        "M5 curves p_slip_W = total heat power. matrix/sweep: M0 final-step protocol; sweep is Street nominal, fixed temperature. Feedback starts cold per trace."
    )?;
    writeln!(
        meta,
        "five_lane: load shares .1/.2/.3/.25/.15, surface .35/.5/.75/.9/1, yaw 0.7 rad/s, camber 0.04 rad. Normal impulse reported for wheel, each active lane checked to 1e-5 each step."
    )?;
    writeln!(
        meta,
        "periodic: last turn, check periodic flag before using pooled ripple. cycles: final 20 ms after 200 ms conditioning; energy.csv: individual M5 windows, not closed cycles."
    )?;
    writeln!(
        meta,
        "Not provided by this rig: frozen A/B comparison (M6 snapshot), independent measured data, full vehicle stopping distance (locked-stop proxy only), i5-2500 and full-race timing. Release not established."
    )?;
    meta.flush()?;
    let mut tc = csv("traction.csv")?;
    traction(&mut tc)?;
    tc.flush()?;
    let mut windows = csv("convergence.csv")?;
    let mut energy = csv("energy.csv")?;
    convergence(&mut windows, &mut energy)?;
    windows.flush()?;
    energy.flush()?;
    let mut ripple = csv("phase.csv")?;
    phases(&mut ripple)?;
    ripple.flush()?;
    let mut stats = csv("metrics.csv")?;
    let mut curves = csv("curves.csv")?;
    let mut matrix = csv("matrix.csv")?;
    let mut sweep = csv("sweep.csv")?;
    calibration(&mut stats, &mut curves, &mut matrix, &mut sweep)?;
    stats.flush()?;
    curves.flush()?;
    matrix.flush()?;
    sweep.flush()?;
    let mut scenarios = csv("cases.csv")?;
    let mut stops = csv("locked_stop.csv")?;
    cases(&mut scenarios, &mut stops)?;
    scenarios.flush()?;
    stops.flush()?;
    let mut closed = csv("cycles.csv")?;
    cycles(&mut closed)?;
    closed.flush()?;
    let mut turns = csv("periodic.csv")?;
    periodic(&mut turns)?;
    turns.flush()
}
