//! One contact residence interval, in material axes. All energies are per area.
use super::interface::project;
use super::sls::{PointError, Prepared, State};
use glam::DVec2;

const ELLIPSE_TOL: f64 = 1e-5;
const EVENT_SECONDS: f64 = 1e-6;
const MAX_DEPTH: u32 = 24;

#[derive(Clone, Copy, Debug, Default)]
pub struct PointResult {
    pub state: State,
    pub end_stress: DVec2,
    pub stress_impulse: DVec2,
    pub slip_delta: DVec2,
    pub slip_m: f64,
    pub friction_heat: f64,
    pub visco_heat: f64,
    pub release: f64,
    pub work: f64,
    pub abs_work: f64,
    pub bias_work: f64,
    pub numerical: f64,
    pub abs_numerical: f64,
    pub iterations: u32,
    pub subdivisions: u32,
}

impl PointResult {
    fn residual(&mut self, value: f64) {
        self.numerical += value;
        self.abs_numerical += value.abs();
    }

    fn finite(&self) -> bool {
        self.state.u.is_finite()
            && self.state.q.is_finite()
            && self.end_stress.is_finite()
            && self.stress_impulse.is_finite()
            && self.slip_delta.is_finite()
            && [
                self.slip_m,
                self.friction_heat,
                self.visco_heat,
                self.release,
                self.work,
                self.abs_work,
                self.bias_work,
                self.numerical,
                self.abs_numerical,
            ]
            .into_iter()
            .all(f64::is_finite)
    }
}

/// Inactive components are exactly zero in the constrained problem. Their
/// unit denominators are placeholders only; they evolve at zero traction.
#[derive(Clone, Copy)]
struct Contact {
    active: DVec2,
    limits: DVec2,
    bias: DVec2,
}

fn masked(s: State, mask: DVec2) -> State {
    State {
        u: s.u * mask,
        q: s.q * mask,
    }
}

/// Directional derivative with respect to candidate wheel speed. Time and
/// pressure are logarithmic rates, unchanged by local bisection.
#[derive(Default)]
pub(super) struct Sensitivity {
    pub state: State,
    pub log_h: f64,
    pub log_p: f64,
    pub velocity: DVec2,
    pub impulse: DVec2,
}

pub fn step(
    p: Prepared,
    old: State,
    dd: DVec2,
    limits: DVec2,
    bias: DVec2,
) -> Result<PointResult, PointError> {
    with_rate(p, old, dd, limits, bias, None)
}

pub(super) fn with_rate(
    p: Prepared,
    old: State,
    dd: DVec2,
    limits: DVec2,
    bias: DVec2,
    mut rate: Option<&mut Sensitivity>,
) -> Result<PointResult, PointError> {
    if !p.h.is_finite()
        || p.h <= 0.0
        || !old.u.is_finite()
        || !old.q.is_finite()
        || !dd.is_finite()
        || !limits.is_finite()
        || limits.min_element() < 0.0
        || !bias.is_finite()
    {
        return Err(PointError::InvalidInput);
    }
    let enabled = limits.cmpgt(DVec2::ZERO);
    let active = DVec2::select(enabled, DVec2::ONE, DVec2::ZERO);
    let contact = Contact {
        active,
        limits: DVec2::select(enabled, limits, DVec2::ONE),
        bias: bias * active,
    };
    let m = p.material;
    // No internal variable exists on a purely elastic axis.
    let old = State {
        q: DVec2::select(m.k1.cmpgt(DVec2::ZERO), old.q, DVec2::ZERO),
        ..old
    };
    let mut out = PointResult {
        state: old,
        ..Default::default()
    };

    // Boundary change is instantaneous (dashpot held fixed), not slip.
    if active != DVec2::ONE {
        let free = masked(old, DVec2::ONE - active);
        let unloaded = m.unload(free);
        out.state.u = old.u * active + unloaded.u;
        out.state.q = old.q * active + unloaded.q;
        out.release = (m.energy(free) - m.energy(unloaded)).max(0.0);
    }
    let initial = m.stress(old) * active + contact.bias;
    if (initial / contact.limits).length_squared() > 1.0 + 1e-12 {
        let jump = project(initial, m.k + m.k1, contact.limits)?;
        if let Some(d) = rate.as_deref_mut() {
            let k = m.k + m.k1;
            let slip = jump.slip_derivative(
                limits,
                k,
                DVec2::ZERO,
                m.stress(d.state) + bias * d.log_p,
                d.log_p,
            );
            d.state.u -= slip;
            d.state.q -= m.k1 * slip;
        }
        out.iterations += jump.iterations;
        out.state.u -= jump.slip;
        out.state.q -= m.k1 * jump.slip;
        out.release += 0.5 * (initial + jump.stress).dot(jump.slip);
        out.bias_work = -contact.bias.dot(jump.slip);
    }
    if active != DVec2::ONE || out.iterations != 0 {
        out.residual(m.energy(old) - m.energy(out.state) - out.release - out.bias_work);
    }
    contact.integrate(p, dd, 0, &mut out, rate)?;
    if !out.finite() {
        return Err(PointError::NoConvergence);
    }
    Ok(out)
}

/// On the sticking path, with x=t/h, normalized traction has derivative
/// `a + v exp(-r x)`. Each component therefore has at most one extremum.
fn stick_bound(start: DVec2, end: DVec2, a: DVec2, v: DVec2, r: f64, alpha: f64) -> f64 {
    let mut bound = start.abs().max(end.abs());
    for i in 0..2 {
        if (a[i] + v[i]).signum() != (a[i] + alpha * v[i]).signum() && v[i] != 0.0 {
            let e = -a[i] / v[i];
            if e > alpha && e < 1.0 {
                let peak = start[i] + (v[i] * (1.0 - e) - a[i] * e.ln()) / r;
                bound[i] = bound[i].max(peak.abs());
            }
        }
    }
    bound.length_squared()
}

impl Contact {
    fn integrate(
        self,
        p: Prepared,
        dd: DVec2,
        depth: u32,
        out: &mut PointResult,
        mut rate: Option<&mut Sensitivity>,
    ) -> Result<(), PointError> {
        let m = p.material;
        let old = out.state;
        let s = masked(old, self.active);
        let d = dd * self.active;
        let trial = p.condense(s) + p.k_alg * d + self.bias;
        let end = trial / self.limits;
        let start = (m.stress(s) + self.bias) / self.limits;
        let r = p.h / m.tau;
        let a = m.k * d / self.limits;
        let v = (m.k1 * d - r * s.q) / self.limits;
        if !end.is_finite()
            || !start.is_finite()
            || !v.is_finite()
            || start.length_squared() > 1.0 + ELLIPSE_TOL
        {
            return Err(PointError::NoConvergence);
        }

        let mut projection = None;
        let mut slip = DVec2::ZERO;
        let mut state;
        let sliding = end.length_squared() > 1.0 + 1e-12;
        if !sliding {
            let bound = stick_bound(start, end, a, v, r, p.alpha);
            // Component peaks need not coincide. Also bound departure from
            // the endpoint chord via max |t''| / 8 (zero for pure springs).
            let tol = if depth == MAX_DEPTH {
                ELLIPSE_TOL
            } else {
                1e-10
            };
            if bound > 1.0 + tol {
                let chord = start.length().max(end.length()) + r * v.length() / 8.0;
                if chord * chord > 1.0 + tol {
                    return self.split(p, dd, depth, out, rate);
                }
            }
            state = p.advance(s, d);
        } else {
            // An outside endpoint alone does not imply sustained sliding.
            // Bracket first yield or inward motion off the old boundary.
            let drive = a + v;
            // Resolve a fast branch even if a whole relaxation time fits
            // inside the absolute event tolerance.
            let resolve = p.h > EVENT_SECONDS || r > 0.001;
            if resolve
                && depth == 0
                && start.length_squared() < 1. - 1e-10
                && (start * drive).min_element() >= 0.
                && (start * (a + p.alpha * v)).min_element() >= 0.
                && (drive * (a + p.alpha * v)).min_element() >= 0.
            {
                // Each component grows in magnitude, so the first hit is unique.
                // Bracket it on the exact stick path without replaying a full
                // material return and ledger for every bisection sibling.
                let mut lo = 0.;
                let mut hi = 1.;
                let tolerance = EVENT_SECONDS.min(0.001 * m.tau);
                for _ in 0..MAX_DEPTH {
                    if (hi - lo) * p.h <= tolerance {
                        break;
                    }
                    let x = 0.5 * (lo + hi);
                    let n = start + x * a - ((-r * x).exp_m1() / r) * v;
                    if n.length_squared() > 1. {
                        hi = x;
                    } else {
                        lo = x;
                    }
                }
                if (hi - lo) * p.h > tolerance {
                    return Err(PointError::NoConvergence);
                }
                for part in [lo, hi - lo, 1. - hi] {
                    if part > 0. {
                        self.integrate(
                            m.prepare(p.h * part)?,
                            dd * part,
                            depth + 1,
                            out,
                            rate.as_deref_mut(),
                        )?;
                    }
                }
                out.subdivisions += (lo > 0.) as u32 + (hi < 1.) as u32;
                return Ok(());
            }
            if resolve && (start.length_squared() < 1.0 - 1e-10 || start.dot(drive) < 0.0) {
                return self.split(p, dd, depth, out, rate);
            }
            let ret = project(trial, p.k_alg, self.limits)?;
            out.iterations += ret.iterations;
            projection = Some(ret);
            slip = ret.slip;
            let normal = ret.stress / self.limits;
            state = p.advance(s, d - slip);
            let drive_end = ((m.k + m.k1) * d - r * state.q) / self.limits;
            // A negative outward rate indicates stopping; incompatible
            // normals can also conceal a reversal across the ellipse.
            if resolve
                && (start.dot(normal) <= 0.0
                    || normal.dot(drive_end) < 0.0
                    || start.dot(drive_end) < 0.0
                    || normal.dot(drive) < 0.0)
            {
                return self.split(p, dd, depth, out, rate);
            }
        }

        let du = d - slip;
        let mut visco = p.dissipation(s, du);
        if self.active != DVec2::ONE {
            let free = masked(old, DVec2::ONE - self.active);
            let recovered = m.recover(free, p.h);
            state.u += recovered.u;
            state.q += recovered.q;
            slip += dd - d - (recovered.u - free.u);
            visco += m.energy(free) * -(-2.0 * p.h / m.free_tau()).exp_m1();
        }
        let stress = m.stress(state) * self.active + self.bias;
        let norm2 = (stress / self.limits).length_squared();
        if norm2 > 1.0 + ELLIPSE_TOL || (sliding && (norm2 - 1.0).abs() > ELLIPSE_TOL) {
            return Err(PointError::NoConvergence);
        }
        let traction = if sliding {
            stress
        } else {
            p.mean(s, du) + self.bias
        };
        if let Some(d) = rate {
            let db = (p.alpha - p.beta) * d.log_h;
            let dg = ((p.beta - p.alpha) / r - p.gamma) * d.log_h;
            let dq = p.alpha * (d.state.q - r * d.log_h * s.q);
            let dx = p.h * d.velocity + d.log_h * dd;
            let bias = self.bias * d.log_p;
            let dk = db * m.k1;
            let du_rate = if let Some(ret) = projection {
                let trial_rate = m.k * d.state.u + dq + p.k_alg * dx + dk * dd + bias;
                dx - ret.slip_derivative(self.limits, p.k_alg, dk, trial_rate, d.log_p)
            } else {
                dx
            };
            let next = State {
                u: d.state.u + du_rate,
                q: dq + dk * du + p.beta * m.k1 * du_rate,
            };
            let dt = if sliding {
                m.stress(next)
            } else {
                p.mean(d.state, du_rate) + db * s.q + dg * m.k1 * du
            };
            d.impulse += p.h * (dt + bias + traction * d.log_h);
            d.state = next;
        }
        let friction = stress.dot(slip);
        if friction < 0.0 || visco < 0.0 {
            return Err(PointError::NegativeDissipation);
        }
        let work = traction.dot(dd);
        let bias_work = self.bias.dot(du);
        out.residual(work - bias_work - (m.energy(state) - m.energy(old)) - friction - visco);
        out.state = state;
        out.end_stress = stress;
        out.stress_impulse += p.h * traction;
        out.slip_delta += slip;
        out.slip_m += slip.length();
        out.friction_heat += friction;
        out.visco_heat += visco;
        out.work += work;
        out.abs_work += work.abs();
        out.bias_work += bias_work;
        Ok(())
    }

    fn split(
        self,
        p: Prepared,
        dd: DVec2,
        depth: u32,
        out: &mut PointResult,
        mut rate: Option<&mut Sensitivity>,
    ) -> Result<(), PointError> {
        if depth >= MAX_DEPTH {
            return Err(PointError::NoConvergence);
        }
        let half = p.material.prepare(0.5 * p.h)?;
        out.subdivisions += 1;
        self.integrate(half, 0.5 * dd, depth + 1, out, rate.as_deref_mut())?;
        self.integrate(half, 0.5 * dd, depth + 1, out, rate)
    }
}

#[cfg(test)]
mod tests {
    use super::super::sls::Material;
    use super::*;

    const X: DVec2 = DVec2::X;
    const Z: DVec2 = DVec2::ZERO;
    const L: DVec2 = DVec2::ONE;

    fn material(rho: f64) -> Material {
        Material {
            k: L,
            k1: rho * L,
            tau: 0.001,
        }
    }

    fn close(a: f64, b: f64) {
        assert!((a - b).abs() < 1e-10 * (1.0 + b.abs()), "{a} vs {b}");
    }

    fn check(m: Material, old: State, r: PointResult) {
        assert!(r.friction_heat >= 0. && r.visco_heat >= 0. && r.release >= 0.);
        assert!(r.abs_numerical >= r.numerical.abs() - 1e-14);
        close(
            r.work - r.bias_work,
            m.energy(r.state) - m.energy(old)
                + r.friction_heat
                + r.visco_heat
                + r.release
                + r.numerical,
        );
    }

    #[test]
    fn elastic_constant_mu_ramp_and_reverse() {
        // M1 constant-mu scale: 1 cm at yield. Unlike an endpoint-only
        // quadrature, the first half of loading contributes a triangle.
        let m = Material {
            k: L * 1e7,
            ..material(0.)
        };
        let p = m.prepare(0.001).unwrap();
        let old = State::default();
        let a = step(p, old, 0.02 * X, 1e5 * L, Z).unwrap();
        check(m, old, a);
        close(a.state.u.x, 0.01);
        close(a.end_stress.x, 1e5);
        close(a.stress_impulse.x, 75.);
        close(a.slip_m, 0.01);
        close(a.work, 1500.);
        close(a.friction_heat, 1000.);
        close(a.visco_heat + a.abs_numerical, 0.);
        let b = step(p, a.state, -0.04 * X, 1e5 * L, Z).unwrap();
        check(m, a.state, b);
        close(b.end_stress.x, -1e5);
        close(b.stress_impulse.x, -50.);
        close(b.slip_delta.x, -0.02);
        close(b.friction_heat, 2000.);
        assert!(b.subdivisions > 0);
    }

    #[test]
    fn combined_sliding_refines_and_mirrors() {
        let m = Material {
            k: DVec2::new(2., 0.8),
            ..material(0.)
        };
        let l = DVec2::new(1., 0.65);
        let old = State { u: X / 2., q: Z };
        let d = DVec2::new(0.3, -0.4);
        let p = m.prepare(0.001).unwrap();
        let a = step(p, old, d, l, Z).unwrap();
        check(m, old, a);
        close((a.end_stress / l).length(), 1.);
        close(
            a.slip_delta
                .normalize()
                .dot((a.end_stress / l / l).normalize()),
            1.,
        );
        close(a.friction_heat, a.end_stress.dot(a.slip_delta));
        close(a.work, a.end_stress.dot(d));
        assert_eq!(a.stress_impulse, p.h * a.end_stress);
        assert!(a.numerical > 0. && a.visco_heat == 0.);
        let mirror = DVec2::new(1., -1.);
        let b = step(p, old, mirror * d, l, Z).unwrap();
        assert_eq!(a.end_stress * mirror, b.end_stress);
        close(a.work, b.work);
        let mut s = old;
        let mut error = 0.;
        for _ in 0..64 {
            let fine = step(m.prepare(p.h / 64.).unwrap(), s, d / 64., l, Z).unwrap();
            check(m, s, fine);
            error += fine.abs_numerical;
            s = fine.state;
        }
        assert!(error < a.abs_numerical / 20.);
    }

    #[test]
    fn stick_has_loss_but_no_friction_and_is_partition_independent() {
        let m = material(0.5);
        let old = State {
            u: 0.2 * X,
            q: 0.1 * X,
        };
        let dd = DVec2::new(-0.2, 0.4);
        let bias = DVec2::new(0.1, -0.1);
        let full = step(m.prepare(0.002).unwrap(), old, dd, L, bias).unwrap();
        check(m, old, full);
        assert!(full.visco_heat > 0. && full.friction_heat == 0.);
        close(full.abs_numerical, 0.);
        close(full.bias_work, dd.dot(bias));
        let p = m.prepare(0.001).unwrap();
        let a = step(p, old, dd / 2., L, bias).unwrap();
        let b = step(p, a.state, dd / 2., L, bias).unwrap();
        close(
            (full.stress_impulse - a.stress_impulse - b.stress_impulse).length(),
            0.,
        );
        close(full.visco_heat, a.visco_heat + b.visco_heat);
    }

    #[test]
    fn interior_peak_yields_then_stops_even_with_both_endpoints_inside() {
        // Sticking would give 2.3 - 0.5 t - 1.5 exp(-t), t in ms:
        // 0.8 -> 1.25 at ln(3) -> 0.327. During sliding u+q=1,
        // q'=-q/2. Sliding stops at q=-1, then sticking resumes.
        let m = material(1.);
        let old = State {
            u: 2.8 * X,
            q: -2. * X,
        };
        let r = step(m.prepare(0.004).unwrap(), old, -2. * X, L, Z).unwrap();
        check(m, old, r);
        assert!(r.subdivisions > 0 && r.visco_heat > 0.);
        let mut t: f64 = 0.25;
        for _ in 0..6 {
            t -= (1.3 - 0.5 * t - 1.5 * (-t).exp()) / (1.5 * (-t).exp() - 0.5);
        }
        let stop = t + 2. * (1.8 - 0.5 * t).ln();
        let slip = 0.8 - 0.5 * stop;
        assert!((r.slip_m - slip).abs() < 0.005, "{r:?}");
        close(r.friction_heat, r.slip_m);
        assert!(r.end_stress.x.abs() < 0.5);
    }

    #[test]
    fn opposite_sliding_phases_do_not_cancel_distance_or_heat() {
        // Same initial transient as above, but keep driving until opposite
        // yield. Bias contributes to work on du only, even while sliding.
        let m = material(1.);
        let old = State {
            u: 2.6 * X,
            q: -2. * X,
        };
        let bias = 0.2 * X;
        let r = step(m.prepare(0.01).unwrap(), old, -5. * X, L, bias).unwrap();
        check(m, old, r);
        close(r.end_stress.x, -1.);
        assert!(r.slip_m > r.slip_delta.length() + 0.2);
        close(r.friction_heat, r.slip_m);
        close(r.bias_work, bias.dot(r.state.u - old.u));
        close(r.work, -500. * r.stress_impulse.x);
        assert!(r.abs_work > r.work.abs());
    }

    #[test]
    fn shrinking_boundary_releases_without_heating_or_impulse_at_jump() {
        let old = State { u: X, q: X };
        let m = material(1.);
        let p = m.prepare(0.001).unwrap();
        let r = step(p, old, Z, L, 0.2 * X).unwrap();
        check(m, old, r);
        close(r.state.u.x, 0.4);
        close(r.state.q.x, 0.4 * (-1_f64).exp());
        close(r.bias_work, -0.12);
        close(r.release, 0.96);
        close(
            r.stress_impulse.x,
            p.h * (0.6 + 0.4 * (1. - (-1_f64).exp())),
        );
        close(r.work + r.slip_m + r.friction_heat, 0.);
        assert!(r.visco_heat > 0.);

        // Continuous pressure ramp on a spring: telescoping releases,
        // independent of partition, right-endpoint pressure quadrature.
        let m = material(0.);
        for n in [1, 16, 128] {
            let mut s = State { u: X, q: Z };
            let mut release = 0.;
            let mut impulse = 0.;
            for i in 1..=n {
                let l = 1. - 0.5 * i as f64 / n as f64;
                let a = step(m.prepare(0.001 / n as f64).unwrap(), s, Z, l * L, Z).unwrap();
                check(m, s, a);
                close(a.slip_m + a.visco_heat + a.friction_heat, 0.);
                release += a.release;
                impulse += a.stress_impulse.x;
                s = a.state;
            }
            close(release, 0.375);
            close(impulse, 0.001 * (0.75 - 0.25 / n as f64));
        }
    }

    #[test]
    fn degenerate_axes_unload_and_recover_independently() {
        let m = material(1.);
        let old = State { u: X, q: Z };
        let p = m.prepare(0.002).unwrap();
        let dd = DVec2::new(1., 2.);
        for limits in [Z, DVec2::Y] {
            let r = step(p, old, dd, limits, 3. * X).unwrap();
            check(m, old, r);
            close(r.release, 0.25);
            close(r.state.u.x, 0.5 * (-1_f64).exp());
            close(r.state.q.x, -r.state.u.x);
            close(r.slip_delta.x, 1.5 - r.state.u.x);
            close(r.end_stress.x, 0.);
            close(r.stress_impulse.x, 0.);
            close(r.bias_work, 0.);
            if limits == Z {
                close(r.visco_heat, 0.25 * (1. - (-2_f64).exp()));
                close(r.work + r.friction_heat, 0.);
            } else {
                assert!(r.friction_heat > 0.);
                close(r.end_stress.y, 1.);
                close(r.friction_heat, r.slip_delta.y);
            }
        }
    }

    #[test]
    fn rejects_invalid_inputs_and_unresolved_event() {
        let m = material(0.);
        for limits in [-X, DVec2::NAN] {
            assert!(matches!(
                step(m.prepare(0.001).unwrap(), State::default(), Z, limits, Z),
                Err(PointError::InvalidInput)
            ));
        }
        assert!(matches!(
            step(m.prepare(100.).unwrap(), State::default(), 3. * X, L, Z),
            Err(PointError::NoConvergence)
        ));
    }
}
