//! Standard linear solid in the two tread directions. SI units per unit area.
//! State stays in f64: casting q back to f32 after each very short residence
//! interval can entirely erase a long sequence of small relaxation increments.
use glam::DVec2;

// Provisional bench calibration, not measured compound properties.
pub const RHO: f64 = 0.25;
pub const TAU_S: f64 = 0.004;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PointError {
    InvalidInput,
    NoConvergence,
    NegativeDissipation,
}

#[derive(Debug, Default, Clone, Copy, PartialEq)]
pub struct State {
    pub u: DVec2, // total deformation, m
    pub q: DVec2, // Maxwell stress, Pa
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Material {
    pub k: DVec2, // equilibrium stiffness, N/m³
    pub k1: DVec2,
    pub tau: f64,
}

#[derive(Debug, Clone, Copy)]
pub struct Prepared {
    pub material: Material,
    pub h: f64,
    pub alpha: f64,
    pub beta: f64,
    pub gamma: f64,
    pub k_alg: DVec2,
    decay: f64,
    // Coefficients of the positive quadratic form for viscous dissipation.
    loss: [f64; 3],
}

impl Material {
    /// Match the integrated small-slip stiffness over one reference residence.
    pub fn calibrated(reference: DVec2, half_length: f64, rho: f64, tau: f64) -> Self {
        let z = 2. * half_length / (20. * tau);
        let f = if z.abs() < 1e-3 {
            1. - z / 3. + z * z / 12.
        } else {
            2. * (z + (-z).exp_m1()) / (z * z)
        };
        let k = reference / (1. + rho * f);
        Self {
            k,
            k1: rho * k,
            tau,
        }
    }

    /// A zero-time event changes constraints only and must not be integrated.
    pub fn prepare(self, h: f64) -> Result<Prepared, PointError> {
        let r = h / self.tau;
        if !self.k.is_finite()
            || !self.k1.is_finite()
            || self.k.min_element() <= 0.
            || self.k1.min_element() < 0.
            || self.tau <= 0.
            || !r.is_finite()
            || r <= 0.
        {
            return Err(PointError::InvalidInput);
        }
        let decay = (-r).exp_m1();
        let alpha = if r < 0.5 { 1. + decay } else { (-r).exp() };
        let a = -decay * (1. + alpha) / (2. * r);
        let (beta, gamma, b, c) = if r < 1e-3 {
            let rr = r * r;
            (
                1. - r / 2. + rr / 6. - rr * r / 24.,
                0.5 - r / 6. + rr / 24. - rr * r / 120.,
                0.5 - r / 2. + 7. * rr / 24.,
                1. / 3. - r / 4. + 7. * rr / 60.,
            )
        } else {
            let beta = -decay / r;
            (
                beta,
                (1. - beta) / r,
                (beta - a) / r,
                (1. - 2. * beta + a) / (r * r),
            )
        };
        // One inventory clock requires the same free-recovery time on
        // both participating axes. A pure spring stores no free energy.
        let rho = self.k1 / self.k;
        if !rho.is_finite()
            || (rho.min_element() > 0. && (rho.x - rho.y).abs() > 1e-12 * rho.max_element())
        {
            return Err(PointError::InvalidInput);
        }
        let k_alg = self.k + beta * self.k1;
        if !k_alg.is_finite() {
            return Err(PointError::InvalidInput);
        }
        Ok(Prepared {
            material: self,
            h,
            alpha,
            beta,
            gamma,
            k_alg,
            decay,
            loss: [r * a, 2. * r * b, r * c],
        })
    }

    #[inline]
    pub fn stress(self, s: State) -> DVec2 {
        self.k * s.u + s.q
    }

    #[inline]
    pub fn energy(self, s: State) -> f64 {
        0.5 * (s.u.dot(self.k * s.u) + self.branch_sum(s.q * s.q))
    }

    #[inline]
    fn branch_sum(self, numerator: DVec2) -> f64 {
        let mut sum = 0.;
        for i in 0..2 {
            if self.k1[i] > 0. {
                sum += numerator[i] / self.k1[i];
            }
        }
        sum
    }

    /// Remove traction instantaneously at fixed dashpot deformation.
    pub fn unload(self, s: State) -> State {
        let u = DVec2::select(
            self.k1.cmpgt(DVec2::ZERO),
            (self.k1 * s.u - s.q) / (self.k + self.k1),
            DVec2::ZERO,
        );
        State { u, q: -self.k * u }
    }

    /// Ring materials have a shared branch/equilibrium ratio on both axes.
    pub fn free_tau(self) -> f64 {
        self.tau * (1. + (self.k1 / self.k).max_element())
    }

    pub fn recover(self, unloaded: State, dt: f64) -> State {
        let u = unloaded.u * (-dt / self.free_tau()).exp();
        State { u, q: -self.k * u }
    }
}

impl Prepared {
    #[inline]
    pub fn condense(self, old: State) -> DVec2 {
        self.material.k * old.u + self.alpha * old.q
    }

    #[inline]
    pub fn advance(self, old: State, du: DVec2) -> State {
        let w = self.beta * self.material.k1 * du;
        let q = if self.alpha > 0.5 {
            old.q + (self.decay * old.q + w)
        } else {
            self.alpha * old.q + w
        };
        State {
            u: old.u + du,
            q: DVec2::select(self.material.k1.cmpgt(DVec2::ZERO), q, DVec2::ZERO),
        }
    }

    #[inline]
    pub fn mean(self, old: State, du: DVec2) -> DVec2 {
        self.material.k * (old.u + 0.5 * du)
            + self.beta * old.q
            + self.gamma * self.material.k1 * du
    }

    #[inline]
    pub fn dissipation(self, old: State, du: DVec2) -> f64 {
        let [a, b, c] = self.loss;
        let w = self.material.k1 * du;
        self.material
            .branch_sum(a * old.q * old.q + b * old.q * w + c * w * w)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn rubber() -> Material {
        Material {
            k: DVec2::new(2e8, 1e8),
            k1: DVec2::new(1e8, 5e7),
            tau: 0.004,
        }
    }
    fn close(a: f64, b: f64, tol: f64) {
        assert!((a - b).abs() <= tol * (1. + b.abs()), "{a} vs {b}");
    }
    #[test]
    fn relaxation_and_free_creep() {
        let m = rubber();
        let u = DVec2::splat(0.002);
        let s = State { u, q: m.k1 * u };
        let t = m.tau * 2.;
        let relaxed = m.prepare(t).unwrap().advance(s, DVec2::ZERO);
        close(
            m.stress(relaxed).x,
            400000. + 200000. * (-2f64).exp(),
            1e-12,
        );
        let free = m.unload(relaxed);
        assert_eq!(m.stress(free), DVec2::ZERO);
        close(
            m.recover(free, 0.006).u.x,
            0.002 * (1. - (-2f64).exp()) / (3. * std::f64::consts::E),
            1e-13,
        );
        // Creep under a held stress, using only the algorithmic endpoint constraint.
        let p = m.prepare(0.006 / 1000.).unwrap();
        let stress = m.stress(s);
        let mut held = s;
        for _ in 0..1000 {
            held = p.advance(held, (stress - p.condense(held)) / p.k_alg);
        }
        close(held.u.x, 0.003 - 0.001 / std::f64::consts::E, 1e-10);
    }
    #[test]
    fn ramp_partition_and_work_identity() {
        let m = rubber();
        let old = State {
            u: DVec2::splat(0.001),
            q: DVec2::new(-1e5, 2e4),
        };
        let du = DVec2::new(0.002, -0.0007);
        for i in -8..=2 {
            let r = 10f64.powi(i);
            let p = m.prepare(r * m.tau).unwrap();
            let end = p.advance(old, du);
            // Constant rate particular solution plus homogeneous transient.
            let q_inf = m.k1.x * du.x / r;
            close(end.q.x, q_inf + (old.q.x - q_inf) * (-r).exp(), 2e-8);
            close(
                p.mean(old, du).dot(du) - (m.energy(end) - m.energy(old)),
                p.dissipation(old, du),
                1e-8,
            );
            let part = m.prepare(p.h / 128.).unwrap();
            let mut s = old;
            let (mut j, mut loss) = (DVec2::ZERO, 0.);
            for _ in 0..128 {
                loss += part.dissipation(s, du / 128.);
                j += part.mean(s, du / 128.) * part.h;
                s = part.advance(s, du / 128.);
            }
            assert!(s.q.distance(end.q) < 1e-6 && s.u.distance(end.u) < 1e-15);
            assert!(j.distance(p.mean(old, du) * p.h) < 1e-8);
            close(loss, p.dissipation(old, du), 1e-8);
        }
    }
    #[test]
    fn sinusoidal_storage_and_loss_moduli() {
        let m = rubber();
        let n = 2048;
        let da = std::f64::consts::TAU / n as f64;
        let p = m.prepare(da * m.tau).unwrap(); // omega*tau = 1
        let mut s = State::default();
        let mut harmonic = DVec2::ZERO;
        for i in 1..=6 * n {
            let (sin, cos) = (da * i as f64).sin_cos();
            s = p.advance(s, DVec2::X * sin - s.u);
            if i > 5 * n {
                harmonic += m.stress(s).x * DVec2::new(sin, cos) * (2. / n as f64);
            }
        }
        close(harmonic.x, 2.5e8, 2e-6);
        close(harmonic.y, 0.5e8, 2e-6);
    }
    #[test]
    fn recovery_when_only_lateral_branch_is_present() {
        let mut m = rubber();
        m.k1.x = 0.;
        let s = State {
            u: DVec2::ONE,
            q: DVec2::X,
        };
        assert_eq!(m.prepare(0.001).unwrap().advance(s, DVec2::ZERO).q.x, 0.);
        let free = m.unload(s);
        assert_eq!(free.u.x, 0.);
        close(
            m.recover(free, 0.006).u.y,
            1. / (3. * std::f64::consts::E),
            1e-13,
        );
        m.k1.x = 2e8;
        assert!(m.prepare(0.001).is_err());
    }
    #[test]
    fn tiny_intervals_and_elastic_limit() {
        let mut m = rubber();
        let p = m.prepare(m.tau * 1e-8).unwrap();
        let mut s = State {
            u: DVec2::ONE,
            q: DVec2::ONE,
        };
        let mut single = 1f32;
        for _ in 0..100000 {
            single *= p.alpha as f32;
            s = p.advance(s, DVec2::ZERO);
        }
        close(s.q.x, (-0.001f64).exp(), 1e-12);
        assert!((single as f64 - s.q.x).abs() > 0.0009);
        m.k1 = DVec2::ZERO;
        let p = m.prepare(0.01).unwrap();
        let s = p.advance(State::default(), DVec2::ONE);
        assert_eq!(m.unload(s), State::default());
        assert_eq!(m.energy(s), 1.5e8);
        assert_eq!(p.dissipation(s, DVec2::ONE), 0.);
        for h in [0., -1., f64::NAN] {
            assert!(m.prepare(h).is_err());
        }
    }
}
