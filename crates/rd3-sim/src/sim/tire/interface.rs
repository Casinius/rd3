//! Associated return for a frozen friction ellipse (positive axes only).
use super::sls::PointError;
use glam::DVec2;

#[derive(Clone, Copy, Debug)]
pub(super) struct Return {
    pub stress: DVec2,
    denom: DVec2,
    pub slip: DVec2,
    pub iterations: u32,
}

impl Return {
    /// Differentiate the same associated projection. Both limits scale with
    /// pressure, so absorb its square in the multiplier before differentiating.
    pub fn slip_derivative(
        self,
        limits: DVec2,
        k: DVec2,
        dk: DVec2,
        trial_rate: DVec2,
        log_p: f64,
    ) -> DVec2 {
        let n = self.stress / limits / limits;
        let drive = trial_rate - dk * self.slip;
        let free = drive / self.denom;
        let direction = k * n / self.denom;
        let multiplier = (n.dot(free) - log_p) / n.dot(direction);
        (drive - free + multiplier * direction) / k
    }
}

/// The caller handles traction-free axes separately. `k` is the diagonal
/// tangent for this particular return, not necessarily the relaxed stiffness.
pub(super) fn project(trial: DVec2, k: DVec2, limits: DVec2) -> Result<Return, PointError> {
    if !trial.is_finite()
        || !k.is_finite()
        || !limits.is_finite()
        || k.min_element() <= 0.0
        || limits.min_element() <= 0.0
    {
        return Err(PointError::InvalidInput);
    }
    let a = trial / limits;
    let norm = a.length();
    if norm <= 1.0 {
        return Ok(Return {
            stress: trial,
            denom: DVec2::ONE,
            slip: DVec2::ZERO,
            iterations: 0,
        });
    }
    if trial.x == 0.0 || trial.y == 0.0 {
        let stress = trial.clamp(-limits, limits);
        let slip = (trial - stress) / k;
        if !slip.is_finite() || !stress.dot(slip).is_finite() {
            return Err(PointError::NoConvergence);
        }
        return Ok(Return {
            stress,
            denom: DVec2::ONE + (stress.dot(slip) * k / limits / limits),
            slip,
            iterations: 1,
        });
    }

    let c = k / limits / limits;
    if !norm.is_finite() || !c.is_finite() || c.min_element() <= 0.0 {
        return Err(PointError::NoConvergence);
    }
    // Tighten the norm bracket: neither component may exceed one at
    // the root, and both <= 1/sqrt(2) suffice. Start Newton on the
    // convex, positive side of F, including for very unequal stiffnesses.
    let mut lo = ((norm - 1.0) / c.max_element()).max(((a.abs() - DVec2::ONE) / c).max_element());
    let mut hi = ((norm - 1.0) / c.min_element())
        .min(((a.abs() * std::f64::consts::SQRT_2 - DVec2::ONE) / c).max_element());
    let mut lambda = lo;
    for iterations in 1..=48 {
        let denom = DVec2::ONE + lambda * c;
        let t = trial / denom;
        let n = t / limits;
        let f = n.length_squared() - 1.0;
        if f.abs() <= 1e-12 {
            let slip = lambda * n / limits;
            let heat = t.dot(slip);
            if !slip.is_finite() || !heat.is_finite() {
                return Err(PointError::NoConvergence);
            }
            if heat < 0.0 {
                return Err(PointError::NegativeDissipation);
            }
            return Ok(Return {
                stress: t,
                denom,
                slip,
                iterations,
            });
        }
        if f > 0.0 {
            lo = lambda;
        } else {
            hi = lambda;
        }
        let next = lambda + 0.5 * f / (n * n).dot(c / denom);
        lambda = if lo < next && next < hi {
            next
        } else {
            lo + 0.5 * (hi - lo)
        };
    }
    Err(PointError::NoConvergence)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axial_stick_and_signed_slip() {
        let l = DVec2::new(2., 3.);
        for trial in [DVec2::ZERO, DVec2::X * 2., -DVec2::Y * 3.] {
            let r = project(trial, DVec2::ONE, l).unwrap();
            assert_eq!(r.stress, trial);
            assert_eq!(r.slip, DVec2::ZERO);
            assert_eq!(r.iterations, 0);
        }
        let r = project(-DVec2::Y * 7., DVec2::splat(2.), l).unwrap();
        assert_eq!(r.stress, -DVec2::Y * 3.);
        assert_eq!(r.slip, -DVec2::Y * 2.);
    }

    #[test]
    fn recover_known_normal_returns() {
        let l = DVec2::new(100_000., 65_000.);
        for k in [DVec2::new(2e7, 8e6), DVec2::new(1e3, 1e11)] {
            for lambda in [1e-5, 10., 1e4] {
                let t = DVec2::new(0.6, -0.8) * l;
                let ds = lambda * t / l / l;
                let r = project(t + k * ds, k, l).unwrap();
                assert!(((r.stress - t) / l).length() < 1e-11);
                assert!((r.slip - ds).length() < 1e-11);
                assert!(r.stress.dot(r.slip) >= 0.);
            }
        }
    }
}
