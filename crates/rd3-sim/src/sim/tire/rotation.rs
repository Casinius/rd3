//! Implicit wheel degree of freedom. All probes share the same committed material state.
use super::{
    BrushTire, TireForce,
    lagrangian::{Error, LagrangianWheel, Step, WheelInput},
    sls::PointError,
};
use glam::Vec3;

#[derive(Clone, Copy, Debug)]
pub struct Rotation {
    pub omega: f32,
    pub inertia: f32,
    /// External driving torque excluding brakes and contact (Nm).
    pub torque: f32,
    /// Maximum opposing torque. At rest the brake supplies only the required reaction.
    pub brake_capacity: f32,
    pub forward: Vec3,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct Solution {
    pub omega: f32,
    pub step: Step,
    pub residual_nms: f32,
    pub brake_nm: f32,
    pub probes: u32,
    pub iterations: u32,
    pub refinement: u32,
    /// Number of centered same-material derivative evaluations (pairs of probes).
    pub differences: u32,
}

impl WheelInput {
    /// Use exactly the same projected force for body and wheel (rolling resistance excluded).
    pub fn tangent(&self, step: &Step, k: usize) -> (Vec3, Vec3) {
        self.project(&step.lanes[k], k)
    }
    pub(super) fn project_rates(&self, rates: [glam::Vec2; 5]) -> Vec3 {
        rates
            .into_iter()
            .enumerate()
            .map(|(k, d)| {
                self.project(
                    &TireForce {
                        fx: d.x,
                        fy: d.y,
                        ..Default::default()
                    },
                    k,
                )
                .0
            })
            .sum()
    }
    fn project(&self, force: &TireForce, k: usize) -> (Vec3, Vec3) {
        let frame = self.lanes[k].basis;
        let raw = BrushTire::to_world(force, frame.forward, frame.right);
        let n = frame.forward.cross(frame.right);
        (raw - n * raw.dot(n), raw)
    }
}

impl LagrangianWheel {
    pub fn solve(
        &mut self,
        tire: &BrushTire,
        input: &WheelInput,
        rot: Rotation,
    ) -> Result<Solution, Error> {
        let mut probes = 0;
        let mut iterations = 0;
        // A local slip jump can leave the coarse-grained impulse discontinuous.
        // Refine *all* residence intervals, always restarting at the committed state.
        let mut failure = Error::InvalidInput;
        let mut differences = 0;
        for refinement in super::lagrangian::REFINEMENTS {
            match self.attempt(
                tire,
                input,
                rot,
                refinement,
                &mut probes,
                &mut iterations,
                &mut differences,
            ) {
                Err(e @ (Error::WheelResidual(_) | Error::Material(PointError::NoConvergence))) => {
                    failure = e
                }
                Ok(solution) => {
                    self.commit_candidate();
                    return Ok(solution);
                }
                Err(e) => return Err(e),
            }
        }
        Err(failure)
    }

    fn attempt(
        &mut self,
        tire: &BrushTire,
        input: &WheelInput,
        rot: Rotation,
        refinement: u32,
        probes: &mut u32,
        iterations: &mut u32,
        differences: &mut u32,
    ) -> Result<Solution, Error> {
        let Rotation {
            omega: old,
            inertia,
            torque,
            brake_capacity,
            forward,
        } = rot;
        if !(inertia > 0.
            && inertia.is_finite()
            && torque.is_finite()
            && brake_capacity >= 0.
            && brake_capacity.is_finite()
            && forward.is_finite())
        {
            return Err(Error::InvalidInput);
        }
        let r = self.state().ring.radius;
        let dt = input.dt;
        let mut probe =
            |omega: f32, rate: Option<&mut [glam::Vec2; 5]>, pairs| -> Result<Solution, Error> {
                *probes += 1;
                let step =
                    self.evaluate_refined(tire, input, old, omega, refinement as f32, rate)?;
                *iterations += step.iterations;
                let sum: Vec3 = (0..5).map(|k| input.tangent(&step, k).0).sum();
                let free = inertia * old + dt * (torque - r * sum.dot(forward));
                let brake_nm = (free / dt).clamp(-brake_capacity, brake_capacity);
                let residual_nms = inertia * omega - (free - dt * brake_nm);
                Ok(Solution {
                    omega,
                    step,
                    residual_nms,
                    brake_nm,
                    probes: *probes,
                    iterations: *iterations,
                    refinement,
                    differences: pairs,
                })
            };
        let eps = (old.abs() * 1e-3).max(2e-3 / r);
        let mut rates = [glam::Vec2::ZERO; 5];
        let predict = refinement == 1 && old.abs() > eps;
        let base = probe(old, predict.then_some(&mut rates), *differences)?;
        if base.residual_nms == 0. {
            return Ok(base);
        }
        // The derivative is for the integrated, projected impulse. Do not
        // substitute a point stiffness or differentiate across brake hold.
        let mut slope = inertia + dt * r * input.project_rates(rates).dot(forward);
        let predicted = old - base.residual_nms / slope;
        if !predict
            || !slope.is_finite()
            || slope < 0.5 * inertia
            || predicted * old <= 0.
            || predicted.abs() <= old.abs() * 0.5
            || (brake_capacity > 0. && base.brake_nm.abs() < brake_capacity)
        {
            *differences += 1;
            slope = (probe(old + eps, None, *differences)?.residual_nms
                - probe(old - eps, None, *differences)?.residual_nms)
                / (2. * eps);
        }
        let mut best = base;
        let mut prev = base;
        let mut derivative = slope;
        let mut lo = f32::NEG_INFINITY;
        let mut hi = f32::INFINITY;
        // Secant with a shrinking bracket. Negative tire slope must not drive the
        // effective inertia to zero. Require an actual residual, not just small Δω.
        let tol = 2e-4 + 4. * f32::EPSILON * old.abs() * inertia;
        for _ in 0..24 {
            let f = prev.residual_nms;
            if f < 0. {
                lo = prev.omega;
            } else if f > 0. {
                hi = prev.omega;
            }
            let mut next = prev.omega - f / derivative.max(0.5 * inertia);
            if f == 0. {
                next = prev.omega;
            } else if !(next > lo && next < hi) && lo.is_finite() && hi.is_finite() {
                next = 0.5 * (lo + hi);
            } else if next == prev.omega {
                next = prev.omega - f / inertia;
            }
            if brake_capacity > 0. && (prev.omega - f / inertia).abs() < 1e-5 {
                next = 0.;
            }
            let candidate = probe(next, None, *differences)?;
            if candidate.residual_nms.abs() <= tol {
                return Ok(candidate);
            }
            if candidate.residual_nms.abs() < best.residual_nms.abs() {
                best = candidate;
            }
            if next == prev.omega || hi - lo <= 2. * f32::EPSILON * next.abs() {
                break;
            }
            derivative = if prev.omega == old
                && (prev.step.edges != candidate.step.edges
                    || prev.step.swept != candidate.step.swept)
            {
                // The predicted step crossed a grid event. Re-linearize the
                // residual at the new speed, still without committing anything.
                *differences += 1;
                (probe(next + eps, None, *differences)?.residual_nms
                    - probe(next - eps, None, *differences)?.residual_nms)
                    / (2. * eps)
            } else {
                (candidate.residual_nms - f) / (next - prev.omega)
            };
            prev = candidate;
        }
        Err(Error::WheelResidual(best.residual_nms))
    }
}
