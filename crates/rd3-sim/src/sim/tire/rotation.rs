//! Implicit wheel degree of freedom. All probes share the same committed material state.
use super::{
    BrushTire,
    lagrangian::{Error, LagrangianWheel, Step, WheelInput},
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
}

impl WheelInput {
    /// Use exactly the same projected force for body and wheel (rolling resistance excluded).
    pub fn tangent(&self, step: &Step, k: usize) -> (Vec3, Vec3) {
        let frame = self.lanes[k].basis;
        let raw = BrushTire::to_world(&step.lanes[k], frame.forward, frame.right);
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
        let mut residual = f32::INFINITY;
        for refinement in [1, 2, 4, 8, 16, 32, 64] {
            match self.attempt(tire, input, rot, refinement, &mut probes, &mut iterations) {
                Err(Error::WheelResidual(e)) => residual = e,
                Ok(solution) => {
                    self.commit_candidate();
                    return Ok(solution);
                }
                Err(e) => return Err(e),
            }
        }
        Err(Error::WheelResidual(residual))
    }

    fn attempt(
        &mut self,
        tire: &BrushTire,
        input: &WheelInput,
        rot: Rotation,
        refinement: u32,
        probes: &mut u32,
        iterations: &mut u32,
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
        let mut probe = |omega: f32| -> Result<Solution, Error> {
            let step = self.evaluate_refined(tire, input, old, omega, refinement as f32)?;
            *probes += 1;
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
            })
        };
        let eps = (old.abs() * 1e-3).max(2e-3 / r);
        let base = probe(old)?;
        let slope = (probe(old + eps)?.residual_nms - probe(old - eps)?.residual_nms) / (2. * eps);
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
            let candidate = probe(next)?;
            if candidate.residual_nms.abs() <= tol {
                return Ok(candidate);
            }
            if candidate.residual_nms.abs() < best.residual_nms.abs() {
                best = candidate;
            }
            if next == prev.omega || hi - lo <= 2. * f32::EPSILON * next.abs() {
                break;
            }
            derivative = (candidate.residual_nms - f) / (next - prev.omega);
            prev = candidate;
        }
        Err(Error::WheelResidual(best.residual_nms))
    }
}
