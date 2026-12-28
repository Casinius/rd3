//! Whole-wheel material transport. A probe overwrites sparse scratch only. `advance` and
//! the implicit wheel solve commit exactly the candidate that produced the impulse.
use super::{
    BrushTire, TireForce,
    rubber::{PointError, PointLaw, PointState},
    tread::{Basis, GeometryError, Hot, Ring, TreadState, Trial, Window},
};
use glam::Vec2;
use std::f32::consts::{PI, TAU};

#[derive(Debug, Clone, Copy)]
pub struct LaneInput {
    pub load_n: f32,
    pub width_m: f32,
    pub v_long: f32,
    pub v_lat: f32,
    pub yaw_rate: f32,
    pub surface_thermal: f32,
    pub center_angle: f32,
    pub basis: Basis,
}
impl Default for LaneInput {
    fn default() -> Self {
        Self {
            load_n: 0.,
            width_m: 0.,
            v_long: 0.,
            v_lat: 0.,
            yaw_rate: 0.,
            surface_thermal: 1.,
            center_angle: 0.,
            basis: Basis::default(),
        }
    }
}
#[derive(Debug, Clone, Copy)]
pub struct WheelInput {
    pub lanes: [LaneInput; 5],
    pub fz: f32,
    pub camber: f32,
    /// Committed WheelState::spin, never a separate tread clock.
    pub spin: f32,
    pub dt: f32,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct Step {
    /// Sum in local axes, excluding forces' moment arms about the wheel center.
    pub force: TireForce,
    pub lanes: [TireForce; 5],
    pub normal_impulse: f32,
    pub heat_j: f32,
    pub release_j: f32,
    pub work_j: f32,
    pub bias_work_j: f32,
    pub elastic_change_j: f32,
    pub delta_angle: f32,
    pub iterations: u32,
    pub jumps: u32,
    pub swept: usize,
}

#[derive(Debug, Clone, Copy)]
pub enum Error {
    Geometry(GeometryError),
    Material(PointError),
    InvalidInput,
    WheelResidual(f32),
}
impl From<GeometryError> for Error {
    fn from(e: GeometryError) -> Self {
        Self::Geometry(e)
    }
}
impl From<PointError> for Error {
    fn from(e: PointError) -> Self {
        Self::Material(e)
    }
}

pub struct LagrangianWheel {
    state: TreadState,
    scratch: [Trial; 5],
    constant_mu: bool,
}

// Backward Euler except at a sign change. Then use two linear ramps to/from rest;
// their average speeds also drive slip. Never approximate the sweep by the net angle.
#[derive(Clone, Copy)]
struct Leg {
    omega: f32,
    fraction: f32,
}
fn trajectory(old: f32, new: f32) -> [Leg; 2] {
    if old * new < 0. {
        let t = old / (old - new);
        [
            Leg {
                omega: old * 0.5,
                fraction: t,
            },
            Leg {
                omega: new * 0.5,
                fraction: 1. - t,
            },
        ]
    } else {
        [
            Leg {
                omega: new,
                fraction: 1.,
            },
            Leg {
                omega: 0.,
                fraction: 0.,
            },
        ]
    }
}

fn point(lane: &Hot, id: usize) -> PointState {
    PointState {
        u: lane.u[id],
        velocity: lane.velocity[id],
    }
}
fn stored(lane: &Hot, law: &PointLaw) -> f32 {
    lane.active
        .iter()
        .map(|&id| law.energy(point(lane, id)))
        .sum::<f32>()
        * lane.area
}

/// Keep only still-covered springs. Newly entering IDs have zero short-term state;
/// a sector may leave and re-enter within the very same outer step.
fn cover(hot: &mut Hot, window: &Window, ring: Ring, law: &PointLaw, out: &mut Step) {
    for &id in &hot.active {
        if !window.contains(id, ring) {
            out.release_j += law.energy(point(hot, id)) * hot.area;
            hot.u[id] = Vec2::ZERO;
            hot.velocity[id] = Vec2::ZERO;
        }
    }
    hot.active.clear();
    hot.active
        .extend(window.indices.clone().map(|i| ring.id(i)));
}

impl LagrangianWheel {
    pub fn new(tire: &BrushTire, radius: f32, sectors: usize) -> Result<Self, GeometryError> {
        let ring = Ring::new(radius, sectors, tire.contact_half_length_at(1.))?;
        Ok(Self {
            state: TreadState::new(ring),
            scratch: std::array::from_fn(|_| Trial::new(sectors)),
            constant_mu: false,
        })
    }
    /// Development control: change only the local velocity law, never the transport.
    pub fn with_constant_mu(mut self) -> Self {
        self.constant_mu = true;
        self
    }
    pub fn state(&self) -> &TreadState {
        &self.state
    }
    pub fn clear_contact(&mut self) {
        self.state.clear_contact();
    }

    pub(super) fn commit_candidate(&mut self) {
        self.state.commit(&self.scratch);
    }

    pub fn advance(
        &mut self,
        tire: &BrushTire,
        input: &WheelInput,
        omega: f32,
    ) -> Result<Step, Error> {
        let result = self.evaluate(tire, input, omega, omega)?;
        self.commit_candidate();
        Ok(result)
    }

    pub fn evaluate(
        &mut self,
        tire: &BrushTire,
        input: &WheelInput,
        old_omega: f32,
        omega: f32,
    ) -> Result<Step, Error> {
        self.evaluate_refined(tire, input, old_omega, omega, 1.)
    }

    pub(super) fn evaluate_refined(
        &mut self,
        tire: &BrushTire,
        input: &WheelInput,
        old_omega: f32,
        omega: f32,
        refinement: f32,
    ) -> Result<Step, Error> {
        let dt = input.dt;
        if !dt.is_finite()
            || dt <= 0.
            || !input.fz.is_finite()
            || !input.spin.is_finite()
            || !omega.is_finite()
            || !old_omega.is_finite()
            || !input.camber.is_finite()
        {
            return Err(Error::InvalidInput);
        }
        let legs = trajectory(old_omega, omega);
        let ring = self.state.ring;
        let a = tire.contact_half_length_at(input.fz);
        let mut out = Step {
            delta_angle: legs.iter().map(|leg| leg.omega * (leg.fraction * dt)).sum(),
            ..Default::default()
        };
        for (k, trial) in self.scratch.iter_mut().enumerate() {
            let lane = input.lanes[k];
            let old = &self.state.lanes[k];
            if !lane.load_n.is_finite()
                || !lane.width_m.is_finite()
                || !lane.center_angle.is_finite()
                || !lane.basis.forward.is_finite()
                || !lane.basis.right.is_finite()
                || !lane.surface_thermal.is_finite()
            {
                return Err(Error::InvalidInput);
            }
            let mut law = PointLaw::new(tire, input.fz, lane.surface_thermal, input.camber);
            if self.constant_mu {
                law = law.constant_mu();
            }
            let initial = stored(old, &law);
            out.elastic_change_j -= initial;
            trial.begin(old, lane.basis);
            if lane.load_n <= 1. || lane.width_m <= 0. || input.fz <= 1. {
                out.release_j += initial;
                trial.hot.clear();
                continue;
            }
            let area = ring.spacing * lane.width_m;
            if trial.hot.area > 0. && trial.hot.area != area {
                // Changing the effective tread width unloads or adds material at fixed strain.
                let difference = initial * (area / trial.hot.area - 1.);
                out.release_j += (-difference).max(0.);
                out.work_j += difference.max(0.);
            }
            trial.hot.area = area;
            let center = if old.active.is_empty() {
                lane.center_angle
            } else {
                old.center_angle
            };
            let shift = if lane.center_angle == center {
                0.
            } else {
                (lane.center_angle - center + PI).rem_euclid(TAU) - PI
            };
            let mut phase = input.spin + center;
            let mut impulse = Vec2::ZERO;
            let mut angular = 0.;
            let mut sliding = 0.;
            let mut normal = 0.;
            for leg in legs {
                if leg.fraction <= 0. {
                    continue;
                }
                let duration = leg.fraction * dt;
                let delta = leg.omega * duration + shift * leg.fraction;
                // Resolve entry/exit events exactly, and bound pressure/strain changes between them.
                let fraction = (0.0005 / duration / refinement)
                    .min(0.08 * a / (delta.abs() * ring.radius))
                    .min(1.);
                for (start, end) in ring.sweep(phase, delta, a, fraction)? {
                    let h = duration * (end - start);
                    let window = ring.window(phase + delta * ((start + end) * 0.5), a)?;
                    cover(&mut trial.hot, &window, ring, &law, &mut out);
                    let scale = lane.load_n / window.sum;
                    let mut normal_sum = 0.;
                    let mut sliding_sum = 0.;
                    for i in window.indices.clone() {
                        let id = ring.id(i);
                        let x = window.x(i, ring);
                        let load = window.weight(i) * scale;
                        let g = Vec2::new(
                            leg.omega * ring.radius - lane.v_long,
                            -lane.v_lat - lane.yaw_rate * x,
                        );
                        let state = point(&trial.hot, id);
                        let step = law.step(state, g * h, h, load / area)?;
                        trial.hot.u[id] = step.state.u;
                        trial.hot.velocity[id] = step.state.velocity;
                        trial.record(id, h, step.slip_m, step.heat * area);
                        // Midpoint stress is exact on an elastic segment. At a pressure
                        // drop the old stress may be inadmissible; use the returned stress.
                        let mut stress = step.stress;
                        if step.slip_m == 0.
                            && step.release == 0.
                            && law.mu.min_element() > 0.
                            && load > 0.
                        {
                            let start = stress - law.k * (g * h);
                            if (start / (law.mu * (load / area))).length_squared() <= 1. {
                                stress = (start + stress) * 0.5;
                            }
                        }
                        let j = stress * (area * h);
                        impulse += j;
                        angular += x * j.y;
                        normal_sum += load;
                        if step.slip_m > 0. {
                            sliding_sum += load;
                        }
                        out.heat_j += step.heat * area;
                        out.release_j += step.release * area;
                        out.work_j += step.work * area;
                        out.bias_work_j += step.bias_work * area;
                        out.iterations += step.iterations;
                        out.jumps += step.jumps;
                    }
                    normal += normal_sum * h;
                    sliding += sliding_sum * h;
                }
                phase += delta;
            }
            let final_window = ring.window(input.spin + out.delta_angle + lane.center_angle, a)?;
            cover(&mut trial.hot, &final_window, ring, &law, &mut out);
            trial.hot.center_angle = lane.center_angle;
            out.swept += trial.touched.len();
            out.elastic_change_j += stored(&trial.hot, &law);
            let ratio = (sliding / normal.max(1e-12)).clamp(0., 1.);
            let force = impulse / dt;
            let capacity = tire.mu_for_load(input.fz) * lane.surface_thermal * lane.load_n;
            let phi = (force.length() / capacity.max(1e-6)).min(1.) + ratio;
            out.lanes[k] = TireForce {
                fx: force.x,
                fy: force.y,
                mz: angular / dt,
                slide_ratio: ratio,
                phi,
                trail_m: if force.y.abs() > 1e-3 {
                    -angular / impulse.y
                } else {
                    0.
                },
            };
            out.force.fx += force.x;
            out.force.fy += force.y;
            out.force.mz += angular / dt;
            out.normal_impulse += normal;
            out.force.slide_ratio += sliding;
            out.force.phi += phi * normal;
        }
        if out.normal_impulse > 0. {
            out.force.slide_ratio = (out.force.slide_ratio / out.normal_impulse).clamp(0., 1.);
            out.force.phi /= out.normal_impulse;
        }
        if out.force.fy.abs() > 1e-3 {
            out.force.trail_m = -out.force.mz / out.force.fy;
        }
        if !out.force.fx.is_finite()
            || !out.force.fy.is_finite()
            || !out.force.mz.is_finite()
            || !out.heat_j.is_finite()
            || out.heat_j < 0.
        {
            return Err(Error::InvalidInput);
        }
        Ok(out)
    }
}
