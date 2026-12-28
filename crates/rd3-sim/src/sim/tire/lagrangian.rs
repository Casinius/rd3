//! Whole-wheel material transport. A probe overwrites sparse scratch only. `advance` and
//! the implicit wheel solve commit exactly the candidate that produced the impulse.
use super::{
    BrushTire, TireForce, point,
    sls::PointError,
    tread::{Basis, GeometryError, Ring, TreadState, Trial},
};
use glam::{DVec2, Vec2};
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
    /// Normal impulse in N s before summing lanes (pressure normalization diagnostic).
    pub lane_normal_impulse: [f32; 5],
    pub heat_j: f32,
    pub friction_heat_j: f32,
    pub visco_heat_j: f32,
    pub numerical_j: f32,
    pub abs_numerical_j: f32,
    pub abs_work_j: f32,
    /// Signed change at fixed strain when the represented area changes.
    pub geometry_j: f32,
    /// Energy change due to rotation of anisotropic state between bases.
    pub basis_j: f32,
    pub release_j: f32,
    pub work_j: f32,
    pub bias_work_j: f32,
    pub elastic_change_j: f32,
    pub delta_angle: f32,
    /// Integral of |omega| dt for brake work, including both sides of a reversal.
    pub angular_travel: f32,
    pub iterations: u32,
    pub subdivisions: u32,
    pub swept: usize,
    /// Unwrapped final bounds identify both entries and exits on monotone sweeps.
    pub(super) edges: [(i32, i32); 5],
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

pub(super) const REFINEMENTS: [u32; 7] = [1, 2, 4, 8, 16, 32, 64];

pub struct LagrangianWheel {
    state: TreadState,
    scratch: [Trial; 5],
}

#[derive(Clone, Copy, Default)]
struct Leg {
    start: f32,
    end: f32,
    fraction: f32,
}
impl Leg {
    fn mean(self) -> f32 {
        0.5 * (self.start + self.end)
    }
    // Segment at zero wheel speed, and again if a moving patch center introduces
    // a different turning point in material coordinates.
    fn split(self, offset: f32) -> [Self; 2] {
        let a = self.start + offset;
        let b = self.end + offset;
        if a * b >= 0. {
            return [self, Self::default()];
        }
        let t = a / (a - b);
        [
            Self {
                end: -offset,
                fraction: self.fraction * t,
                ..self
            },
            Self {
                start: -offset,
                fraction: self.fraction * (1. - t),
                ..self
            },
        ]
    }
    // Invert the quadratic swept distance on a monotone linear speed ramp.
    fn time(self, s: f32, offset: f32) -> f32 {
        if self.start == self.end || s == 0. || s == 1. {
            return s;
        }
        let a = (self.start + offset).abs();
        let b = (self.end + offset).abs();
        s * (a + b) / (a + ((1. - s) * a * a + s * b * b).sqrt())
    }
}
fn trajectory(old: f32, new: f32) -> [Leg; 2] {
    // Backward Euler away from a stop. Extend the stopping ramp continuously
    // onto same-sign candidates until its start and end speeds coincide at old/2.
    let start = if old * new < 0. {
        old
    } else if new.abs() < 0.5 * old.abs() {
        old - new
    } else {
        new
    };
    Leg {
        start,
        end: new,
        fraction: 1.,
    }
    .split(0.)
}

// Accumulate the small signed quantities in f64 even though the vehicle API is f32.
#[derive(Default)]
struct Ledger {
    work: f64,
    abs_work: f64,
    bias: f64,
    release: f64,
    friction: f64,
    visco: f64,
    numerical: f64,
    abs_numerical: f64,
    geometry: f64,
    basis: f64,
    stored_change: f64,
}
impl Ledger {
    fn finish_lane(&mut self, trial: &Trial, change: f64) {
        self.stored_change += change;
        self.release += trial.release;
        self.visco += trial.heat;
        self.geometry += trial.geometry;
        self.basis += trial.basis_work;
    }
    fn write(self, out: &mut Step) {
        out.work_j = self.work as f32;
        out.abs_work_j = self.abs_work as f32;
        out.bias_work_j = self.bias as f32;
        out.release_j = self.release as f32;
        out.friction_heat_j = self.friction as f32;
        out.visco_heat_j = self.visco as f32;
        out.heat_j = out.friction_heat_j + out.visco_heat_j;
        out.elastic_change_j = self.stored_change as f32;
        out.geometry_j = self.geometry as f32;
        out.basis_j = self.basis as f32;
        out.numerical_j = self.numerical as f32;
        out.abs_numerical_j = self.abs_numerical as f32;
    }
}

impl Clone for LagrangianWheel {
    fn clone(&self) -> Self {
        let n = self.state.ring.sectors;
        let mut state = self.state.clone();
        for lane in &mut state.lanes {
            lane.active.reserve(n - lane.active.len());
        }
        Self {
            state,
            scratch: std::array::from_fn(|_| Trial::new(n)),
        }
    }
}

impl LagrangianWheel {
    pub fn new(tire: &BrushTire, radius: f32, sectors: usize) -> Result<Self, GeometryError> {
        let ring = Ring::new(radius, sectors, tire.contact_half_length_at(1.))?;
        Ok(Self {
            state: TreadState::new(ring, tire.material),
            scratch: std::array::from_fn(|_| Trial::new(sectors)),
        })
    }
    pub fn state(&self) -> &TreadState {
        &self.state
    }
    pub fn clear_contact(&mut self) -> f64 {
        self.state.clear_contact()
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
        let mut result = Err(Error::Material(PointError::NoConvergence));
        for factor in REFINEMENTS {
            result = self.evaluate_refined(tire, input, old_omega, omega, factor as f32, None);
            if !matches!(result, Err(Error::Material(PointError::NoConvergence))) {
                break;
            }
        }
        result
    }

    pub(super) fn evaluate_refined(
        &mut self,
        tire: &BrushTire,
        input: &WheelInput,
        old_omega: f32,
        omega: f32,
        refinement: f32,
        mut tangent: Option<&mut [Vec2; 5]>,
    ) -> Result<Step, Error> {
        let dt = input.dt;
        let m = self.state.material;
        if m != tire.material
            || !dt.is_finite()
            || dt <= 0.
            || !input.fz.is_finite()
            || !input.spin.is_finite()
            || !omega.is_finite()
            || !old_omega.is_finite()
            || !input.camber.is_finite()
        {
            return Err(Error::InvalidInput);
        }
        let mut ledger = Ledger::default();
        let legs = trajectory(old_omega, omega);
        let ring = self.state.ring;
        let a = tire.contact_half_length_at(input.fz);
        let mut out = Step {
            delta_angle: legs
                .iter()
                .map(|leg| leg.mean() * (leg.fraction * dt))
                .sum(),
            angular_travel: legs
                .iter()
                .map(|leg| leg.mean().abs() * (leg.fraction * dt))
                .sum(),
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
                || lane.surface_thermal < 0.
                || !lane.v_long.is_finite()
                || !lane.v_lat.is_finite()
                || !lane.yaw_rate.is_finite()
            {
                return Err(Error::InvalidInput);
            }
            let initial = old.energy(m);
            let end_time = old.time + dt as f64;
            if lane.load_n <= 1. || lane.width_m <= 0. || input.fz <= 1. {
                trial.begin(old, old.basis, old.area, m);
                trial.cover(old, None, ring, m, old.time);
                trial.settle(end_time, m);
                ledger.finish_lane(trial, trial.hot.energy(m) - initial);
                out.swept += trial.touched.len();
                continue;
            }
            let (mu, bias) = tire.interface(input.fz, lane.surface_thermal, input.camber);
            let area = ring.spacing as f64 * lane.width_m as f64;
            trial.begin(old, lane.basis, area, m);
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
            let mut leg_start = old.time;
            let mut impulse = DVec2::ZERO;
            let mut angular = 0.;
            let mut sliding = 0.;
            let mut normal = 0f64;
            let offset = shift / dt;
            let mut force_rate = DVec2::ZERO;
            // Predict only at the constant-speed base probe. A turning point,
            // degenerate interface or a possible second visit needs differences.
            let mut smooth = tangent.is_some()
                && old_omega == omega
                && mu.min_element() > 0.
                && ((omega + offset) * dt).abs() + 2. * a / ring.radius < TAU;
            let mut initialized = 0;
            for leg in legs.into_iter().flat_map(|l| l.split(offset)) {
                if leg.fraction <= 0. {
                    continue;
                }
                let duration = leg.fraction * dt;
                let delta = (leg.mean() + offset) * duration;
                // Resolve entry/exit events exactly, and bound pressure/strain changes between them.
                let max_time = (0.0005 / duration / refinement).min(1.);
                let fraction = (if leg.start == leg.end {
                    max_time
                } else {
                    (max_time * max_time).min(0.125)
                })
                .min(0.08 * a / (delta.abs() * ring.radius))
                .min(1.);
                let mut d_start = 0.;
                for (start, end) in ring.sweep(phase, delta, a, fraction)? {
                    let t0 = leg.time(start, offset);
                    let t1 = leg.time(end, offset);
                    let h = duration * (t1 - t0);
                    if h <= 0. {
                        continue;
                    }
                    let omega = leg.start + (leg.end - leg.start) * (0.5 * (t0 + t1));
                    let window = ring.window(phase + delta * ((start + end) * 0.5), a)?;
                    let event =
                        (leg_start + duration as f64 * t0 as f64).clamp(trial.hot.time, end_time);
                    trial.cover(old, Some(&window), ring, m, event);
                    let prepared = m.prepare(h as f64)?;
                    let scale = lane.load_n / window.sum;
                    let (dh, displacement, normalization) = if smooth {
                        // The moving edges and the distance cap are at fixed
                        // distances. The time cap instead follows the last edge.
                        let speed = (omega + offset) as f64;
                        let d_end = if end == 1. {
                            0.
                        } else if end == start + fraction && fraction == max_time {
                            d_start
                        } else {
                            -(end as f64) / speed
                        };
                        let duration = duration as f64;
                        let ds = ring.radius as f64
                            * duration
                            * 0.5
                            * ((start + end) as f64 + speed * (d_start + d_end));
                        let sum_rate = window
                            .indices
                            .clone()
                            .map(|i| window.gradient(i, ring))
                            .sum::<f64>();
                        // Previously free IDs carry an entry-time derivative;
                        // initial contacts come from the same committed state.
                        for &id in &trial.touched[initialized..] {
                            let mut rate = trial.hot.point(id);
                            let scale = -duration * d_start / m.free_tau();
                            rate.u *= scale;
                            rate.q *= scale;
                            trial.rates[id] = rate;
                        }
                        initialized = trial.touched.len();
                        let dh = duration * (d_end - d_start);
                        d_start = d_end;
                        (dh, ds, ds * sum_rate / window.sum as f64)
                    } else {
                        (0., 0., 0.)
                    };
                    let mut normal_sum = 0.;
                    let mut sliding_sum = 0.;
                    for i in window.indices.clone() {
                        let id = ring.id(i);
                        let x = window.x(i, ring);
                        let load = window.weight(i) * scale;
                        let g = Vec2::new(
                            omega * ring.radius - lane.v_long,
                            -lane.v_lat - lane.yaw_rate * x,
                        );
                        let state = trial.hot.point(id);
                        let pressure = load as f64 / area;
                        smooth &= pressure > 0.;
                        let mut rate = smooth.then(|| point::Sensitivity {
                            state: trial.rates[id],
                            log_h: dh / prepared.h,
                            log_p: displacement * window.gradient(i, ring)
                                / window.weight(i) as f64
                                - normalization,
                            velocity: DVec2::new(
                                ring.radius as f64,
                                lane.yaw_rate as f64 * displacement,
                            ),
                            impulse: DVec2::ZERO,
                        });
                        let step = point::with_rate(
                            prepared,
                            state,
                            g.as_dvec2() * prepared.h,
                            mu * pressure,
                            bias * pressure,
                            rate.as_mut(),
                        )?;
                        if let Some(rate) = rate {
                            trial.rates[id] = rate.state;
                            force_rate += rate.impulse * area;
                        }
                        trial.hot.set(id, step.state);
                        trial.record(
                            id,
                            h,
                            step.slip_m as f32,
                            ((step.friction_heat + step.visco_heat) * area) as f32,
                        );
                        let j = step.stress_impulse * area;
                        impulse += j;
                        angular += x as f64 * j.y;
                        normal_sum += load;
                        if step.slip_m > 0. {
                            sliding_sum += load;
                        }
                        ledger.friction += step.friction_heat * area;
                        ledger.visco += step.visco_heat * area;
                        ledger.release += step.release * area;
                        ledger.work += step.work * area;
                        ledger.abs_work += step.abs_work * area;
                        ledger.bias += step.bias_work * area;
                        ledger.numerical += step.numerical * area;
                        ledger.abs_numerical += step.abs_numerical * area;
                        out.iterations += step.iterations;
                        out.subdivisions += step.subdivisions;
                    }
                    normal += normal_sum as f64 * h as f64;
                    sliding += sliding_sum as f64 * h as f64;
                }
                leg_start += duration as f64;
                phase += delta;
            }
            let final_window = ring.window(input.spin + out.delta_angle + lane.center_angle, a)?;
            out.edges[k] = (final_window.indices.start, final_window.indices.end);
            trial.cover(old, Some(&final_window), ring, m, end_time);
            trial.hot.center_angle = lane.center_angle;
            out.swept += trial.touched.len();
            ledger.finish_lane(trial, trial.hot.energy(m) - initial);
            let ratio = (sliding / normal.max(1e-12)).clamp(0., 1.) as f32;
            let normal = normal as f32;
            let sliding = sliding as f32;
            if let Some(rates) = tangent.as_deref_mut() {
                rates[k] = if smooth {
                    (force_rate / dt as f64).as_vec2()
                } else {
                    Vec2::NAN
                };
            }
            let force = (impulse / dt as f64).as_vec2();
            let angular = angular as f32;
            let capacity = tire.mu_for_load(input.fz) * lane.surface_thermal * lane.load_n;
            let phi = (force.length() / capacity.max(1e-6)).min(1.) + ratio;
            out.lanes[k] = TireForce {
                fx: force.x,
                fy: force.y,
                mz: angular / dt,
                slide_ratio: ratio,
                phi,
                trail_m: if force.y.abs() > 1e-3 {
                    -angular / impulse.y as f32
                } else {
                    0.
                },
            };
            out.force.fx += force.x;
            out.force.fy += force.y;
            out.force.mz += angular / dt;
            out.lane_normal_impulse[k] = normal;
            out.normal_impulse += normal;
            out.force.slide_ratio += sliding;
            out.force.phi += phi * normal;
        }
        ledger.write(&mut out);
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
