//! Vehicle adapter for the full-ring SLS tread solver.
use super::*;
use crate::sim::tire::{
    lagrangian::{Error, LagrangianWheel, LaneInput, WheelInput},
    rotation::{Rotation, Solution},
    tread::{Basis, STANDARD, TreadState},
};

pub(super) struct MaterialWheel {
    solver: LagrangianWheel,
    last: Solution,
}

impl Vehicle {
    pub(super) fn material_wheels(
        brush: &BrushTire,
        spec: &VehicleSpec,
    ) -> Box<[MaterialWheel; 4]> {
        Box::new(std::array::from_fn(|i| {
            let radius = spec.wheel_radius(i);
            // A pack may pair a narrow front profile with much larger rear
            // wheels. Require spacing strictly below the shortest half patch.
            let needed = std::f32::consts::TAU * radius / brush.contact_half_length_at(1.);
            let sectors = STANDARD.max(needed.ceil() as usize + 1);
            MaterialWheel {
                solver: LagrangianWheel::new(brush, radius, sectors)
                    .expect("invalid tread geometry"),
                last: Solution::default(),
            }
        }))
    }
    /// History survives `place`, contact does not. None only for invalid wheel indices.
    pub fn tread(&self, wheel: usize) -> Option<&TreadState> {
        self.material.get(wheel).map(|m| m.solver.state())
    }
    pub fn tread_solution(&self, wheel: usize) -> Option<&Solution> {
        self.material.get(wheel).map(|m| &m.last)
    }
}

pub(super) struct Frame<'a> {
    pub brush: &'a BrushTire,
    pub patch: &'a DiscPatch,
    pub center: Vec3,
    pub axis: Vec3,
    pub wheel_dir: Vec3,
    pub body_velocity: Vec3,
    pub body_position: Vec3,
    pub angular_velocity: Vec3,
    pub width: f32,
    pub thermal: f32,
    pub camber: f32,
    pub rolling: f32,
    pub dt: f32,
    pub drive: f32,
    pub brake: f32,
    pub handbrake: f32,
    pub inertia: f32,
}

pub(super) struct Forces {
    pub ground: Vec3,
    pub moment: Vec3,
    pub brake_power: f32,
    pub tire_power: f32,
    pub angle: f32,
}

impl MaterialWheel {
    pub(super) fn reset(&mut self) {
        self.solver.clear_contact();
        self.last = Solution::default();
    }

    pub(super) fn airborne(&mut self, brush: &BrushTire, w: &WheelState, dt: f32) -> Forces {
        // Unload once through the same energy ledger. No candidate torque solve in air.
        let input = WheelInput {
            lanes: [LaneInput::default(); 5],
            fz: 0.,
            spin: w.spin,
            camber: 0.,
            dt,
        };
        let step = self
            .solver
            .advance(brush, &input, w.spin_vel)
            .expect("invalid airborne tread input");
        self.last = Solution {
            omega: w.spin_vel,
            step,
            ..Default::default()
        };
        Forces {
            ground: Vec3::ZERO,
            moment: Vec3::ZERO,
            brake_power: 0.,
            tire_power: step.heat_j / dt,
            angle: step.delta_angle,
        }
    }

    pub(super) fn apply(&mut self, w: &mut WheelState, f: Frame<'_>) -> Result<Forces, Error> {
        let velocity = |p: Vec3| f.body_velocity + f.angular_velocity.cross(p - f.body_position);
        let basis = |n: Vec3| {
            let right = n.cross(f.wheel_dir).normalize_or(f.axis);
            Basis {
                forward: right.cross(n).normalize_or(f.wheel_dir),
                right,
            }
        };
        let Basis { forward, right } = basis(w.normal);
        let down = f.axis.cross(f.wheel_dir);
        let lanes = std::array::from_fn(|k| {
            let s = w.slices[k];
            if s.load_n <= 1. || s.feature == ContactFeature::EndCap {
                return LaneInput::default();
            }
            let b = basis(s.normal);
            let v = velocity(s.point);
            let radial = s.point - f.center;
            LaneInput {
                load_n: s.load_n,
                width_m: f.width * f.patch.lane_weight(k),
                v_long: v.dot(b.forward),
                v_lat: v.dot(b.right),
                yaw_rate: f.angular_velocity.dot(s.normal),
                surface_thermal: s.surface_scale * f.thermal,
                center_angle: radial.dot(f.wheel_dir).atan2(radial.dot(down)),
                basis: b,
            }
        });
        let input = WheelInput {
            lanes,
            fz: w.load_n,
            spin: w.spin,
            camber: f.camber,
            dt: f.dt,
        };
        let rotation = Rotation {
            omega: w.spin_vel,
            torque: f.drive,
            brake_capacity: f.brake + f.handbrake,
            inertia: f.inertia,
            forward,
        };
        let solved = self.solver.solve(f.brush, &input, rotation)?;
        self.last = solved;
        let step = solved.step;
        let mut ground = Vec3::ZERO;
        let mut moment = Vec3::ZERO;
        let mut applied = Vec3::ZERO;
        let mut unprojected = Vec3::ZERO;
        w.turn_mz_nm = 0.;
        for (k, s) in w.slices.iter().enumerate() {
            if s.load_n <= 0. {
                continue;
            }
            let (tangent, raw) = input.tangent(&step, k);
            let force = s.normal * s.load_n + tangent;
            let arm = s.point - f.center;
            let mz = step.lanes[k].mz;
            ground += force;
            moment += arm.cross(force) + s.normal * mz;
            applied += tangent;
            unprojected += raw;
            w.turn_mz_nm += arm.cross(tangent).dot(s.normal) + mz;
        }
        let v = velocity(w.point);
        let vx = v.dot(forward);
        let vy = v.dot(right);
        let sx = solved.omega * self.solver.state().ring.radius - vx;
        w.slip_angle = vy.atan2(vx.abs());
        w.slip_ratio = (sx / vx.abs().max(2.)).clamp(-1.5, 1.5);
        w.slide_speed = sx.hypot(vy);
        w.spin_vel = solved.omega;
        w.phi = step.force.phi;
        w.applied_normal_n = ground.dot(w.normal);
        w.tire_mz_nm = moment.dot(w.normal);
        w.slice_force_error_n = applied - unprojected;
        let roll = -ROLLING_RESISTANCE * (1. + f.rolling * 6.) * w.load_n * (vx / 0.1).tanh();
        w.force_long_n = applied.dot(forward) + roll;
        w.force_lat_n = applied.dot(right);
        Ok(Forces {
            ground: ground + forward * roll,
            moment: moment + (w.point - f.center).cross(forward * roll),
            brake_power: solved.brake_nm.abs().min(f.brake) * step.angular_travel / f.dt,
            tire_power: step.heat_j / f.dt,
            angle: step.delta_angle,
        })
    }
}
