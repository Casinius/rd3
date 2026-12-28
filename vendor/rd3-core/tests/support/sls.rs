//! Prescribed-speed SLS wheel. A single full-width lane represents uniform ground.
use rd3_core::sim::{
    BrushTire, TireForce,
    tire::lagrangian::{LagrangianWheel, LaneInput, WheelInput},
};

pub struct Rig<'a> {
    tire: &'a BrushTire,
    pub wheel: LagrangianWheel,
    input: WheelInput,
    omega: f32,
}

impl<'a> Rig<'a> {
    pub fn new(tire: &'a BrushTire, fz: f32, camber: f32, sectors: usize) -> Self {
        let mut lanes = [LaneInput::default(); 5];
        lanes[0] = LaneInput {
            load_n: fz,
            width_m: tire.profile.width_m,
            ..Default::default()
        };
        Self {
            tire,
            wheel: LagrangianWheel::new(tire, tire.profile.radius_m, sectors).unwrap(),
            input: WheelInput {
                lanes,
                fz,
                camber,
                spin: 0.,
                dt: 0.001,
            },
            omega: 0.,
        }
    }

    pub fn drive(&mut self, vx: f32, vy: f32, surface_speed: f32) {
        self.omega = surface_speed / self.tire.profile.radius_m;
        // In pure rolling use the same rounded ωR as the integrator.
        self.input.lanes[0].v_long = if vx == surface_speed {
            self.omega * self.tire.profile.radius_m
        } else {
            vx
        };
        self.input.lanes[0].v_lat = vy;
    }

    pub fn step(&mut self, dt: f32) -> TireForce {
        self.input.dt = dt;
        let s = self
            .wheel
            .advance(self.tire, &self.input, self.omega)
            .unwrap();
        self.input.spin = (self.input.spin + s.delta_angle).rem_euclid(std::f32::consts::TAU);
        assert!((s.normal_impulse / (dt * self.input.fz) - 1.).abs() <= 1e-5);
        assert!(s.friction_heat_j >= 0. && s.visco_heat_j >= 0.);
        assert!((s.heat_j - s.friction_heat_j - s.visco_heat_j).abs() <= 1e-6 * s.heat_j.max(1.));
        assert!(s.force.fx.is_finite() && s.force.fy.is_finite() && s.force.mz.is_finite());
        s.force
    }

    pub fn mean(&mut self, dt: f32, steps: usize) -> TireForce {
        let mut f = TireForce::default();
        for _ in 0..steps {
            let sample = self.step(dt);
            f.fx += sample.fx;
            f.fy += sample.fy;
            f.mz += sample.mz;
            f.phi += sample.phi;
            f.slide_ratio += sample.slide_ratio;
        }
        let n = steps as f32;
        f.fx /= n;
        f.fy /= n;
        f.mz /= n;
        f.phi /= n;
        f.slide_ratio /= n;
        if f.fy.abs() > 1e-3 {
            f.trail_m = -f.mz / f.fy;
        }
        f
    }

    // Average over a whole revolution, not a single arbitrary sector phase.
    pub fn rolling(&mut self, hz: f32) -> TireForce {
        assert!(self.omega.is_finite() && self.omega != 0.);
        let period = std::f32::consts::TAU / self.omega.abs();
        // Keep successive samples off the same sector phase (96/192 IDs).
        let mut n = (period * hz).ceil() as usize;
        while n % 2 == 0 || n % 3 == 0 {
            n += 1;
        }
        let dt = period / n as f32;
        self.mean(dt, 2 * n);
        self.mean(dt, n)
    }
}

/// Match the front axle area and sector spacing, not the nominal profile dimensions.
#[allow(dead_code)]
pub fn front_wheel(v: &rd3_core::sim::Vehicle, fz: f32, vx: f32, vy: f32) -> TireForce {
    let mut tire = *v.brush();
    tire.profile.width_m = v.params().wheel_width(0);
    tire.profile.radius_m = v.params().wheel_radius(0);
    steady(&tire, fz, vx, vy, vx, 0.)
}

pub fn steady(tire: &BrushTire, fz: f32, vx: f32, vy: f32, speed: f32, camber: f32) -> TireForce {
    let mut rig = Rig::new(tire, fz, camber, 96);
    rig.drive(vx, vy, speed);
    rig.rolling(1000.)
}
