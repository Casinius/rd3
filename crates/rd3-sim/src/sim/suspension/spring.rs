//! Elastic elements in spring/damper coordinates. `x` is signed compression
//! from the spring's zero-deflection reference (positive towards bump) and
//! `force_n` returns the elastic force at that deflection (not a delta from
//! static preload). The data layer calibrates the static deflection / preload
//! so the wheel-level force at `static_sag_m` supports the static corner load.
//! `speed_mps` is the **damper-coordinate** velocity (`mr * wheel_v`), used by
//! friction/damping terms; the wheel-end force conversion multiplies by the
//! same instantaneous motion ratio.
use std::fmt::Debug;

pub trait Spring: Debug + Send + Sync {
    fn force_n(&self, x_m: f32, speed_mps: f32) -> f32;
}

#[derive(Debug)]
pub struct Linear {
    pub rate: f32,
}
impl Spring for Linear {
    fn force_n(&self, x: f32, _: f32) -> f32 {
        self.rate * x
    }
}

#[derive(Debug)]
pub struct Progressive {
    pub rate: f32,
    pub quadratic: f32,
}
impl Spring for Progressive {
    fn force_n(&self, x: f32, _: f32) -> f32 {
        self.rate * x + self.quadratic * x.max(0.0).powi(2)
    }
}

#[derive(Debug)]
pub struct DualRate {
    pub initial: f32,
    pub final_rate: f32,
    pub transition_m: f32,
}
impl Spring for DualRate {
    fn force_n(&self, x: f32, _: f32) -> f32 {
        let extra = (x - self.transition_m).max(0.0) - (-self.transition_m).max(0.0);
        self.initial * x + (self.final_rate - self.initial) * extra
    }
}

/// Helper in series until coil bind. Negative bind_m means bound at rest.
#[derive(Debug)]
pub struct Helper {
    pub main: f32,
    pub helper: f32,
    pub bind_m: f32,
}
impl Spring for Helper {
    fn force_n(&self, x: f32, v: f32) -> f32 {
        DualRate {
            initial: self.main * self.helper / (self.main + self.helper),
            final_rate: self.main,
            transition_m: self.bind_m,
        }
        .force_n(x, v)
    }
}

#[derive(Debug)]
pub struct TorsionBar {
    pub nm_per_rad: f32,
    pub arm_m: f32,
}
impl Spring for TorsionBar {
    fn force_n(&self, x: f32, _: f32) -> f32 {
        let sin = (x / self.arm_m).clamp(-0.95, 0.95);
        self.nm_per_rad * sin.asin() / (self.arm_m * (1.0 - sin * sin).sqrt())
    }
}

#[derive(Debug)]
pub struct Leaf {
    pub rate: f32,
    pub friction_n: f32,
}
impl Spring for Leaf {
    fn force_n(&self, x: f32, v: f32) -> f32 {
        self.rate * x + self.friction_n * (v / 0.04).tanh()
    }
}

/// Polytropic gas column, constant piston area. Absolute pressure times area in N.
#[derive(Debug)]
pub struct Air {
    pub pressure_force_n: f32,
    pub height_m: f32,
    pub exponent: f32,
}
impl Spring for Air {
    fn force_n(&self, x: f32, _: f32) -> f32 {
        self.pressure_force_n * ((1.0 - x / self.height_m).max(0.1).powf(-self.exponent) - 1.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rates_and_continuity() {
        let linear = Linear { rate: 1000.0 };
        let progressive = Progressive {
            rate: 1000.0,
            quadratic: 5000.0,
        };
        let dual = DualRate {
            initial: 1000.0,
            final_rate: 2000.0,
            transition_m: 0.01,
        };
        let helper = Helper {
            main: 2000.0,
            helper: 2000.0,
            bind_m: -0.01,
        };
        let bar = TorsionBar {
            nm_per_rad: 10.0,
            arm_m: 0.1,
        };
        let leaf = Leaf {
            rate: 1000.0,
            friction_n: 10.0,
        };
        let air = Air {
            pressure_force_n: 100.0,
            height_m: 0.1,
            exponent: 1.3,
        };
        for s in [
            &linear as &dyn Spring,
            &progressive,
            &dual,
            &helper,
            &bar,
            &leaf,
            &air,
        ] {
            assert_eq!(s.force_n(0.0, 0.0), 0.0);
            assert!(s.force_n(-0.02, 0.0) < 0.0 && s.force_n(0.02, 0.0) > 0.0);
        }
        assert_eq!(dual.force_n(0.02, 0.0), 30.0);
        assert_eq!(helper.force_n(-0.02, 0.0), -30.0);
        assert!(progressive.force_n(0.02, 0.0) > linear.force_n(0.02, 0.0));
        assert!(leaf.force_n(0.02, 0.1) > leaf.force_n(0.02, -0.1));
        assert!(air.force_n(0.02, 0.0) > -air.force_n(-0.02, 0.0));
    }
}
