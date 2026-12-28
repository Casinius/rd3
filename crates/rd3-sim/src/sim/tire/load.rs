//! 名义轮胎载荷工具。
//!
//! 历史：这里曾有一个简化的 Pacejka「魔术公式」`TireModel`（B/C/D 形状参数），
//! 但车辆 `step()` 已完全改用 [`crate::sim::tire::BrushTire`]，`TireModel` 只被
//! 用来取 `nominal_load_n`。为减少死代码，只保留这个名义载荷的推导。

use crate::sim::vehicle::VehicleSpec;

/// 名义单轮载荷（N）：整车质量 × g / 4，作为载荷敏感的参考点。
pub fn nominal_load_n(car: &VehicleSpec) -> f32 {
    (car.mass_kg * 9.81 / 4.0).max(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn nominal_is_quarter_mass_times_g() {
        let p = crate::sim::minimal_test_spec_from_layout("Rear");
        let n = nominal_load_n(&p);
        assert!(n.is_finite() && n > 1.0);
        assert!((n - p.mass_kg * 9.81 / 4.0).abs() < 1e-3);
    }
}
