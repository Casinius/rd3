//! 发动机扭矩曲线合成（均值发动机模型）。
//!
//! 当车辆既没有 `vehicles.toml::torque_shape`、也没有资产 `engine-curves.json`
//! 的实测形状时，用发动机的基本规格生成一条合理的归一化 WOT 扭矩形状。
//! 这是**形状模板**，不是特定发动机的精确标定：
//!
//! ```text
//! BMEP(n) = IMEP_gross(n) - PMEP(n) - FMEP(n)
//! IMEP_gross(n) ≈ η_i · η_v(n) · p_intake(n) · LHV / (AFR · R · T_in)
//! T_e(n) = BMEP(n) · V_d / (4π)            # 四冲程；二冲程为 /(2π)
//! ```
//!
//! * 充气效率 `η_v(n)` 是随转速的峰形曲线，峰值位置由机型和 `peak_torque_rpm` 决定；
//! * 涡轮的 `p_intake` 用 spool 的 logistic 曲线，机械增压用随转速缓升的增压；
//! * 机械摩擦 `FMEP(n) = a + b·n + c·n²`（n 为 1000 rpm），高转损失上升；
//! * `torque_shape` 始终归一化到峰值 = 1；绝对扭矩用 `peak_torque_nm` 缩放，
//!   没有给峰值扭矩时用 `V_d` 和上面的 BMEP 估算。
//!
//! 仅凭“缸数 + 类型 + 红区转速”不能唯一还原真实曲线：排量、进气方式、增压值、
//! 燃油、配气相位等都会改变形状。这里只保证给出一条物理上自洽、量级合理、
//! 可复现的曲线；有实测曲线时仍以实测数据为最高优先级。

use serde::Deserialize;

/// 默认生成的归一化曲线采样数（与现有 `vehicles.toml` 的 16 点形状一致）。
pub const DEFAULT_TORQUE_SHAPE_SAMPLES: usize = 16;

/// 发动机类型（燃油 + 进气方式）。`Rotary` 是汪克尔转子发动机，`TwoStroke` 是二冲程。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum EngineType {
    PetrolNa,
    PetrolTurbo,
    PetrolSupercharged,
    DieselNa,
    DieselTurbo,
    Rotary,
    TwoStroke,
}

impl Default for EngineType {
    fn default() -> Self {
        Self::PetrolNa
    }
}

impl EngineType {
    fn displacement_l_per_cylinder(self) -> f32 {
        use EngineType::*;
        match self {
            PetrolNa | PetrolTurbo | PetrolSupercharged => 0.5,
            DieselNa | DieselTurbo => 0.6,
            Rotary => 0.65,
            TwoStroke => 0.25,
        }
    }

    fn default_peak_torque_fraction(self) -> f32 {
        use EngineType::*;
        match self {
            PetrolNa => 0.68,
            PetrolTurbo => 0.45,
            PetrolSupercharged => 0.42,
            DieselNa => 0.42,
            DieselTurbo => 0.38,
            Rotary => 0.72,
            TwoStroke => 0.74,
        }
    }

    /// 每转做功次数的分母：四冲程 `4π`，二冲程 `2π`。
    fn torque_cycle_divisor(self) -> f32 {
        use EngineType::*;
        match self {
            TwoStroke => 2.0 * std::f32::consts::PI,
            _ => 4.0 * std::f32::consts::PI,
        }
    }

    fn friction_coeffs(self) -> (f32, f32, f32) {
        // FMEP (bar) = a + b*(rpm/1000) + c*(rpm/1000)^2
        use EngineType::*;
        match self {
            PetrolNa => (0.55, 0.10, 0.018),
            PetrolTurbo => (0.60, 0.10, 0.016),
            PetrolSupercharged => (0.58, 0.10, 0.017),
            DieselNa => (0.70, 0.11, 0.016),
            DieselTurbo => (0.72, 0.11, 0.015),
            Rotary => (0.62, 0.11, 0.016),
            TwoStroke => (0.72, 0.12, 0.015),
        }
    }

    fn pumping_coeffs(self) -> (f32, f32) {
        // WOT 泵气损失 (bar) = base + slope * u，u = rpm / redline
        use EngineType::*;
        match self {
            PetrolNa => (0.12, 0.05),
            PetrolTurbo | PetrolSupercharged => (0.18, 0.08),
            DieselNa | DieselTurbo => (0.15, 0.05),
            Rotary => (0.10, 0.05),
            TwoStroke => (0.03, 0.03),
        }
    }

    /// (峰值充气效率, 低转底值, 峰值转速比, 低转侧宽度, 高转侧宽度)
    fn volumetric_template(self) -> (f32, f32, f32, f32, f32) {
        use EngineType::*;
        match self {
            PetrolNa => (1.00, 0.30, 0.68, 0.52, 0.38),
            PetrolTurbo => (0.95, 0.40, 0.54, 0.48, 0.62),
            PetrolSupercharged => (0.95, 0.40, 0.50, 0.48, 0.62),
            DieselNa => (0.95, 0.35, 0.42, 0.40, 0.25),
            DieselTurbo => (0.95, 0.35, 0.46, 0.45, 0.40),
            Rotary => (0.95, 0.30, 0.72, 0.50, 0.33),
            TwoStroke => (0.88, 0.25, 0.74, 0.45, 0.25),
        }
    }

    /// (最大增压比, 默认 spool 中心转速比, spool 宽度)；自然吸气返回 `None`。
    fn boost_template(self) -> Option<(f32, f32, f32)> {
        use EngineType::*;
        match self {
            PetrolTurbo => Some((0.95, 0.18, 0.075)),
            PetrolSupercharged => Some((0.65, 0.14, 0.17)),
            DieselTurbo => Some((1.10, 0.16, 0.075)),
            _ => None,
        }
    }

    /// `η_i · LHV / (AFR · R · T_in)`，用于把进气压力换算成 IMEP。
    fn combustion_factor(self) -> f32 {
        use EngineType::*;
        let (lhv_j_per_kg, afr, temp_k, eta_i) = match self {
            PetrolNa | PetrolTurbo | PetrolSupercharged => (44.0e6, 14.7, 300.0, 0.40),
            DieselNa | DieselTurbo => (42.7e6, 21.0, 320.0, 0.48),
            Rotary => (44.0e6, 13.5, 300.0, 0.37),
            TwoStroke => (44.0e6, 12.5, 300.0, 0.30),
        };
        eta_i * lhv_j_per_kg / (afr * 287.0 * temp_k)
    }
}

/// 合成扭矩曲线所需的最小发动机规格。
///
/// 绝对扭矩用 `displacement_l`（缺省按缸数 × 每缸排量估计）和
/// `peak_torque_nm`（给了就按它缩放）确定；形状主要由 `engine_type`、
/// `redline_rpm` 以及可选的 `peak_torque_rpm` 决定。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EngineSpec {
    pub cylinders: u8,
    pub engine_type: EngineType,
    /// 排量（升）；`None` 时按缸数和机型估计。
    pub displacement_l: Option<f32>,
    pub idle_rpm: f32,
    pub redline_rpm: f32,
    /// 峰值扭矩转速（rpm）；`None` 时用机型先验。
    pub peak_torque_rpm: Option<f32>,
    /// 峰值扭矩（N·m）；用于绝对扭矩缩放，`None` 时用均值模型估算。
    pub peak_torque_nm: Option<f32>,
}

impl Default for EngineSpec {
    fn default() -> Self {
        Self {
            cylinders: 4,
            engine_type: EngineType::default(),
            displacement_l: None,
            idle_rpm: 800.0,
            redline_rpm: 7000.0,
            peak_torque_rpm: None,
            peak_torque_nm: None,
        }
    }
}

impl EngineSpec {
    /// 只给“缸数 + 类型 + 最高转速”的便捷构造；其他参数取默认/按机型估计。
    pub fn new(cylinders: u8, engine_type: EngineType, redline_rpm: f32) -> Self {
        Self {
            cylinders,
            engine_type,
            redline_rpm,
            ..Default::default()
        }
    }

    pub fn effective_displacement_l(&self) -> f32 {
        let cylinder_est =
            self.cylinders.max(1) as f32 * self.engine_type.displacement_l_per_cylinder();
        let l = self
            .displacement_l
            .filter(|v| v.is_finite() && *v >= 0.05 && *v <= 20.0)
            .unwrap_or(cylinder_est);
        l.clamp(0.05, 20.0)
    }

    pub fn displacement_m3(&self) -> f32 {
        self.effective_displacement_l() * 1e-3
    }

    fn sane_rpm_bounds(&self) -> (f32, f32) {
        let idle = if self.idle_rpm.is_finite() {
            self.idle_rpm.clamp(100.0, 3000.0)
        } else {
            800.0
        };
        let redline = if self.redline_rpm.is_finite() {
            self.redline_rpm.clamp(idle + 500.0, 20000.0)
        } else {
            7000.0f32.max(idle + 500.0)
        };
        (idle, redline)
    }

    fn peak_fraction(&self, redline: f32) -> f32 {
        let default = self.engine_type.default_peak_torque_fraction();
        self.peak_torque_rpm
            .filter(|v| v.is_finite() && *v > 0.0)
            .map(|rpm| (rpm / redline).clamp(0.15, 0.95))
            .unwrap_or(default)
    }

    /// 给定 rpm 的制动平均有效压力 BMEP（Pa）。非有限/异常输入返回 0。
    pub fn bmep_pa(&self, rpm: f32) -> f32 {
        if !rpm.is_finite() {
            return 0.0;
        }
        let (_, redline) = self.sane_rpm_bounds();
        let u = (rpm / redline).clamp(0.0, 1.2);
        let peak_u = self.peak_fraction(redline);
        let engine_type = self.engine_type;
        let (eta_peak, eta_floor, default_v_peak, sigma_lo, sigma_hi) =
            engine_type.volumetric_template();
        // 涡轮/机械增压的充气峰值取默认位置；峰值扭矩转速只移动 spool/峰值约束。
        let v_peak = if engine_type.boost_template().is_some() && self.peak_torque_rpm.is_some() {
            peak_u
        } else if engine_type.boost_template().is_some() {
            default_v_peak
        } else {
            peak_u
        };
        let sigma = if u < v_peak { sigma_lo } else { sigma_hi };
        let gauss = (-0.5 * ((u - v_peak) / sigma).powi(2)).exp();
        let eta_v = eta_floor + (eta_peak - eta_floor) * gauss;

        let intake_ratio = if let Some((max_boost, default_center, default_width)) =
            engine_type.boost_template()
        {
            let center = self
                .peak_torque_rpm
                .filter(|v| v.is_finite() && *v > 0.0)
                .map(|_| (peak_u * 0.58).clamp(0.10, 0.55))
                .unwrap_or(default_center);
            let width = if self.peak_torque_rpm.is_some() {
                (peak_u * 0.20).clamp(0.045, 0.12)
            } else {
                default_width
            };
            let sigmoid = 1.0 / (1.0 + (-(u - center) / width).exp());
            1.0 + max_boost * sigmoid
        } else {
            1.0
        };

        // 标准大气压 101325 Pa；充气效率 × 燃烧能量因子得到平均指示压力。
        let imep_pa = engine_type.combustion_factor() * eta_v * intake_ratio * 101_325.0;
        let n_krpm = (rpm / 1000.0).max(0.0);
        let (fa, fb, fc) = engine_type.friction_coeffs();
        let fmep_pa = (fa + fb * n_krpm + fc * n_krpm * n_krpm).max(0.0) * 1.0e5;
        let (pa, pb) = engine_type.pumping_coeffs();
        let pmep_pa = (pa + pb * u).max(0.0) * 1.0e5;
        (imep_pa - fmep_pa - pmep_pa).max(0.0)
    }

    /// 给定 rpm 的估算制动扭矩（N·m）= BMEP · V_d / 4π（二冲程 / 2π）。
    pub fn torque_nm_at_rpm(&self, rpm: f32) -> f32 {
        self.bmep_pa(rpm) * self.displacement_m3() / self.engine_type.torque_cycle_divisor()
    }
}

/// 绝对扭矩曲线：在 `[idle_rpm, redline_rpm]` 均匀采样。
///
/// 若 `spec.peak_torque_nm` 有效，整条曲线按该峰值缩放；否则使用均值模型的
/// BMEP × 排量估算。返回长度始终等于 `samples`。
pub fn synthesize_torque_curve(spec: &EngineSpec, samples: usize) -> Vec<f32> {
    if samples == 0 {
        return Vec::new();
    }
    let (idle, redline) = spec.sane_rpm_bounds();
    let sample_at = |i: usize| -> f32 {
        let t = if samples <= 1 {
            0.0
        } else {
            i as f32 / (samples - 1) as f32
        };
        let rpm = idle + (redline - idle) * t;
        spec.torque_nm_at_rpm(rpm)
    };
    let mut curve: Vec<f32> = (0..samples).map(sample_at).collect();
    let max = curve.iter().copied().fold(0.0f32, f32::max);
    if max <= 1e-9 {
        return curve;
    }
    if let Some(peak) = spec.peak_torque_nm.filter(|v| v.is_finite() && *v > 0.0) {
        let scale = peak / max;
        for v in &mut curve {
            *v = (*v * scale).max(0.0);
        }
    }
    curve
}

/// 归一化 WOT 扭矩形状（峰值 = 1），供 `VehicleSpec::torque_shape` 使用。
///
/// 采样区间是 `[idle_rpm, redline_rpm]`，与 `torque_shape_at` 的转速轴一致。
/// `samples == 0` 返回空；`samples == 1` 返回 `[1.0]`。
pub fn synthesize_torque_shape(spec: &EngineSpec, samples: usize) -> Vec<f32> {
    if samples == 0 {
        return Vec::new();
    }
    let curve = synthesize_torque_curve(spec, samples);
    let max = curve.iter().copied().fold(0.0f32, f32::max);
    if max <= 1e-9 || !max.is_finite() {
        return vec![1.0; samples];
    }
    curve
        .into_iter()
        .map(|t| (t / max).clamp(0.0, 1.0))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec(engine_type: EngineType) -> EngineSpec {
        EngineSpec {
            cylinders: 4,
            engine_type,
            displacement_l: Some(2.0),
            idle_rpm: 800.0,
            redline_rpm: 8000.0,
            peak_torque_rpm: None,
            peak_torque_nm: None,
        }
    }

    fn argmax(values: &[f32]) -> usize {
        values
            .iter()
            .enumerate()
            .max_by(|a, b| a.1.total_cmp(b.1))
            .map(|(i, _)| i)
            .unwrap()
    }

    #[test]
    fn every_type_generates_normalized_finite_shape() {
        for engine_type in [
            EngineType::PetrolNa,
            EngineType::PetrolTurbo,
            EngineType::PetrolSupercharged,
            EngineType::DieselNa,
            EngineType::DieselTurbo,
            EngineType::Rotary,
            EngineType::TwoStroke,
        ] {
            let shape = synthesize_torque_shape(&spec(engine_type), DEFAULT_TORQUE_SHAPE_SAMPLES);
            assert_eq!(shape.len(), DEFAULT_TORQUE_SHAPE_SAMPLES);
            assert!(
                shape
                    .iter()
                    .all(|v| v.is_finite() && *v >= 0.0 && *v <= 1.0)
            );
            let max = shape.iter().copied().fold(0.0f32, f32::max);
            assert!((max - 1.0).abs() < 1e-5, "{engine_type:?} max={max}");
            // 低转和红线都不应变成 0（只是形状缩放，真实怠速由怠速控制器保）。
            assert!(shape[0] > 0.05, "{engine_type:?} idle shape={}", shape[0]);
            assert!(
                shape[shape.len() - 1] > 0.05,
                "{engine_type:?} redline shape={}",
                shape[shape.len() - 1]
            );
        }
    }

    #[test]
    fn engine_types_have_distinct_shapes() {
        let na = synthesize_torque_shape(&spec(EngineType::PetrolNa), 32);
        let turbo = synthesize_torque_shape(&spec(EngineType::PetrolTurbo), 32);
        let diesel = synthesize_torque_shape(&spec(EngineType::DieselTurbo), 32);
        // 涡轮中低转平台明显高于同排量 NA；柴油峰值更早。
        assert!(
            turbo[12] > na[12],
            "turbo mid={} na mid={}",
            turbo[12],
            na[12]
        );
        assert!(
            argmax(&diesel) < argmax(&na),
            "diesel={} na={}",
            argmax(&diesel),
            argmax(&na)
        );
        assert!(argmax(&na) > argmax(&diesel));
    }

    #[test]
    fn peak_torque_rpm_moves_na_peak() {
        let low = EngineSpec {
            peak_torque_rpm: Some(3600.0),
            ..spec(EngineType::PetrolNa)
        };
        let high = EngineSpec {
            peak_torque_rpm: Some(6800.0),
            ..spec(EngineType::PetrolNa)
        };
        let a = synthesize_torque_shape(&low, 32);
        let b = synthesize_torque_shape(&high, 32);
        assert!(
            argmax(&a) < argmax(&b),
            "low={} high={}",
            argmax(&a),
            argmax(&b)
        );
    }

    #[test]
    fn peak_torque_scales_absolute_curve() {
        let mut s = spec(EngineType::PetrolTurbo);
        s.peak_torque_nm = Some(320.0);
        let curve = synthesize_torque_curve(&s, 16);
        let max = curve.iter().copied().fold(0.0f32, f32::max);
        assert!((max - 320.0).abs() < 1e-3, "max={max}");
        assert!(curve.iter().all(|v| v.is_finite() && *v >= 0.0));
    }

    #[test]
    fn handles_degenerate_inputs_and_sample_counts() {
        assert!(synthesize_torque_shape(&EngineSpec::default(), 0).is_empty());
        assert_eq!(
            synthesize_torque_shape(&EngineSpec::default(), 1),
            vec![1.0]
        );

        let mut bad = EngineSpec::new(8, EngineType::PetrolTurbo, f32::NAN);
        bad.idle_rpm = f32::NAN;
        bad.displacement_l = Some(-1.0);
        let shape = synthesize_torque_shape(&bad, 8);
        assert_eq!(shape.len(), 8);
        assert!(
            shape
                .iter()
                .all(|v| v.is_finite() && *v >= 0.0 && *v <= 1.0)
        );

        let mut inverted = EngineSpec::new(4, EngineType::PetrolNa, 700.0);
        inverted.idle_rpm = 900.0;
        let shape = synthesize_torque_shape(&inverted, 8);
        assert!(shape.iter().all(|v| v.is_finite()));
    }
}
