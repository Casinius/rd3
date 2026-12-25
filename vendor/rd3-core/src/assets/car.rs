//! `data/cars/<carId>.json` 与 `data/engine-curves.json`。
//!
//! 置信度提醒（见 docs/CARDATA.md）：
//! * `mass_kg`、`engine_max_speed_rad_s`、`engine_idle_speed_rad_s`、`drive_layout`、`engine_layout`
//!   是 high confidence，可直接用。
//! * `wheelbase_mm`、`front_track_width_mm`、弹簧/防倾杆/外倾 是 medium，可能要按 1.7 m 轮距的手感校正。
//! * `engine_torque_nm`、`front_downforce_n`/`rear_downforce_n`、`front_slip_angle_sin` 是 low confidence，
//!   **不要**当物理真值；它们要么量纲可疑，要么与车型不符。
//! * `front_tire_width_m_candidate` 在多数车上是 0，不能当胎宽。
//!
//! 所以 `Mech` 全部是 `Option`：缺就缺，仿真层用显式默认值并记录下来，绝不静默编数。

use serde::Deserialize;

/// `Mech.csv` / `SimMech.csv` 里已命名的列。单位见字段名后缀。
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(default)]
pub struct Mech {
    pub mass_kg: Option<f32>,
    pub wheelbase_mm: Option<f32>,
    pub front_track_width_mm: Option<f32>,
    pub engine_torque_nm: Option<f32>,
    pub ride_height_m: Option<f32>,
    pub engine_max_speed_rad_s: Option<f32>,
    pub engine_idle_speed_rad_s: Option<f32>,
    /// 132/132 里是字符串（`"Subaru22B"`、`"Lotus49"`），只有 2 处是数字。
    /// 声明的字段名就叫 model_code，所以按不透明值处理。
    pub model_code: Option<serde_json::Value>,
    /// 66 台车里有 94 处是空串 `""` 而不是数字，声明成 f32 会整表解析失败。
    pub front_tire_width_m_candidate: Option<serde_json::Value>,
    pub rear_tire_width_m_candidate: Option<serde_json::Value>,
    pub gear_ratio_inverse_slot_1: Option<f32>,
    pub gear_ratio_inverse_slot_2: Option<f32>,
    pub gear_ratio_inverse_slot_3: Option<f32>,
    pub gear_ratio_inverse_slot_4: Option<f32>,
    pub gear_ratio_inverse_slot_5: Option<f32>,
    pub gear_ratio_inverse_slot_6: Option<f32>,
    pub front_spring_rate_n_per_mm: Option<f32>,
    pub rear_spring_rate_n_per_mm: Option<f32>,
    pub front_static_camber_rad: Option<f32>,
    pub rear_static_camber_rad: Option<f32>,
    pub front_arb_stiffness: Option<f32>,
    pub rear_arb_stiffness: Option<f32>,
    pub front_downforce_n: Option<f32>,
    pub rear_downforce_n: Option<f32>,
    pub front_left_wheel_x_m: Option<f32>,
    pub front_right_wheel_x_m: Option<f32>,
    pub front_reference_z_m: Option<f32>,
    pub rear_reference_z_m: Option<f32>,
    pub steering_angle_sin: Option<f32>,
    pub front_slip_angle_sin: Option<f32>,
    pub rear_slip_angle_sin: Option<f32>,
    #[serde(rename = "engine_layout")]
    pub engine_layout: Option<String>,
    #[serde(rename = "drive_layout")]
    pub drive_layout: Option<String>,
    #[serde(rename = "simulation_mode")]
    pub simulation_mode: Option<String>,
    /// 取值混乱：有的是数字 `2.0`，有的是短名 `"Alfa147"`。只能当不透明值。
    #[serde(rename = "engine_sound_set")]
    pub engine_sound_set: Option<serde_json::Value>,
    #[serde(rename = "model_name")]
    pub model_name: Option<String>,
    #[serde(rename = "setup_name")]
    pub setup_name: Option<String>,
    #[serde(rename = "record_type")]
    pub record_type: Option<String>,
}

/// 反向档位比，`gear_ratio_inverse_slot_N` 越大挡位越高。槽位 6 常常为 0（空档）。
impl Mech {
    pub fn gear_ratios(&self) -> Vec<f32> {
        [
            self.gear_ratio_inverse_slot_1,
            self.gear_ratio_inverse_slot_2,
            self.gear_ratio_inverse_slot_3,
            self.gear_ratio_inverse_slot_4,
            self.gear_ratio_inverse_slot_5,
            self.gear_ratio_inverse_slot_6,
        ]
        .into_iter()
        .flatten()
        .filter(|r| *r > 1e-6)
        .collect()
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct EngineCurve {
    pub car_id: String,
    #[serde(default)]
    pub samples: Vec<f32>,
    #[serde(default)]
    pub rpm_positions: Vec<f32>,
    #[serde(default)]
    pub max_speed_rad_s: f32,
    #[serde(default)]
    pub idle_rad_s: f32,
    #[serde(default)]
    pub sample_count: u32,
}

impl EngineCurve {
    /// 把形状归一化到 `[0, 1]`——文档明确说 `samples[]` 单位未定，只能当形状用。
    pub fn normalized(&self) -> Vec<f32> {
        let max = self.samples.iter().copied().fold(0.0f32, f32::max);
        if max <= 0.0 {
            return Vec::new();
        }
        self.samples.iter().map(|s| s / max).collect()
    }
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CarData {
    pub car_id: String,
    #[serde(default)]
    pub mech: MechFile,
    #[serde(default, rename = "simMech")]
    pub sim_mech: Option<MechFile>,
    /// 由 [`super::AssetRoot::car`] 从 `engine-curves.json` 挂上。
    #[serde(skip)]
    pub curve: Option<EngineCurve>,
}

#[derive(Debug, Clone, Default, Deserialize)]
pub struct MechFile {
    #[serde(default)]
    pub named: Mech,
}

impl CarData {
    /// 有 SimMech 就优先用它（游戏自己的 Full 模式参数），否则用 Mech。
    pub fn active_mech(&self) -> &Mech {
        match &self.sim_mech {
            Some(m) if m.named.mass_kg.is_some() => &m.named,
            _ => &self.mech.named,
        }
    }

    pub fn model_name(&self) -> Option<&str> {
        self.active_mech().model_name.as_deref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gear_ratios_drop_zero_slots() {
        let m = Mech {
            gear_ratio_inverse_slot_1: Some(0.091),
            gear_ratio_inverse_slot_2: Some(0.132),
            gear_ratio_inverse_slot_3: Some(0.0),
            ..Default::default()
        };
        assert_eq!(m.gear_ratios(), vec![0.091, 0.132]);
    }

    #[test]
    fn normalized_curve_is_unit_peak() {
        let c = EngineCurve {
            car_id: "x".into(),
            samples: vec![10.0, 20.0, 40.0],
            rpm_positions: vec![],
            max_speed_rad_s: 0.0,
            idle_rad_s: 0.0,
            sample_count: 3,
        };
        let n = c.normalized();
        assert!((n[2] - 1.0).abs() < 1e-6);
        assert!((n[0] - 0.25).abs() < 1e-6);
    }
}
