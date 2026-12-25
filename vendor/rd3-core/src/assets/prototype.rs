//! 原型车覆盖层。
//!
//! 资产里的 `engine_torque_nm` 是多处 low confidence 的游戏值；这里只对
//! 已经有明确原型、且偏差最大的车给出**最小覆盖**（首版只覆盖峰值扭矩）。
//! 没有条目的车继续走资产值/320 回退，不会静默编数。

use serde::Deserialize;
use std::collections::HashMap;
use std::sync::OnceLock;

#[derive(Debug, Deserialize)]
pub struct PrototypeDb {
    pub schema_version: u32,
    pub cars: HashMap<String, PrototypeCar>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct PrototypeCar {
    pub prototype: String,
    pub year: Option<u16>,
    pub peak_torque_nm: f32,
    pub confidence: String,
    pub source: String,
    #[serde(default)]
    pub tire: Option<PrototypeTire>,
    /// 真实变速箱总减速比（含主减），按 1..n 挡排序。
    /// 给出后覆盖资产的 `gear_ratio_inverse_slot_*`（游戏值不可信）。
    #[serde(default)]
    pub gear_ratios: Option<Vec<f32>>,
    /// 归一化扭矩形状（峰值=1.0），采样点与 `engine-curves.json`
    /// 的 `rpmPositions` 对齐。给出后覆盖 `curve.normalized()`。
    #[serde(default)]
    pub torque_shape: Option<Vec<f32>>,
    /// 静态前轴载荷占比（0..1），如前驱热衷 0.60。
    /// 给出后把质心沿纵向移到能产生该配重的位置（CG 仍在两轴之间）。
    #[serde(default)]
    pub front_weight_bias: Option<f32>,
    /// 气动阻力面积 CdA（m²）。给出后覆盖按车身尺寸估算的默认值。
    #[serde(default)]
    pub drag_area_m2: Option<f32>,
    /// 整备质量（kg）。资产 `mass_kg` 多为游戏值（偏轻/偏重 5-25%）。
    #[serde(default)]
    pub mass_kg: Option<f32>,
    /// 怠速转速（rpm）。资产 idle 常被抬到 1500-2000 rpm。
    #[serde(default)]
    pub idle_rpm: Option<f32>,
    /// 断油转速（rpm）。资产 redline 常被拉高到 7500-8300 rpm，
    /// 会把 `torque_shape` 在转速轴上拉伸，峰值扭矩落到不可用区间。
    #[serde(default)]
    pub redline_rpm: Option<f32>,
}

#[derive(Debug, Clone, Deserialize)]
pub struct PrototypeTire {
    pub mu_peak: Option<f32>,
    pub width_m: Option<f32>,
    /// 侧向/纵向峰值附着比（`TireClass::lat_mu_scale` 的逐车覆盖）。
    #[serde(default)]
    pub lat_mu_scale: Option<f32>,
}

/// 只覆盖真实资产（调用方用 `car.curve.is_some()` 把关）。
pub fn apply_tire(profile: &mut crate::tire_profile::TireProfile, car_id: &str) {
    let Some(tire) = lookup(car_id).and_then(|p| p.tire.as_ref()) else {
        return;
    };
    if let Some(mu) = tire.mu_peak.filter(|v| v.is_finite() && *v > 0.0) {
        profile.mu_peak = mu;
    }
    if let Some(w) = tire.width_m.filter(|v| v.is_finite() && *v > 0.01) {
        profile.width_m = w;
    }
    if let Some(k) = tire.lat_mu_scale.filter(|v| v.is_finite() && *v > 0.3 && *v < 1.6) {
        profile.lat_mu_scale = k;
    }
}

static DB: OnceLock<PrototypeDb> = OnceLock::new();

pub fn db() -> &'static PrototypeDb {
    DB.get_or_init(|| {
        serde_json::from_str(include_str!("../../data/prototypes.json"))
            .expect("embedded prototype database must be valid JSON")
    })
}

pub fn lookup(car_id: &str) -> Option<&'static PrototypeCar> {
    db().cars.get(car_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn database_is_sane() {
        let db = db();
        assert_eq!(db.schema_version, 1);
        assert!(db.cars.len() >= 10);
        for (id, car) in &db.cars {
            assert!(
                car.peak_torque_nm.is_finite() && car.peak_torque_nm > 0.0,
                "{id}"
            );
            assert!(!car.prototype.is_empty());
            assert!(!car.source.is_empty());
            if let Some(t) = &car.tire {
                assert!(t.mu_peak.is_none_or(|v| v.is_finite() && v > 0.0));
                assert!(t.width_m.is_none_or(|v| v.is_finite() && v > 0.01));
            }
        }
        assert_eq!(lookup("45gt").unwrap().peak_torque_nm, 250.0);
    }
}
