//! 原型车兼容层。
//!
//! 历史 API（`PrototypeCar` / `PrototypeDb` / `prototype_lookup`）保留给现有
//! 调用方；真正的数据与解析已统一到 [`crate::vehicle_config`]
//! （`data/vehicles.toml`），不再有独立的 `prototypes.json`。
//! 没有条目的车继续走资产值/320 回退，不会静默编数。

pub use crate::vehicle_config::{
    VehicleConfig as PrototypeCar, VehicleDb as PrototypeDb, VehicleTire as PrototypeTire,
};

/// 只覆盖真实资产（调用方用 `car.curve.is_some()` 把关）。
pub fn apply_tire(profile: &mut crate::tire_profile::TireProfile, car_id: &str) {
    let Some(tire) = crate::vehicle_config::lookup(car_id).and_then(|p| p.tire.as_ref()) else {
        return;
    };
    if let Some(mu) = tire.mu_peak.filter(|v| v.is_finite() && *v > 0.0) {
        profile.mu_peak = mu;
    }
    if let Some(w) = tire.width_m.filter(|v| v.is_finite() && *v > 0.01) {
        profile.width_m = w;
    }
    if let Some(k) = tire
        .lat_mu_scale
        .filter(|v| v.is_finite() && *v > 0.3 && *v < 1.6)
    {
        profile.lat_mu_scale = k;
    }
}

pub fn db() -> &'static PrototypeDb {
    crate::vehicle_config::db()
}

pub fn lookup(car_id: &str) -> Option<&'static PrototypeCar> {
    crate::vehicle_config::lookup(car_id)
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
                car.peak_torque_nm.is_none_or(|v| v.is_finite() && v > 0.0),
                "{id}"
            );
            assert!(car.prototype.as_ref().is_none_or(|v| !v.is_empty()));
            assert!(car.source.as_ref().is_none_or(|v| !v.is_empty()));
            if let Some(t) = &car.tire {
                assert!(t.mu_peak.is_none_or(|v| v.is_finite() && v > 0.0));
                assert!(t.width_m.is_none_or(|v| v.is_finite() && v > 0.01));
            }
        }
        assert_eq!(lookup("45gt").unwrap().peak_torque_nm, Some(294.2));
    }
}
