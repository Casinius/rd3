//! 从轮胎档案的名义小滑移斜率标定单位面积参考刚度。

use super::friction::class_scales;
use crate::tire_profile::TireProfile;
use glam::{DVec2, Vec2};

/// 名义斜率 = ∫ Kref·(a-x)·width dx = 2 Kref a² width，Kref 单位为 N/m³。
/// 保持档案标定的 f32 运算顺序，得到参考刚度后才转为材料层的 f64。
pub(super) fn reference_stiffness(profile: &TireProfile, nominal_fz: f32, a: f32) -> DVec2 {
    let width = profile.width_m;
    let slope = |stiffness: f32| {
        let sigma = 1.0 / stiffness.max(1.0);
        let cp = 3.0 * profile.mu_peak * nominal_fz / (2.0 * sigma.max(1e-3) * a * width * 2.0);
        2.0 * cp * a * width * 2.0
    };
    let (peak, _) = class_scales(profile.class);
    let slopes = Vec2::new(
        slope(profile.brush_stiffness_long),
        slope(profile.brush_stiffness_lat),
    ) / peak;
    (slopes / (2.0 * a * a * width)).as_dvec2()
}
