//! 固定界面强度：类别标定、载荷敏感、路面与温度倍率、外倾修正。

use super::BrushTire;
use crate::tire_profile::TireClass;
use glam::{DVec2, Vec2};

/// 冻结一期标定的纵/侧向形状峰值（f32，φ 从 0 到 4 累加 0.002）及外倾偏置上限比例。
/// 峰值仅用于参考刚度归一化；上限比例不缩放摩擦椭圆。
pub(super) fn class_scales(class: TireClass) -> (Vec2, f32) {
    use TireClass::*;
    match class {
        Slick => (Vec2::new(0.9625685, 0.96343017), 0.87),
        SemiSlick => (Vec2::new(0.9533484, 0.95603424), 0.83),
        PerformanceStreet => (Vec2::new(0.94478077, 0.94906926), 0.79),
        Street => (Vec2::new(0.9367592, 0.94247675), 0.75),
        Rally => (Vec2::new(0.95115036, 0.9542555), 0.82),
        OffRoad => (Vec2::new(0.96019477, 0.96153617), 0.86),
        Small => (Vec2::new(0.94686806, 0.9507735), 0.80),
    }
}

impl BrushTire {
    /// 载荷修正后的有效 μ，未乘路面和温度倍率。
    pub fn mu_for_load(&self, fz: f32) -> f32 {
        let ratio = (fz.max(1.0) / self.nominal_fz.max(1.0)).max(0.05);
        self.profile.mu_peak * ratio.powf(-self.profile.load_sensitivity)
    }

    fn lat_mu_with_camber(&self, camber_rad: f32) -> f32 {
        let camber = if camber_rad.is_finite() {
            camber_rad.clamp(-0.12, 0.12)
        } else {
            0.0
        };
        let gain = if camber < 0.0 {
            1.0 + self.profile.camber_gain * (-camber)
        } else {
            (1.0 - self.profile.camber_gain * camber).clamp(0.5, 1.0)
        };
        (self.profile.lat_mu_scale * gain).clamp(0.0, 1.2)
    }

    /// 返回单位压力的摩擦椭圆半轴与外倾偏置；局部压力由材料点调用方乘入。
    pub fn interface(&self, fz: f32, surface_thermal: f32, camber: f32) -> (DVec2, DVec2) {
        let mu = Vec2::new(1.0, self.lat_mu_with_camber(camber))
            * (self.mu_for_load(fz) * surface_thermal);
        let (_, cap) = class_scales(self.profile.class);
        let bias = -self.profile.camber_thrust_coeff * camber;
        let bias = bias.signum() * bias.abs().min(mu.y * cap);
        (mu.as_dvec2(), DVec2::new(0.0, bias.into()))
    }
}
