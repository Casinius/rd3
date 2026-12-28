//! 胶料本构维度（tread rubber）：线弹性刷毛 + `c_p` 标定。
//!
//! # 接口契约
//! * [`TreadRubberConstitutive::calibrate`]：输入轮胎档案、名义载荷与名义印迹
//!   半长，反解纵/侧向刷毛刚度（N/m per m）。
//! * [`TreadRubberConstitutive::elastic_stress`]：线弹性本构 `[k_long·u_long,
//!   k_lat·u_lat]`，输入挠度（m）→ 刷毛应力（N）。
//! * [`TreadRubberConstitutive::deflection_for_stress`]：逆映射（用于局部
//!   摩擦投影后写回等效挠度）。
//! * [`TreadRubberConstitutive::contact_area`]/`contact_area_long`/`contact_area_lat`：
//!   与解析 oracle 共用的接触面积标定（`2·c·a·w·2`）。
//! * [`TreadRubberConstitutive::local_slice_stiffness`]：把整轮刷毛刚度按横向
//!   截面的网格站数、载荷占比和形状峰值归一化，得到单站局部刚度。

use crate::tire_profile::TireProfile;

use super::types::FOOTPRINT_NX;

/// 胎面胶料线弹性刷毛本构及其标定刚度。
#[derive(Clone, Copy, Debug, Default)]
pub struct TreadRubberConstitutive {
    pub stiffness_long_n_per_m2: f32,
    pub stiffness_lat_n_per_m2: f32,
}

impl TreadRubberConstitutive {
    /// 由轮胎档案与名义载荷/名义印迹半长反解刷毛刚度。
    ///
    /// 契约：`σ_peak = 1/max(brush_stiffness,1)`；
    /// `c_p = 3·μ_peak·Fz_nom / (2·max(σ_peak,1e-3)·a0·w·2)`，纵向/侧向分别算。
    pub fn calibrate(profile: &TireProfile, nominal_fz: f32, contact_half_length_m: f32) -> Self {
        let sigma_peak_long = 1.0 / profile.brush_stiffness_long.max(1.0);
        let sigma_peak_lat = 1.0 / profile.brush_stiffness_lat.max(1.0);
        let stiffness_long_n_per_m2 = 3.0 * profile.mu_peak * nominal_fz
            / (2.0 * sigma_peak_long.max(1e-3) * contact_half_length_m * profile.width_m * 2.0);
        let stiffness_lat_n_per_m2 = 3.0 * profile.mu_peak * nominal_fz
            / (2.0 * sigma_peak_lat.max(1e-3) * contact_half_length_m * profile.width_m * 2.0);
        Self {
            stiffness_long_n_per_m2,
            stiffness_lat_n_per_m2,
        }
    }

    /// 接触面积标定：`2·c·a·w·2`（半长与半宽都 ×2 后乘刚度）。
    pub fn contact_area(stiffness: f32, half_length_m: f32, width_m: f32) -> f32 {
        2.0 * stiffness * half_length_m * width_m * 2.0
    }

    /// 纵向接触面积标定。
    pub fn contact_area_long(&self, half_length_m: f32, width_m: f32) -> f32 {
        Self::contact_area(self.stiffness_long_n_per_m2, half_length_m, width_m)
    }

    /// 侧向接触面积标定。
    pub fn contact_area_lat(&self, half_length_m: f32, width_m: f32) -> f32 {
        Self::contact_area(self.stiffness_lat_n_per_m2, half_length_m, width_m)
    }

    /// 线弹性刷毛本构：输入挠度 `[u_long, u_lat]`（m），返回应力 `[fx, fy]`（N）。
    pub fn elastic_stress(&self, k_long: f32, k_lat: f32, u_long: f32, u_lat: f32) -> [f32; 2] {
        [k_long * u_long, k_lat * u_lat]
    }

    /// 线弹性逆映射：输入应力 `[fx, fy]`（N），返回挠度 `[u_long, u_lat]`（m）。
    pub fn deflection_for_stress(&self, k_long: f32, k_lat: f32, fx: f32, fy: f32) -> [f32; 2] {
        [fx / k_long, fy / k_lat]
    }

    /// 单站（印迹横向截面）局部刚度：按载荷占比与形状峰值归一化。
    ///
    /// 契约：`k_full = 2·c_p·(width·2)/FOOTPRINT_NX`；
    /// 返回 `[k_full_long·load_fraction/shape_peak,
    /// k_full_lat·load_fraction/shape_peak_lat]`。
    pub fn local_slice_stiffness(
        &self,
        width_m: f32,
        load_fraction: f32,
        shape_peak: f32,
        shape_peak_lat: f32,
    ) -> [f32; 2] {
        let width_code = width_m * 2.0;
        let k_long_full = 2.0 * self.stiffness_long_n_per_m2 * width_code / FOOTPRINT_NX as f32;
        let k_lat_full = 2.0 * self.stiffness_lat_n_per_m2 * width_code / FOOTPRINT_NX as f32;
        let inv_shape_x = 1.0 / shape_peak.max(1e-6);
        let inv_shape_y = 1.0 / shape_peak_lat.max(1e-6);
        [
            k_long_full * load_fraction * inv_shape_x,
            k_lat_full * load_fraction * inv_shape_y,
        ]
    }
}
