//! 接触力维度（contact force）：法向接触合成 + 解析切向刷子力。
//!
//! # 接口契约
//! * **法向接触** [`resolve_normal_contact`]：输入 [`DiscPatch`] 的候选几何命中、
//!   [`CarcassVertical`] 垂向柔度、接触点速度；输出 [`NormalContact`]：
//!   各切片载荷/位置/法向/路面索引、加权平均接触点与法向、总载荷、接触切片数、
//!   轮胎平均下沉量。它**不**查路面属性、不算切向力。
//! * **切向解析力** [`ContactForceSolver`]：输入无量纲滑移 `(sx, sy)` + 载荷/
//!   路面附着倍率/camber，组合接触几何 `a(Fz)`、胶料刚度和摩擦本构，返回
//!   [`TireForce`]（含组合刷子积分、camber thrust、最终各向异性椭圆裁剪、
//!   回正力矩/拖距）。这是高速解析回退与稳态 oracle。
//! * [`contact_scales`]：由几何/胶料/摩擦三个接口算出的归一化滑移标定
//!   `sigma_long/sigma_lat` 与椭圆上限 `f_max/f_max_lat`，供解析力、离散化和
//!   松弛限幅共用，保证三者同一标定。

use glam::Vec3;

use super::carcass::CarcassVertical;
use super::friction::FrictionModel;
use super::geometry::{ContactFeature, ContactPatchGeometry, DiscPatch};
use super::rubber::TreadRubberConstitutive;
use super::types::{TireForce, TireInput, TireResponse};

/// 一个接触切片在法向接触求解后的载荷与几何。
#[derive(Clone, Copy, Debug, Default)]
pub struct NormalContactSlice {
    pub load_n: f32,
    pub point: Vec3,
    pub normal: Vec3,
    pub surface: u8,
    pub offset_m: f32,
    /// 接触特征（Tread / Shoulder / 未来 EndCap）。
    pub feature: ContactFeature,
}

/// 一次法向接触合成的结果（未乘路面附着倍率、未查路面属性）。
#[derive(Clone, Copy, Debug)]
pub struct NormalContact {
    pub contact: bool,
    pub point: Vec3,
    pub normal: Vec3,
    pub load_n: f32,
    pub contact_samples: usize,
    pub tire_deflection_m: f32,
    pub slices: [NormalContactSlice; 5],
}

impl Default for NormalContact {
    fn default() -> Self {
        Self {
            contact: false,
            point: Vec3::ZERO,
            normal: Vec3::ZERO,
            load_n: 0.0,
            contact_samples: 0,
            tire_deflection_m: 0.0,
            slices: [NormalContactSlice::default(); 5],
        }
    }
}

/// 法向接触接口：把 DiscPatch 的几何命中通过胎体垂向柔度合成为接触力。
///
/// 契约：
/// * 每个 hit 使用 patch 的显式 lane 宽度权重 `f_i`（和 = 1），其
///   `deflection_share_m = depth · f_i` 无论载荷是否为 0 都累加到
///   `tire_deflection_m`；5 个等宽 lane（`f_i = 1/5`）与旧 `depth/sample_count`
///   逐位一致；
/// * 仅正载荷 hit 参与接触点/法向加权平均、切片记录与 `contact_samples`；
/// * `contact = load_n > 0`；无接触时 `point/normal` 保持零（`normal` 不回退 Y）。
pub fn resolve_normal_contact(
    patch: &DiscPatch,
    carcass: &CarcassVertical,
    velocity: Vec3,
) -> NormalContact {
    let mut out = NormalContact::default();
    for h in patch.hits() {
        let weight = patch.lane_weight(h.slice as usize);
        let slice = carcass.slice_load_weighted(h.depth, velocity.dot(h.normal), weight);
        out.tire_deflection_m += slice.deflection_share_m;
        if slice.load_n <= 0.0 {
            continue;
        }
        out.contact_samples += 1;
        out.point += h.point * slice.load_n;
        out.normal += h.normal * slice.load_n;
        out.load_n += slice.load_n;
        out.slices[h.slice as usize] = NormalContactSlice {
            load_n: slice.load_n,
            point: h.point,
            normal: h.normal,
            surface: h.surface,
            offset_m: h.offset_m,
            feature: h.feature,
        };
    }
    out.contact = out.load_n > 0.0;
    if !out.contact {
        return out;
    }
    out.point /= out.load_n;
    out.normal = out.normal.normalize_or(Vec3::Y);
    out
}

/// 由几何、胶料、摩擦接口共享的接触标定。
#[derive(Clone, Copy, Debug, Default)]
pub struct ContactScales {
    /// 纵向归一化滑移峰值标定。
    pub sigma_long: f32,
    /// 侧向归一化滑移峰值标定。
    pub sigma_lat: f32,
    /// 整轮纵向摩擦上限（N）。
    pub f_max: f32,
    /// 整轮侧向摩擦上限（N，含 camber 的侧向 μ 比例）。
    pub f_max_lat: f32,
}

/// 接触标定接口：载荷/表面附着/camber → 归一化滑移标定与椭圆上限。
///
/// 契约：`mu = friction.mu_for_load(fz)·surface_mu_scale`；纵向/侧向刷子峰值滑移由
/// `3·mu·fz / contact_area` 得到，并各自夹到 `[1e-3, ∞)`；返回的 `f_max` 是
/// `mu·fz`，`f_max_lat = f_max·friction.lat_mu_with_camber(camber)`。
pub fn contact_scales(
    fz: f32,
    surface_mu_scale: f32,
    camber_rad: f32,
    geometry: &ContactPatchGeometry,
    rubber: &TreadRubberConstitutive,
    friction: &FrictionModel,
    width_m: f32,
) -> ContactScales {
    let mu = friction.mu_for_load(fz) * surface_mu_scale;
    let f_max = mu * fz;
    let f_max_lat = f_max * friction.lat_mu_with_camber(camber_rad);
    let half_length = geometry.half_length_at(fz);
    let sigma_long =
        (3.0 * f_max / rubber.contact_area_long(half_length, width_m).max(1.0)).max(1e-3);
    let sigma_lat =
        (3.0 * f_max_lat / rubber.contact_area_lat(half_length, width_m).max(1.0)).max(1e-3);
    ContactScales {
        sigma_long,
        sigma_lat,
        f_max,
        f_max_lat,
    }
}

/// 解析切向接触力接口（无状态）。
///
/// 组合几何 `a(Fz)` + 胶料刷毛刚度 + 摩擦本构；只依赖不可变引用，不需要
/// 松弛或印迹状态。输出 [`TireForce`] 的 `mz/trail_m` 按正向滚动约定；调用方
/// 负责倒车反号（[`Self::steady_force`] / [`Self::response_from_normalized_slip`]
/// 已处理 TireInput 的倒车分支）。
pub struct ContactForceSolver<'a> {
    pub geometry: &'a ContactPatchGeometry,
    pub rubber: &'a TreadRubberConstitutive,
    pub friction: &'a FrictionModel,
    /// 半胎宽（profile.width_m）。
    pub width_m: f32,
    /// 供 dFx/ds 斜率回退使用（profile.brush_stiffness_long）。
    pub brush_stiffness_long: f32,
}

impl<'a> ContactForceSolver<'a> {
    /// 复用统一接触标定。
    pub fn scales(&self, fz: f32, surface_mu_scale: f32, camber_rad: f32) -> ContactScales {
        contact_scales(
            fz,
            surface_mu_scale,
            camber_rad,
            self.geometry,
            self.rubber,
            self.friction,
            self.width_m,
        )
    }

    /// 解析稳态刷子力：输入无量纲滑移 `sx = u_long/L_long`、`sy = u_lat/L_lat`。
    ///
    /// 契约：
    /// * 滑移力由二维刷子逐 y 积分（各向异性椭圆 + Stribeck 衰减）得到；
    /// * 叠加 camber thrust `-camber_thrust_coeff·γ·Fz`；
    /// * 最后把 `(Fx, Fy)` 限制在 `(f_max, f_max_lat)` 各向异性椭圆内（唯一裁剪）；
    /// * `Mz = -Fy_slip·trail`，`trail = a/3·(1-s)²`；最终椭圆裁剪同步缩放 Mz；
    /// * 非法 Fz/附着倍率或 `sx/sy` 非有限时安全回退（0 力或 0 滑移）。
    pub fn force_from_normalized_slip(
        &self,
        sx: f32,
        sy: f32,
        fz: f32,
        surface_mu_scale: f32,
        camber_rad: f32,
    ) -> TireForce {
        if !fz.is_finite() || fz <= 1.0 || !surface_mu_scale.is_finite() || surface_mu_scale <= 0.0
        {
            return TireForce::default();
        }
        let sx = if sx.is_finite() { sx } else { 0.0 };
        let sy = if sy.is_finite() { sy } else { 0.0 };
        let fz = fz;
        let mu = self.friction.mu_for_load(fz) * surface_mu_scale;
        let f_max = mu * fz;
        if !f_max.is_finite() || f_max <= 0.0 {
            return TireForce::default();
        }
        let lat_mu = self.friction.lat_mu_with_camber(camber_rad);
        let f_max_lat = f_max * lat_mu;
        let contact_half_length = self.geometry.half_length_at(fz);
        let sigma_sl_long = (3.0 * f_max
            / self
                .rubber
                .contact_area_long(contact_half_length, self.width_m)
                .max(1.0))
        .max(1e-3);
        let sigma_sl_lat = (3.0 * f_max_lat
            / self
                .rubber
                .contact_area_lat(contact_half_length, self.width_m)
                .max(1.0))
        .max(1e-3);

        let phi_x = sx.abs() / sigma_sl_long;
        let phi_y = sy.abs() / sigma_sl_lat;

        // ---- 二维稳态刷子：局部椭圆摩擦限制逐 y 积分 ----
        let phi_comb = phi_x.hypot(phi_y);
        let kx = 2.0 * phi_x;
        let ky = 2.0 * phi_y;
        let fade_x = self.friction.fade_long(phi_comb).clamp(1e-4, 1.0);
        let fade_y = self.friction.fade_lat(phi_comb).clamp(1e-4, 1.0);
        let big_k = (kx / fade_x).hypot(ky / fade_y);
        let scalar = if big_k <= 1e-9 {
            0.0
        } else if big_k >= 2.0 {
            1.0 / big_k
        } else {
            let i_stuck = 0.375 * (2.0 - big_k) * (2.0 - big_k);
            let i_slide = 0.75 * big_k * big_k - 0.25 * big_k * big_k * big_k;
            i_stuck + i_slide / big_k
        };
        let fx = f_max * kx * scalar * sx.signum() / self.friction.shape_peak.max(1e-6);
        let fy = f_max_lat * ky * scalar * sy.signum() / self.friction.shape_peak_lat.max(1e-6);

        // camber thrust：`Fy_γ = -C_γ·γ·Fz`。
        let camber = if camber_rad.is_finite() {
            camber_rad
        } else {
            0.0
        };
        let fy_cam = -self.friction.camber_thrust_coeff() * camber * fz;
        let fy_total = fy + fy_cam;

        // 唯一的椭圆裁剪：把 (滑移力 + camber thrust) 限制在 (f_max, f_max_lat) 椭圆内。
        let fy_slip = fy;
        let r_pre = (fx / f_max.max(1e-9)).hypot(fy_total / f_max_lat.max(1e-9));
        let (fx, fy) = self.friction.clip_ellipse(fx, fy_total, f_max, f_max_lat);
        let clip_scale = if r_pre > 1.0 { 1.0 / r_pre } else { 1.0 };

        let phi = phi_comb;
        let slide_ratio = ((phi - 1.0) / 1.5).clamp(0.0, 1.0);

        // 拖距：只随侧向归一化滑移衰减（φ_lat / (shape_peak_phi_lat·1.5)）。
        let s_trail = (phi_y / (self.friction.shape_peak_phi_lat.max(1e-3) * 1.5)).clamp(0.0, 1.0);
        let trail = contact_half_length / 3.0 * (1.0 - s_trail).powi(2);
        let mz = -fy_slip * trail * clip_scale;

        TireForce {
            fx,
            fy,
            mz,
            slide_ratio,
            phi,
            trail_m: trail,
        }
    }

    /// 稳态力：由速度直接算归一化滑移（无状态）。
    ///
    /// `sx = (wheel_surface_speed - v_long)/|v_long|`、
    /// `sy = -v_lat/|v_long|`；`|v_long| < 1e-9` 时取 0（仅精确零守卫）。
    pub fn steady_force(&self, input: TireInput) -> TireForce {
        let v = input.v_long.abs();
        let (sx, sy) = if v < 1e-9 {
            (0.0, 0.0)
        } else {
            (
                (input.wheel_surface_speed - input.v_long) / v,
                -input.v_lat / v,
            )
        };
        let mut force = self.force_from_normalized_slip(
            sx,
            sy,
            input.fz,
            input.surface_mu_scale,
            input.camber_rad,
        );
        // 解析 oracle 按正向滚动定义；倒车时接触力作用点在滚动方向后方，
        // 回正力矩相对于车体坐标随之反号。
        if input.v_long < 0.0 {
            force.mz = -force.mz;
            force.trail_m = -force.trail_m;
        }
        force
    }

    /// 从已有归一化滑移状态计算当前力与 `dFx/dsx`（不推进状态）。
    pub fn response_from_normalized_slip(
        &self,
        sx: f32,
        sy: f32,
        input: TireInput,
    ) -> TireResponse {
        let mut force = self.force_from_normalized_slip(
            sx,
            sy,
            input.fz,
            input.surface_mu_scale,
            input.camber_rad,
        );
        if input.v_long < 0.0 {
            force.mz = -force.mz;
            force.trail_m = -force.trail_m;
        }
        let h = 1e-4f32;
        let fx_p = self
            .force_from_normalized_slip(
                sx + h,
                sy,
                input.fz,
                input.surface_mu_scale,
                input.camber_rad,
            )
            .fx;
        let fx_m = self
            .force_from_normalized_slip(
                sx - h,
                sy,
                input.fz,
                input.surface_mu_scale,
                input.camber_rad,
            )
            .fx;
        let mut dfx_ds = if fx_p.is_finite() && fx_m.is_finite() {
            (fx_p - fx_m) / (2.0 * h)
        } else {
            0.0
        };
        if !dfx_ds.is_finite() || dfx_ds <= 0.0 {
            let f_max = self.friction.mu_for_load(input.fz) * input.surface_mu_scale * input.fz;
            dfx_ds = (f_max * self.brush_stiffness_long.max(0.0)).max(0.0);
        }
        TireResponse { force, dfx_ds }
    }

    /// 纵向峰值附着对应的滑移率（无量纲），供牵引力控制把轮胎稳在峰值附近。
    pub fn peak_slip_ratio(&self, fz: f32) -> f32 {
        if fz <= 1.0 {
            return 0.1;
        }
        let f_max = self.friction.mu_for_load(fz) * fz;
        let a = self.geometry.half_length_at(fz);
        let sigma_sl =
            (3.0 * f_max / self.rubber.contact_area_long(a, self.width_m).max(1.0)).max(1e-3);
        (self.friction.shape_peak_phi * sigma_sl).clamp(0.02, 0.5)
    }
}
