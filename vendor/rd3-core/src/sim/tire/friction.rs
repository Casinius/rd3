//! 摩擦模型本构维度（friction law）。
//!
//! # 接口契约
//! [`FrictionModel`] 是**无状态**的摩擦本构：
//! * 载荷敏感：`mu_for_load(fz) = mu_peak·(Fz/Fz_nom)^-k`；
//! * Stribeck 滑移衰减：`fade_long/lat(φ)` 返回 `(0,1]` 的摩擦衰减倍数；
//! * 刷子积分形状：`analytic_shape(_lat)` / `normalized_shape(_lat)` 返回
//!   `F/(μ·Fz)` 形状，峰值归一化为 1；
//! * camber：`lat_mu_with_camber(γ)` 只修正侧向峰值 μ（滑移力与最终椭圆共用）；
//!   camber thrust 推力系数通过 [`FrictionModel::camber_thrust_coeff`] 暴露；
//! * 各向异性摩擦椭圆投影：[`FrictionModel::project_local`] 把局部试探力
//!   `(fx_trial, fy_trial)` 投影到 `lim_x/lim_y` 椭圆内；[`FrictionModel::clip_ellipse`]
//!   做整轮最终裁剪。两者都是**唯一**的力约束点，返回投影后的 `[Fx, Fy]`。
//!
//! 本层不计算轮胎几何、刷毛刚度或时间积分；调用方必须把载荷/滑移/camber 换算
//! 成这里的无量纲或力输入。

use crate::tire_profile::{TireClass, TireProfile};

/// 摩擦本构及其标定得到的形状峰值。
#[derive(Clone, Copy, Debug)]
pub struct FrictionModel {
    pub profile: TireProfile,
    pub nominal_fz: f32,
    /// 解析形状的峰值（构造时在 φ∈[0,4] 上扫描得到）。
    pub shape_peak: f32,
    /// 纵向峰值所在的归一化滑移 φ（诊断/测试用）。
    pub shape_peak_phi: f32,
    /// 侧向形状峰值（独立衰减/归一化）。
    pub shape_peak_lat: f32,
    /// 侧向峰值所在的归一化滑移 φ。
    pub shape_peak_phi_lat: f32,
}

impl FrictionModel {
    /// 从轮胎档案与名义载荷构造摩擦本构，并扫描解析刷子形状峰值。
    ///
    /// 扫描区间 `φ∈[0,4]`，步长 `0.002`，与旧 `BrushTire::new` 完全一致；
    /// 归一化后 `μ_peak` 就是实际峰值抓地。
    pub fn from_profile(profile: &TireProfile, nominal_fz: f32) -> Self {
        let mut model = Self {
            profile: *profile,
            nominal_fz,
            shape_peak: 1.0,
            shape_peak_phi: 0.0,
            shape_peak_lat: 1.0,
            shape_peak_phi_lat: 0.0,
        };

        let mut best = (0.0f32, 0.0f32);
        let mut phi = 0.0f32;
        while phi <= 4.0 {
            let f = model.analytic_shape(phi);
            if f > best.1 {
                best = (phi, f);
            }
            phi += 0.002;
        }
        model.shape_peak_phi = best.0;
        model.shape_peak = best.1.max(1e-6);

        let mut best_lat = (0.0f32, 0.0f32);
        let mut phi = 0.0f32;
        while phi <= 4.0 {
            let f = model.analytic_shape_lat(phi);
            if f > best_lat.1 {
                best_lat = (phi, f);
            }
            phi += 0.002;
        }
        model.shape_peak_phi_lat = best_lat.0;
        model.shape_peak_lat = best_lat.1.max(1e-6);
        model
    }

    /// Stribeck 摩擦衰减因子（纵向）：`fade = 1 - drop·min(φ/φ_fade, 1)²`。
    pub fn fade_long(&self, phi: f32) -> f32 {
        use TireClass::*;
        let (drop, phi_fade) = match self.profile.class {
            Slick => (0.13, 1.6),
            SemiSlick => (0.17, 1.6),
            PerformanceStreet => (0.21, 1.6),
            Street => (0.25, 1.6),
            Rally => (0.18, 1.6),
            OffRoad => (0.14, 1.6),
            Small => (0.20, 1.6),
        };
        let x = (phi / phi_fade).clamp(0.0, 1.0);
        1.0 - drop * x * x
    }

    /// Stribeck 摩擦衰减因子（侧向）：比纵向衰减更深、更晚。
    pub fn fade_lat(&self, phi: f32) -> f32 {
        use TireClass::*;
        let (drop, phi_fade) = match self.profile.class {
            Slick => (0.16, 1.8),
            SemiSlick => (0.20, 1.8),
            PerformanceStreet => (0.24, 1.8),
            Street => (0.28, 1.8),
            Rally => (0.21, 1.8),
            OffRoad => (0.17, 1.8),
            Small => (0.23, 1.8),
        };
        let x = (phi / phi_fade).clamp(0.0, 1.0);
        1.0 - drop * x * x
    }

    /// 二维稳态刷子纯轴向形状（未归一化），返回 `F/(μ·Fz)`。
    pub fn analytic_shape(&self, phi: f32) -> f32 {
        self.pure_brush_shape(phi, self.fade_long(phi.max(0.0)))
    }

    /// 侧向解析形状（未归一化）。
    pub fn analytic_shape_lat(&self, phi: f32) -> f32 {
        self.pure_brush_shape(phi, self.fade_lat(phi.max(0.0)))
    }

    /// 单轴二维刷子积分（纯纵向/纯侧向共享）。
    pub fn pure_brush_shape(&self, phi: f32, fade: f32) -> f32 {
        if !phi.is_finite() || phi <= 0.0 {
            return 0.0;
        }
        let k = 2.0 * phi;
        let fade = fade.clamp(1e-4, 1.0);
        let big_k = k / fade;
        if big_k >= 2.0 {
            return k / big_k; // 整条印迹滑动：fade
        }
        let i_stuck = 0.375 * (2.0 - big_k) * (2.0 - big_k);
        let i_slide = 0.75 * big_k * big_k - 0.25 * big_k * big_k * big_k;
        k * (i_stuck + i_slide / big_k)
    }

    /// 归一化纵向形状：峰值归一化到 1.0 的 `F/(μ·Fz)`。
    pub fn normalized_shape(&self, phi: f32) -> f32 {
        (self.analytic_shape(phi.max(0.0)) / self.shape_peak).clamp(0.0, 1.0)
    }

    /// 侧向归一化形状（独立峰值/衰减）。
    pub fn normalized_shape_lat(&self, phi: f32) -> f32 {
        (self.analytic_shape_lat(phi.max(0.0)) / self.shape_peak_lat).clamp(0.0, 1.0)
    }

    /// 带 camber 修正的侧向峰值 μ 比例（含 `lat_mu_scale` 与 1.2 上限）。
    ///
    /// 滑移侧向力与摩擦椭圆裁剪必须共用这一函数，保证椭圆一致。
    pub fn lat_mu_with_camber(&self, camber_rad: f32) -> f32 {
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

    /// 载荷修正后的有效 μ：`μ_eff = μ_peak·(Fz/Fz_nom)^-k`。
    pub fn mu_for_load(&self, fz: f32) -> f32 {
        let ratio = (fz.max(1.0) / self.nominal_fz.max(1.0)).max(0.05);
        self.profile.mu_peak * ratio.powf(-self.profile.load_sensitivity)
    }

    /// 解析稳态形状的 camber thrust 系数。
    #[inline]
    pub fn camber_thrust_coeff(&self) -> f32 {
        self.profile.camber_thrust_coeff
    }

    /// 各向异性摩擦椭圆裁剪（整轮最终裁剪点）。
    pub fn clip_ellipse(&self, fx: f32, fy: f32, f_max: f32, f_max_lat: f32) -> (f32, f32) {
        let fx_norm = fx / f_max.max(1e-9);
        let fy_norm = fy / f_max_lat.max(1e-9);
        let r = fx_norm.hypot(fy_norm);
        if r > 1.0 { (fx / r, fy / r) } else { (fx, fy) }
    }

    /// 局部刷毛单元的黏着/滑移 return mapping：把试探力投影到局部摩擦上限。
    ///
    /// 契约：输入试探力 `trial_fx/trial_fy`（N）与局部 x/y 椭圆上限
    /// `lim_x/lim_y`（N）；返回**仍满足 `|f|<=lim` 的力**。任一轴上限为 0 时
    /// 该轴力清零、另一轴独立限幅（不会把整站清零）。
    pub fn project_local(
        &self,
        trial_fx: f32,
        trial_fy: f32,
        lim_x: f32,
        lim_y: f32,
    ) -> (f32, f32) {
        if lim_x > 1e-12 && lim_y > 1e-12 {
            let nx = trial_fx / lim_x;
            let ny = trial_fy / lim_y;
            let r = nx.hypot(ny);
            if r > 1.0 {
                let inv = 1.0 / r;
                (trial_fx * inv, trial_fy * inv)
            } else {
                (trial_fx, trial_fy)
            }
        } else if lim_x > 1e-12 {
            (trial_fx.clamp(-lim_x, lim_x), 0.0)
        } else if lim_y > 1e-12 {
            (0.0, trial_fy.clamp(-lim_y, lim_y))
        } else {
            (0.0, 0.0)
        }
    }
}
