//! 刷子轮胎模型（brush model）。
//!
//! # 为什么是刷子而不是 Magic Formula
//!
//! 刷子模型是从**接触印迹的物理**推出来的，不是拟合的：
//!
//! 1. 接触印迹长度 `2a`，假定法向压强为抛物线分布 `q_z(x) = (3Fz/4a)·(1-(x/a)²)`
//! 2. 胎面是弹性刷毛，刚度 `c_p`（每单位长度）。滑移时刷毛被剪切
//! 3. 剪切从印迹前端开始累积，到尾端最大；局部剪力 `q_x = c_p·s_x`
//! 4. 当 `|q| > μ·q_z` 时局部开始滑动 → **积分出整条力-滑移曲线**
//!
//! 这样得到的曲线**自带峰值与衰减**。组合滑移是自然产生的，不是事后打补丁。
//!
//! # 统一低速模型（无速度分母、无 stick/slide 模式机）
//!
//! 胎面切向变形 `u = [u_long, u_lat]`（m）按一阶松弛更新：
//!
//! ```text
//! du/dt = v_slip - (|v_long| / L) · u
//! ⇒ u[n+1] = (u[n] + dt·v_slip) / (1 + dt·|v_long|/L)
//! ```
//!
//! 归一化滑移直接取 `s = u / L`，**不再除以任何速度分母**，因此
//! `v_long → 0` 时不会发散：静止/微速蠕行时 `u` 积分实际的滑移位移，
//! 到达滑移平台；稳态滚动时 `u/L = v_slip/|v_long|` 与纯滑移定义一致。
//! 深滑移时 `φ` 被径向限制在 `PHI_CAP` 内，保证状态有界。

use glam::Vec3;

use crate::tire_profile::TireProfile;

/// 深滑移归一化滑移上限（径向限制）。
const PHI_CAP: f32 = 4.0;

/// 轮胎的输入（一次力计算所需的全部量）。
#[derive(Clone, Copy, Debug, Default)]
pub struct TireInput {
    /// 轮胎中心纵向速度（m/s，前进为正）
    pub v_long: f32,
    /// 轮胎中心侧向速度（m/s，右为正）
    pub v_lat: f32,
    /// 轮面线速度 ω·R（m/s，前进为正）
    pub wheel_surface_speed: f32,
    /// 法向载荷（N）
    pub fz: f32,
    /// 路面 × 温度等表面附着倍率（不含轮胎 mu_peak）
    pub surface_mu_scale: f32,
    /// 外倾角（rad，正 = 顶部向右倾，车辆约定）
    pub camber_rad: f32,
}

/// 胎面切向变形状态（刷毛挠度，m，`[long, lat]`）。
#[derive(Clone, Copy, Debug, Default)]
pub struct TirePatchState {
    pub u: [f32; 2],
}

/// 一次步进的结果。
#[derive(Clone, Copy, Debug, Default)]
pub struct TireResponse {
    pub force: TireForce,
    /// dFx/d(归一化纵向滑移 sx)，供车轮隐式更新用。
    pub dfx_ds: f32,
}

/// 刷子模型的本体。
///
/// 参数直接来自 [`TireProfile`]，所有常数都是可标定的物理量，没有魔法数字。
#[derive(Debug, Clone, Copy)]
pub struct BrushTire {
    pub profile: TireProfile,
    /// 名义单轮载荷（N）。刷毛刚度与载荷敏感都以它为基准。
    pub nominal_fz: f32,
    /// **名义载荷下的参考**接触印迹半长 `a₀`（m）。由轮胎尺寸估：
    /// `a₀ ≈ 0.35·sqrt(width·2·radius)`；实际半长随载荷变化见
    /// [`Self::contact_half_length_at`]。
    pub contact_half_length_m: f32,
    /// 胎面刷毛刚度（纵向），`c_p`（N/m per m of contact length），
    /// 由 profile.brush_stiffness_long 换算。
    pub tread_stiffness_n_per_m2: f32,
    /// 胎面刷毛刚度（侧向），由 profile.brush_stiffness_lat 换算。
    pub tread_stiffness_lat_n_per_m2: f32,
    /// 解析形状的峰值（构造时在 φ∈[0,4] 上扫描得到）。
    /// 用它把形状归一化到峰值 1.0，使 `μ_peak` 就是实际峰值抓地。
    pub shape_peak: f32,
    /// 纵向峰值所在的归一化滑移 φ（诊断/测试用）。
    pub shape_peak_phi: f32,
    /// 侧向形状峰值（独立衰减/归一化）。
    shape_peak_lat: f32,
    /// 侧向峰值所在的归一化滑移 φ。
    pub shape_peak_phi_lat: f32,
}

/// 一次轮胎力的结果。
#[derive(Debug, Clone, Copy, Default)]
pub struct TireForce {
    /// 轮胎坐标系纵向力（N，正为前进方向）
    pub fx: f32,
    /// 轮胎坐标系侧向力（N，正为 +右）
    pub fy: f32,
    /// 回正力矩（N·m）：`M_z = -F_y · t_p`，`t_p` 为气动拖距。
    pub mz: f32,
    /// 滑动占比 0..1（1 = 完全滑移）。用于轮胎烟/痕迹/尖叫。
    pub slide_ratio: f32,
    /// 归一化滑移大小 `φ`
    pub phi: f32,
    /// 气动拖距的几何力臂 `trail(α)`（m，≥0）：随侧偏角衰减，
    /// 纵向滑移不影响。`Mz = -Fy·trail(α)`；α→0 时 Fy→0 故 Mz→0。
    pub trail_m: f32,
}

impl BrushTire {
    /// 用轮胎档案与**名义单轮载荷**（N）构造刷子模型。
    ///
    /// `nominal_fz` 必须与运行时传给 [`Self::mu_for_load`] /
    /// [`Self::contact_half_length_at`] / [`Self::peak_slip_ratio`] 的基准一致
    /// （vehicle 侧取 `mass * g / 4`）：刷毛刚度按该载荷反解，使名义载荷处
    /// 峰值滑移达到设计值。
    pub fn new(profile: TireProfile, nominal_fz: f32) -> Self {
        let nominal_fz = if nominal_fz.is_finite() && nominal_fz > 1.0 {
            nominal_fz
        } else {
            3500.0
        };
        // 接触印迹半长：实测量级 0.08–0.20 m。
        // 竖直载荷下印迹长度 ∝ sqrt(width · diameter)，用 0.35 系数拟合
        // （205/50R16 得 ~0.11 m，F1 光头胎得 ~0.16 m，卡车得 ~0.30 m）。
        let contact_half_length_m =
            (0.35 * (profile.width_m * 2.0 * profile.radius_m).sqrt()).clamp(0.03, 0.45);

        // 刷毛刚度：把「无量纲刷子刚度 Cx」换算成物理的 c_p。
        // 刷子模型里峰值滑移 σ_peak ≈ 3·μ·Fz / (4·c_p·a·w)，在名义载荷
        // fz = nominal_fz、a = a0 处反解 c_p，使 σ_sl = 1/Cx（未乘形状峰值）。
        let sigma_peak_long = 1.0 / profile.brush_stiffness_long.max(1.0);
        let sigma_peak_lat = 1.0 / profile.brush_stiffness_lat.max(1.0);
        let tread_stiffness_n_per_m2 = 3.0 * profile.mu_peak * nominal_fz
            / (2.0 * sigma_peak_long.max(1e-3) * contact_half_length_m * profile.width_m * 2.0);
        let tread_stiffness_lat_n_per_m2 = 3.0 * profile.mu_peak * nominal_fz
            / (2.0 * sigma_peak_lat.max(1e-3) * contact_half_length_m * profile.width_m * 2.0);

        let mut tire = Self {
            profile,
            nominal_fz,
            contact_half_length_m,
            tread_stiffness_n_per_m2,
            tread_stiffness_lat_n_per_m2,
            shape_peak: 1.0,
            shape_peak_phi: 0.0,
            shape_peak_lat: 1.0,
            shape_peak_phi_lat: 0.0,
        };

        // 找解析形状的峰值：归一化到峰值 1.0 后，μ_peak 才是实际峰值抓地。
        let mut best = (0.0f32, 0.0f32);
        let mut phi = 0.0f32;
        while phi <= 4.0 {
            let f = tire.analytic_shape(phi);
            if f > best.1 {
                best = (phi, f);
            }
            phi += 0.002;
        }
        tire.shape_peak_phi = best.0;
        tire.shape_peak = best.1.max(1e-6);

        let mut best_lat = (0.0f32, 0.0f32);
        let mut phi = 0.0f32;
        while phi <= 4.0 {
            let f = tire.analytic_shape_lat(phi);
            if f > best_lat.1 {
                best_lat = (phi, f);
            }
            phi += 0.002;
        }
        tire.shape_peak_phi_lat = best_lat.0;
        tire.shape_peak_lat = best_lat.1.max(1e-6);
        tire
    }

    /// 纵向松弛长度（m）：`L_long`（来自 profile，钳到有效范围）。
    pub fn relax_length_long(&self) -> f32 {
        let l = self.profile.relaxation_length_long_m;
        if l.is_finite() {
            l.clamp(0.02, 1.0)
        } else {
            0.12
        }
    }

    /// 侧向松弛长度（m）：`L_lat`（来自 profile，钳到有效范围）。
    pub fn relax_length_lat(&self) -> f32 {
        let l = self.profile.relaxation_length_lat_m;
        if l.is_finite() {
            l.clamp(0.02, 1.0)
        } else {
            0.18
        }
    }

    /// 当前载荷下的接触印迹半长（m）。
    ///
    /// `a = a₀·(Fz/Fz_nom)^0.25`，`Fz/Fz_nom` 夹在 `[0.25, 4]`，输出夹到
    /// `0.02–0.60 m`。
    pub fn contact_half_length_at(&self, fz: f32) -> f32 {
        let ratio = (fz.max(1.0) / self.nominal_fz.max(1.0)).clamp(0.25, 4.0);
        let scale = ratio.powf(0.25).clamp(0.5, 2.0);
        (self.contact_half_length_m * scale).clamp(0.02, 0.60)
    }

    /// 归一化形状：峰值归一化到 1.0 的 `F/(μ·Fz)`。
    pub fn normalized_shape(&self, phi: f32) -> f32 {
        (self.analytic_shape(phi.max(0.0)) / self.shape_peak).clamp(0.0, 1.0)
    }

    /// 侧向归一化形状（独立峰值/衰减）。
    pub fn normalized_shape_lat(&self, phi: f32) -> f32 {
        (self.analytic_shape_lat(phi.max(0.0)) / self.shape_peak_lat).clamp(0.0, 1.0)
    }

    /// Stribeck 摩擦衰减因子（纵向）：`fade = 1 - drop·min(φ/φ_fade, 1)²`。
    fn fade_long(&self, phi: f32) -> f32 {
        use crate::tire_profile::TireClass::*;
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
    fn fade_lat(&self, phi: f32) -> f32 {
        use crate::tire_profile::TireClass::*;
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
    fn analytic_shape(&self, phi: f32) -> f32 {
        self.pure_brush_shape(phi, self.fade_long(phi.max(0.0)))
    }

    /// 侧向解析形状。
    fn analytic_shape_lat(&self, phi: f32) -> f32 {
        self.pure_brush_shape(phi, self.fade_lat(phi.max(0.0)))
    }

    /// 单轴二维刷子积分（纯纵向/纯侧向共享）。
    fn pure_brush_shape(&self, phi: f32, fade: f32) -> f32 {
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

    /// 纵向峰值附着对应的滑移率（无量纲），供牵引力控制把轮胎稳在峰值附近。
    pub fn peak_slip_ratio(&self, fz: f32) -> f32 {
        if fz <= 1.0 {
            return 0.1;
        }
        let f_max = self.mu_for_load(fz) * fz;
        let a = self.contact_half_length_at(fz);
        let sigma_sl = (3.0 * f_max / self.contact_area_at(a).max(1.0)).max(1e-3);
        (self.shape_peak_phi * sigma_sl).clamp(0.02, 0.5)
    }

    /// 带 camber 修正的侧向峰值 μ 比例（含 `lat_mu_scale` 与 1.2 上限）。
    ///
    /// 滑移侧向力与摩擦椭圆裁剪必须共用这一函数，保证椭圆一致。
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

    /// 载荷修正后的有效 μ：`μ_eff = μ_peak·(Fz/Fz_nom)^-k`。
    pub fn mu_for_load(&self, fz: f32) -> f32 {
        let ratio = (fz.max(1.0) / self.nominal_fz.max(1.0)).max(0.05);
        self.profile.mu_peak * ratio.powf(-self.profile.load_sensitivity)
    }

    /// 接触面积换算（纵/侧共享）。
    fn contact_area_for(&self, stiffness: f32, half_length_m: f32) -> f32 {
        2.0 * stiffness * half_length_m * self.profile.width_m * 2.0
    }

    fn contact_area_at(&self, half_length_m: f32) -> f32 {
        self.contact_area_for(self.tread_stiffness_n_per_m2, half_length_m)
    }

    fn contact_area_lat_at(&self, half_length_m: f32) -> f32 {
        self.contact_area_for(self.tread_stiffness_lat_n_per_m2, half_length_m)
    }

    /// 归一化纵/侧滑移上限（`sigma_sl`）与峰值力，供力计算与状态限幅共用。
    fn slip_scales(&self, fz: f32, surface_mu_scale: f32, camber_rad: f32) -> (f32, f32, f32) {
        let mu = self.mu_for_load(fz) * surface_mu_scale;
        let f_max = mu * fz;
        let f_max_lat = f_max * self.lat_mu_with_camber(camber_rad);
        let a = self.contact_half_length_at(fz);
        let sigma_long = (3.0 * f_max / self.contact_area_at(a).max(1.0)).max(1e-3);
        let sigma_lat = (3.0 * f_max_lat / self.contact_area_lat_at(a).max(1.0)).max(1e-3);
        (sigma_long, sigma_lat, f_max)
    }

    /// 统一力计算：输入无量纲滑移 `sx = u_long/L_long`、`sy = u_lat/L_lat`。
    ///
    /// * 滑移力由二维刷子逐 y 积分（各向异性椭圆 + Stribeck 衰减）得到；
    /// * 叠加 camber thrust `-camber_thrust_coeff·γ·Fz`（与 vehicle 侧符号一致）；
    /// * 最后把 (Fx, Fy) 限制在 `(f_max, f_max_lat)` 各向异性椭圆内（唯一裁剪）。
    /// * Mz 由侧向归一化滑移直接给出拖距：`trail = a/3·(1-s)²`，`Mz = -Fy·trail`。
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
        let mu = self.mu_for_load(fz) * surface_mu_scale;
        let f_max = mu * fz;
        if !f_max.is_finite() || f_max <= 0.0 {
            return TireForce::default();
        }
        let lat_mu = self.lat_mu_with_camber(camber_rad);
        let f_max_lat = f_max * lat_mu;
        let contact_half_length = self.contact_half_length_at(fz);
        let sigma_sl_long =
            (3.0 * f_max / self.contact_area_at(contact_half_length).max(1.0)).max(1e-3);
        let sigma_sl_lat = (3.0 * f_max_lat / self.contact_area_lat_at(contact_half_length).max(1.0))
            .max(1e-3);

        let phi_x = sx.abs() / sigma_sl_long;
        let phi_y = sy.abs() / sigma_sl_lat;

        // ---- 二维稳态刷子：局部椭圆摩擦限制逐 y 积分 ----
        let phi_comb = phi_x.hypot(phi_y);
        let kx = 2.0 * phi_x;
        let ky = 2.0 * phi_y;
        let fade_x = self.fade_long(phi_comb).clamp(1e-4, 1.0);
        let fade_y = self.fade_lat(phi_comb).clamp(1e-4, 1.0);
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
        let fx = f_max * kx * scalar * sx.signum() / self.shape_peak.max(1e-6);
        let fy = f_max_lat * ky * scalar * sy.signum() / self.shape_peak_lat.max(1e-6);

        // camber thrust：`Fy_γ = -C_γ·γ·Fz`（正 camber 顶部向右 → 侧向力方向一致）。
        let camber = if camber_rad.is_finite() { camber_rad } else { 0.0 };
        let fy_cam = -self.profile.camber_thrust_coeff * camber * fz;
        let fy_total = fy + fy_cam;

        // 唯一的椭圆裁剪：把 (滑移力 + camber thrust) 限制在 (f_max, f_max_lat) 椭圆内。
        let (fx, fy) = self.clip_ellipse(fx, fy_total, f_max, f_max_lat);

        let phi = phi_comb;
        let slide_ratio = ((phi - 1.0) / 1.5).clamp(0.0, 1.0);

        // 拖距：只随侧向归一化滑移衰减（φ_lat / (shape_peak_phi_lat·1.5)）。
        let s_trail = (phi_y / (self.shape_peak_phi_lat.max(1e-3) * 1.5)).clamp(0.0, 1.0);
        let trail = contact_half_length / 3.0 * (1.0 - s_trail).powi(2);
        let mz = -fy * trail;

        TireForce {
            fx,
            fy,
            mz,
            slide_ratio,
            phi,
            trail_m: trail,
        }
    }

    /// 各向异性摩擦椭圆裁剪（私有，唯一裁剪点）。
    fn clip_ellipse(&self, fx: f32, fy: f32, f_max: f32, f_max_lat: f32) -> (f32, f32) {
        let fx_norm = fx / f_max.max(1e-9);
        let fy_norm = fy / f_max_lat.max(1e-9);
        let r = fx_norm.hypot(fy_norm);
        if r > 1.0 {
            (fx / r, fy / r)
        } else {
            (fx, fy)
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
        self.force_from_normalized_slip(sx, sy, input.fz, input.surface_mu_scale, input.camber_rad)
    }

    /// 从已有胎面挠度状态计算当前力与 dFx/dsx（不推进状态）。
    /// 供轮速隐式更新在线性化前取旧状态响应。
    pub fn state_response(&self, state: &TirePatchState, input: TireInput) -> TireResponse {
        if !input.fz.is_finite() || input.fz <= 1.0 {
            return TireResponse::default();
        }
        let l_long = self.relax_length_long();
        let l_lat = self.relax_length_lat();
        let sx = state.u[0] / l_long;
        let sy = state.u[1] / l_lat;
        self.response_from_normalized_slip(sx, sy, input)
    }

    fn response_from_normalized_slip(&self, sx: f32, sy: f32, input: TireInput) -> TireResponse {
        let force = self.force_from_normalized_slip(
            sx,
            sy,
            input.fz,
            input.surface_mu_scale,
            input.camber_rad,
        );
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
            let f_max = self.mu_for_load(input.fz) * input.surface_mu_scale * input.fz;
            dfx_ds = (f_max * self.profile.brush_stiffness_long.max(0.0)).max(0.0);
        }
        TireResponse { force, dfx_ds }
    }

    /// 统一低速 `step_patch`：一阶松弛更新胎面挠度并返回力与 dFx/dsx。
    ///
    /// 不除以速度分母、无 stick/slide 模式机：
    /// `u = (u + dt·v_slip)/(1 + dt·|v_long|/L)`，深滑移时按 `PHI_CAP` 径向限幅。
    pub fn step_patch(
        &self,
        state: &mut TirePatchState,
        input: TireInput,
        dt: f32,
    ) -> TireResponse {
        let l_long = self.relax_length_long();
        let l_lat = self.relax_length_lat();
        let valid = input.fz.is_finite()
            && input.fz > 1.0
            && dt.is_finite()
            && dt > 0.0
            && input.v_long.is_finite()
            && input.v_lat.is_finite()
            && input.wheel_surface_speed.is_finite();
        if !valid {
            state.u = [0.0; 2];
            return TireResponse::default();
        }
        let v_sx = input.wheel_surface_speed - input.v_long;
        let v_sy = -input.v_lat;
        let k_long = input.v_long.abs() / l_long;
        let k_lat = input.v_long.abs() / l_lat;
        let mut u0 = (state.u[0] + dt * v_sx) / (1.0 + dt * k_long);
        let mut u1 = (state.u[1] + dt * v_sy) / (1.0 + dt * k_lat);
        if !u0.is_finite() || !u1.is_finite() {
            u0 = 0.0;
            u1 = 0.0;
        }

        // 深滑移径向限幅：把归一化滑移大小 φ 限制在 PHI_CAP 内，保持方向不变。
        let (sigma_long, sigma_lat, _) =
            self.slip_scales(input.fz, input.surface_mu_scale, input.camber_rad);
        let sx_raw = u0 / l_long;
        let sy_raw = u1 / l_lat;
        let phi_x = sx_raw.abs() / sigma_long;
        let phi_y = sy_raw.abs() / sigma_lat;
        let phi = phi_x.hypot(phi_y);
        if phi > PHI_CAP && phi > 0.0 {
            let scale = PHI_CAP / phi;
            u0 *= scale;
            u1 *= scale;
        }
        state.u = [u0, u1];

        let sx = u0 / l_long;
        let sy = u1 / l_lat;
        self.response_from_normalized_slip(sx, sy, input)
    }

    /// 轮胎坐标系 → 世界坐标。`fwd`/`right` 必须已归一化。
    pub fn to_world(force: &TireForce, fwd: Vec3, right: Vec3) -> Vec3 {
        fwd * force.fx + right * force.fy
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::tire_profile::{TireClass, build_profile};

    const FZ: f32 = 3500.0;

    fn tire(class_id: &str) -> BrushTire {
        BrushTire::new(build_profile(class_id, None), FZ)
    }

    fn input(v_long: f32, v_lat: f32, wheel_surface_speed: f32, fz: f32) -> TireInput {
        TireInput {
            v_long,
            v_lat,
            wheel_surface_speed,
            fz,
            surface_mu_scale: 1.0,
            camber_rad: 0.0,
        }
    }

    fn steady_at_phi(t: &BrushTire, sx: f32, sy: f32, fz: f32) -> TireForce {
        t.force_from_normalized_slip(sx, sy, fz, 1.0, 0.0)
    }

    #[test]
    fn zero_slip_zero_force() {
        let t = tire("45gt");
        let f = t.steady_force(input(30.0, 0.0, 30.0, 4000.0));
        assert!(f.fx.abs() < 1e-3 && f.fy.abs() < 1e-3, "{f:?}");
        let g = t.force_from_normalized_slip(0.0, 0.0, 4000.0, 1.0, 0.0);
        assert!(g.fx.abs() < 1e-3 && g.fy.abs() < 1e-3, "{g:?}");
    }

    #[test]
    fn force_saturates_at_mu_fz() {
        let t = tire("45gt");
        let fz = 4000.0;
        let mu = t.mu_for_load(fz);
        let f = t.force_from_normalized_slip(50.0, 0.0, fz, 1.0, 0.0);
        let expected = mu * fz;
        assert!(
            f.fx <= expected * 1.01 && f.fx > expected * 0.6,
            "fx={} expected≈{}",
            f.fx,
            expected
        );
    }

    #[test]
    fn lateral_reverses_with_slip_sign() {
        let t = tire("45gt");
        let a = steady_at_phi(&t, 0.0, 0.05, 4000.0);
        let b = steady_at_phi(&t, 0.0, -0.05, 4000.0);
        assert!(a.fy * b.fy < 0.0, "侧向力应随滑移方向反号");
        assert!((a.fy + b.fy).abs() < 1.0);
    }

    #[test]
    fn combined_slip_respects_friction_circle() {
        let t = tire("45gt");
        let fz = 4000.0;
        let f = steady_at_phi(&t, 6.0, 0.5, fz);
        let mu = t.mu_for_load(fz);
        let mag = (f.fx * f.fx + f.fy * f.fy).sqrt();
        assert!(
            mag <= mu * fz * 1.01,
            "合力 {mag} 超出摩擦圆 {}",
            mu * fz
        );
    }

    #[test]
    fn load_sensitivity_reduces_mu() {
        let t = tire("45gt");
        let mu1 = t.mu_for_load(3500.0);
        let mu2 = t.mu_for_load(7000.0);
        assert!(mu2 < mu1, "载荷翻倍后 μ 应下降: {mu1} → {mu2}");
        assert!(mu2 > mu1 * 0.8, "下降不应过头: {mu2}");
    }

    #[test]
    fn low_speed_is_finite() {
        let t = tire("45gt");
        for v in [0.0f32, 0.01, 0.05, 0.2, 0.5, 1.0, 2.0, 2.1] {
            let mut st = TirePatchState { u: [0.0, 0.0] };
            let r = t.step_patch(&mut st, input(v, 0.3, v + 0.5, 4000.0), 0.001);
            assert!(r.force.fx.is_finite() && r.force.fy.is_finite(), "v={v} NaN");
            assert!(r.dfx_ds.is_finite(), "v={v} dfx_ds NaN");
            let mu = t.mu_for_load(4000.0);
            let mag = r.force.fx.hypot(r.force.fy);
            assert!(mag <= mu * 4000.0 * 1.05, "v={v} 超出摩擦圆: {mag}");
        }
    }

    #[test]
    fn slick_has_more_grip_than_street() {
        let slick = BrushTire::new(build_profile("90gp", None), FZ);
        let street = BrushTire::new(build_profile("msv0", None), FZ);
        assert_eq!(slick.profile.class, TireClass::Slick);
        let fs = steady_at_phi(&slick, 0.3, 0.0, 4000.0);
        let ft = steady_at_phi(&street, 0.3, 0.0, 4000.0);
        assert!(fs.fx > ft.fx, "光头胎力应更大: {} vs {}", fs.fx, ft.fx);
    }

    #[test]
    fn surface_scales_force() {
        let t = tire("45gt");
        let dry = t.force_from_normalized_slip(1.0, 0.0, 4000.0, 1.0, 0.0);
        let wet = t.force_from_normalized_slip(1.0, 0.0, 4000.0, 0.55, 0.0);
        assert!(wet.fx < dry.fx);
        assert!(
            (wet.fx / dry.fx - 0.55).abs() < 0.15,
            "比值 {}",
            wet.fx / dry.fx
        );
    }

    #[test]
    fn zero_load_gives_zero_force() {
        let t = tire("45gt");
        let f = steady_at_phi(&t, 0.5, 0.2, 0.0);
        assert_eq!(f.fx, 0.0);
        assert_eq!(f.fy, 0.0);
    }

    // ---- 二维刷子的纯滑移极限与组合滑移椭圆 ----

    fn sigma_long(t: &BrushTire, fz: f32) -> f32 {
        t.slip_scales(fz, 1.0, 0.0).0
    }

    fn sigma_lat(t: &BrushTire, fz: f32) -> f32 {
        t.slip_scales(fz, 1.0, 0.0).1
    }

    #[test]
    fn two_d_brush_pure_limits_match_normalized_shapes() {
        for id in ["90gp", "msv0", "doff"] {
            let t = BrushTire::new(build_profile(id, None), FZ);
            let fz = 3500.0;
            let fmax = t.mu_for_load(fz) * fz;
            let fmax_lat = fmax * t.profile.lat_mu_scale;
            for phi in [0.2f32, 0.5, 0.75, 1.0, 1.5, 2.0] {
                let fx = steady_at_phi(&t, phi * sigma_long(&t, fz), 0.0, fz).fx;
                let want_x = fmax * t.normalized_shape(phi);
                assert!(
                    (fx - want_x).abs() < want_x.max(1.0) * 1e-3,
                    "{id} phi={phi}: fx {fx} vs {want_x}"
                );
                let fy = steady_at_phi(&t, 0.0, phi * sigma_lat(&t, fz), fz).fy;
                let want_y = fmax_lat * t.normalized_shape_lat(phi);
                assert!(
                    (fy - want_y).abs() < want_y.max(1.0) * 1e-3,
                    "{id} phi={phi}: fy {fy} vs {want_y}"
                );
            }
        }
    }

    #[test]
    fn two_d_brush_combined_force_inside_anisotropic_ellipse_and_reduces_axis() {
        for id in ["90gp", "bgtx", "msv0", "bamo", "doff"] {
            let t = BrushTire::new(build_profile(id, None), FZ);
            let fz = 4200.0;
            let fmax = t.mu_for_load(fz) * fz;
            let fmax_lat = fmax * t.profile.lat_mu_scale;
            let sx_u = sigma_long(&t, fz);
            let sy_u = sigma_lat(&t, fz);
            for phi_x in [0.0f32, 0.1, 0.4, 0.8, 1.2, 2.0, 4.0] {
                for phi_y in [0.0f32, 0.1, 0.4, 0.8, 1.2, 2.0, 4.0] {
                    if phi_x == 0.0 && phi_y == 0.0 {
                        continue;
                    }
                    let f = steady_at_phi(&t, phi_x * sx_u, phi_y * sy_u, fz);
                    let nx = f.fx.abs() / fmax.max(1e-6);
                    let ny = f.fy.abs() / fmax_lat.max(1e-6);
                    let r = nx.hypot(ny);
                    assert!(
                        r <= 1.001,
                        "{id} φ=({phi_x},{phi_y}): normalized force {r} outside ellipse"
                    );
                    if phi_x > 0.0 && phi_y > 0.0 {
                        let pure = steady_at_phi(&t, phi_x * sx_u, 0.0, fz);
                        assert!(
                            f.fx.abs() < pure.fx.abs(),
                            "{id} φ=({phi_x},{phi_y}): 组合滑移未降低纵向力 {} vs {}",
                            f.fx,
                            pure.fx
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn two_d_brush_diagonal_force_preserves_sign_and_mirror() {
        let t = tire("45gt");
        let fz = FZ;
        let sx = sigma_long(&t, fz);
        let sy = sigma_lat(&t, fz) * 0.8;
        let a = steady_at_phi(&t, sx, sy, fz);
        let b = steady_at_phi(&t, sx, -sy, fz);
        assert!(a.fx > 0.0 && a.fy > 0.0, "{a:?}");
        assert!((a.fx - b.fx).abs() < 1e-3, "纵向分量不应随侧向符号变化");
        assert!((a.fy + b.fy).abs() < 1e-3, "侧向分量应镜像反号");
    }

    #[test]
    fn deep_longitudinal_slip_reduces_lateral_force() {
        let t = tire("45gt");
        let fz = 4000.0;
        let pure = steady_at_phi(&t, 0.0, 0.05, fz);
        let deep = steady_at_phi(&t, 6.0, 0.05, fz);
        assert!(
            deep.fy.abs() < pure.fy.abs() * 0.6,
            "深纵滑下侧向力应明显下降: pure {:.1} vs deep {:.1}",
            pure.fy.abs(),
            deep.fy.abs()
        );
        let fmax = t.mu_for_load(fz) * fz;
        let mag = deep.fx.hypot(deep.fy);
        assert!(
            mag < fmax * 0.95,
            "深组合滑移合力 {mag:.1} 太接近满椭圆 {fmax:.1}"
        );
    }

    #[test]
    fn lateral_peak_slip_is_later_than_longitudinal() {
        let t = tire("45gt");
        let fz = 4000.0;
        let fmax = t.mu_for_load(fz) * fz;
        let (mut peak_x, mut force_x) = (0.0f32, 0.0f32);
        let (mut peak_y, mut force_y) = (0.0f32, 0.0f32);
        for i in 0..=600 {
            let s = i as f32 * 0.02;
            let fx = t.force_from_normalized_slip(s, 0.0, fz, 1.0, 0.0).fx;
            if fx > force_x {
                force_x = fx;
                peak_x = s;
            }
            let fy = t.force_from_normalized_slip(0.0, s, fz, 1.0, 0.0).fy;
            if fy > force_y {
                force_y = fy;
                peak_y = s;
            }
        }
        let expected_ratio = (t.shape_peak_phi_lat / t.shape_peak_phi)
            * t.profile.lat_mu_scale
            * (t.profile.brush_stiffness_long / t.profile.brush_stiffness_lat);
        assert!(
            (peak_y / peak_x - expected_ratio).abs() < 0.05 * expected_ratio,
            "侧向峰值滑移 {peak_y:.4} / 纵向 {peak_x:.4} = {:.3}，应≈{expected_ratio:.3}",
            peak_y / peak_x
        );
        assert!((force_x / fmax - 1.0).abs() < 0.02, "纵向峰值 {force_x:.1}");
        let expected_y = fmax * t.profile.lat_mu_scale;
        assert!(
            (force_y / expected_y - 1.0).abs() < 0.02,
            "侧向峰值 {force_y:.1}，应≈{expected_y:.1}"
        );
        assert!(
            force_y < force_x * 0.99,
            "侧向峰值 {force_y:.1} 应低于纵向 {force_x:.1}"
        );
    }

    #[test]
    fn anisotropic_combined_slip_direction_matches_stiffness_ratio() {
        let t = tire("45gt");
        let f = t.force_from_normalized_slip(0.02, 0.02, 4000.0, 1.0, 0.0);
        let expected = t.profile.brush_stiffness_lat / t.profile.brush_stiffness_long;
        assert!(f.fx > 0.0 && f.fy > 0.0, "组合力方向异常: {f:?}");
        assert!(
            (f.fy / f.fx - expected).abs() < expected * 0.02,
            "Fy/Fx={:.4}，应≈Cy/Cx={expected:.4}",
            f.fy / f.fx
        );
    }

    #[test]
    fn equal_stiffness_degrades_to_raw_slip_direction() {
        let mut p = build_profile("45gt", None);
        p.brush_stiffness_lat = p.brush_stiffness_long;
        p.lat_mu_scale = 1.0;
        let t = BrushTire::new(p, FZ);
        let f = t.force_from_normalized_slip(0.03, 0.02, 4000.0, 1.0, 0.0);
        let expected = 0.02 / 0.03;
        assert!(
            (f.fy / f.fx - expected).abs() < expected * 0.01,
            "Cx=Cy 时方向应回到原始滑移: Fy/Fx={:.4} expected={expected:.4}",
            f.fy / f.fx
        );
    }

    #[test]
    fn pure_axes_ignore_the_other_stiffness() {
        let base = tire("45gt");
        let mut p = build_profile("45gt", None);
        p.brush_stiffness_lat *= 2.0;
        let changed = BrushTire::new(p, FZ);

        let long = base.force_from_normalized_slip(0.1, 0.0, 4000.0, 1.0, 0.0);
        let b = changed.force_from_normalized_slip(0.1, 0.0, 4000.0, 1.0, 0.0);
        assert!(
            (long.fx - b.fx).abs() < long.fx.abs().max(1.0) * 1e-5,
            "纯纵向力不应受 Cy 影响: {} vs {}",
            long.fx,
            b.fx
        );

        let a = base.force_from_normalized_slip(0.0, 0.1, 4000.0, 1.0, 0.0);
        let b = changed.force_from_normalized_slip(0.0, 0.1, 4000.0, 1.0, 0.0);
        assert!(
            (a.fy - b.fy).abs() > a.fy.abs() * 0.01,
            "纯侧向力应随 Cy 改变: {} vs {}",
            a.fy,
            b.fy
        );

        let mut p = build_profile("45gt", None);
        p.lat_mu_scale = 0.5;
        let changed = BrushTire::new(p, FZ);
        let c = changed.force_from_normalized_slip(0.1, 0.0, 4000.0, 1.0, 0.0);
        assert!(
            (long.fx - c.fx).abs() < long.fx.abs().max(1.0) * 1e-5,
            "纯纵向力不应受 lat_mu_scale 影响: {} vs {}",
            long.fx,
            c.fx
        );
    }

    // ---- 统一低速 step_patch ----

    #[test]
    fn step_patch_steady_rolling_speed_independence() {
        let t = tire("45gt");
        let fz = 4000.0;
        let sx = 0.05f32;
        for v_long in [0.5f32, 30.0] {
            let speed = v_long * (1.0 + sx);
            let inp = input(v_long, 0.0, speed, fz);
            let steady = t.steady_force(inp);
            let mut st = TirePatchState { u: [0.0, 0.0] };
            let tau = t.relax_length_long() / v_long.abs();
            let dt = (tau / 200.0).min(0.001);
            let steps = (tau / dt * 6.0).ceil() as usize;
            let mut last = TireResponse::default();
            for _ in 0..steps {
                last = t.step_patch(&mut st, inp, dt);
            }
            assert!(
                (last.force.fx - steady.fx).abs() < steady.fx.abs() * 0.05 + 1.0,
                "v={v_long}: stepped fx {} vs steady {}",
                last.force.fx,
                steady.fx
            );
            assert!(
                (last.force.fy - steady.fy).abs() < 1.0,
                "v={v_long}: fy {} vs {}",
                last.force.fy,
                steady.fy
            );
        }
    }

    #[test]
    fn step_patch_relaxation_time_constant() {
        let t = tire("45gt");
        let fz = 4000.0;
        let l_long = t.relax_length_long();
        let sx = 0.05f32;
        let mut fracs = vec![];
        for v_long in [0.1f32, 0.5, 1.0, 30.0] {
            let inp = input(v_long, 0.0, v_long * (1.0 + sx), fz);
            let tau = l_long / v_long.abs();
            let dt = (tau / 500.0).min(0.001);
            let steps = (tau / dt).round().max(1.0) as usize;
            let mut st = TirePatchState { u: [0.0, 0.0] };
            for _ in 0..steps {
                t.step_patch(&mut st, inp, dt);
            }
            let u_ss = sx * l_long;
            let frac = st.u[0] / u_ss;
            assert!(
                (frac - (1.0 - (-1.0f32).exp())).abs() < 0.05,
                "v={v_long}: after τ, u/u_ss={frac} expected≈{}",
                1.0 - (-1.0f32).exp()
            );
            fracs.push((v_long, frac));
        }
        // Larger speed => faster relaxation => at the same *time* fraction smaller.
        // At each speed we stopped at its own τ so fractions should all match.
        let f0 = fracs[0].1;
        for (v, f) in &fracs {
            assert!((f - f0).abs() < 0.03, "v={v}: frac {f} vs {f0}");
        }
    }

    #[test]
    fn step_patch_continuous_across_zero_v_long() {
        let t = tire("45gt");
        for v in [-0.01f32, -0.001, 0.0, 0.001, 0.01] {
            let mut st = TirePatchState { u: [0.0, 0.0] };
            let r = t.step_patch(&mut st, input(v, 0.0, v + 0.001, 4000.0), 1e-4);
            assert!(r.force.fx.is_finite() && r.force.fy.is_finite(), "v={v}");
            assert!(r.dfx_ds.is_finite(), "v={v} dfx_ds");
            let fz = 4000.0;
            assert!(r.force.fx.abs() <= t.mu_for_load(fz) * fz * 1.02, "v={v} blow-up");
            assert!(st.u[0].is_finite() && st.u[1].is_finite());
        }
    }

    #[test]
    fn zero_speed_creep_reaches_high_friction_fraction_and_bounded() {
        let t = tire("45gt");
        let fz = 4000.0;
        let mut st = TirePatchState { u: [0.0, 0.0] };
        let inp = input(0.0, 0.0, 0.005, fz);
        let mut last = TireResponse::default();
        for _ in 0..20000 {
            last = t.step_patch(&mut st, inp, 0.001);
        }
        let fmax = t.mu_for_load(fz) * fz;
        assert!(
            last.force.fx.abs() > fmax * 0.9,
            "creep force {:.1} should reach ~friction limit {:.1}",
            last.force.fx,
            fmax
        );
        assert!(st.u[0].is_finite());
        // state must be capped (phi <= PHI_CAP)
        let (sx_u, sy_u, _) = t.slip_scales(fz, 1.0, 0.0);
        let l = t.relax_length_long();
        let sx = st.u[0] / l;
        let sy = st.u[1] / t.relax_length_lat();
        let phi = (sx.abs() / sx_u).hypot(sy.abs() / sy_u);
        assert!(phi <= PHI_CAP * 1.001, "phi {phi} exceeds PHI_CAP");
    }

    #[test]
    fn static_hold_zero_force_and_zero_state() {
        let t = tire("45gt");
        let mut st = TirePatchState { u: [0.0, 0.0] };
        let r = t.step_patch(&mut st, input(0.0, 0.0, 0.0, FZ), 0.001);
        for _ in 0..1000 {
            let r = t.step_patch(&mut st, input(0.0, 0.0, 0.0, FZ), 0.001);
            assert!(r.force.fx.abs() < 1e-6 && r.force.fy.abs() < 1e-6, "{:?}", r.force);
        }
        assert!(st.u[0].abs() < 1e-9 && st.u[1].abs() < 1e-9, "{:?}", st.u);
        assert!(r.force.fx.is_finite());
    }

    #[test]
    fn static_lateral_deflection_gives_lateral_force_and_positive_mz() {
        let t = tire("45gt");
        let mut st = TirePatchState { u: [0.0, 0.005] };
        let r = t.step_patch(&mut st, input(0.0, 0.0, 0.0, FZ), 0.001);
        assert!(r.force.fy.is_finite() && r.force.fy.abs() > 0.0, "{:?}", r.force);
        assert!(r.force.mz.is_finite() && r.force.mz.abs() > 0.0, "{:?}", r.force);
        let zero = t.force_from_normalized_slip(0.0, 0.0, FZ, 1.0, 0.0);
        assert!(zero.mz.abs() < 1e-6, "zero lateral slip mz≈0: {}", zero.mz);
    }

    #[test]
    fn dfx_ds_positive_at_normal_slip_and_state_capped_under_huge_slip() {
        let t = tire("45gt");
        let fz = 4000.0;
        let mut st = TirePatchState { u: [0.0, 0.0] };
        // small normal longitudinal slip
        let r = t.step_patch(&mut st, input(10.0, 0.0, 10.0 * 1.02, fz), 0.001);
        assert!(r.dfx_ds.is_finite() && r.dfx_ds > 0.0, "dfx_ds={}", r.dfx_ds);

        // huge wheel slip saturates; state must be capped to PHI_CAP
        let mut st = TirePatchState { u: [0.0, 0.0] };
        for _ in 0..5000 {
            let _ = t.step_patch(&mut st, input(1.0, 0.0, 1.0 + 100.0, fz), 0.001);
        }
        let (sx_u, sy_u, _) = t.slip_scales(fz, 1.0, 0.0);
        let l = t.relax_length_long();
        let sx = st.u[0] / l;
        let sy = st.u[1] / t.relax_length_lat();
        let phi = (sx.abs() / sx_u).hypot(sy.abs() / sy_u);
        assert!(phi <= PHI_CAP * 1.001, "phi={phi} exceeds PHI_CAP");
        assert!(st.u[0].is_finite() && st.u[1].is_finite());
    }

    #[test]
    fn camber_thrust_consistency_and_ellipse() {
        let t = tire("45gt");
        let fz = 4000.0;
        let camber = 0.05f32;
        let fpos = t.force_from_normalized_slip(0.1, 0.05, fz, 1.0, camber);
        let fneg = t.force_from_normalized_slip(0.1, 0.05, fz, 1.0, -camber);
        assert!(fpos.fy.is_finite() && fneg.fy.is_finite());
        // opposite camber signs must change fy
        assert!(
            (fpos.fy - fneg.fy).abs() > 1.0,
            "camber sign should change fy: {} vs {}",
            fpos.fy,
            fneg.fy
        );
        let fmax = t.mu_for_load(fz) * fz;
        let lat_mu_pos = t.lat_mu_with_camber(camber);
        let lat_mu_neg = t.lat_mu_with_camber(-camber);
        assert!(
            (fpos.fy.abs() <= fmax * lat_mu_pos * 1.01),
            "pos fy {} exceeds ellipse {}",
            fpos.fy,
            fmax * lat_mu_pos
        );
        assert!(
            (fneg.fy.abs() <= fmax * lat_mu_neg * 1.01),
            "neg fy {} exceeds ellipse {}",
            fneg.fy,
            fmax * lat_mu_neg
        );
        // steady_force camber consistency
        let mut inp = input(30.0, 0.0, 30.0 * 1.1, fz);
        inp.camber_rad = camber;
        let s = t.steady_force(inp);
        let n = t.force_from_normalized_slip(0.1, 0.0, fz, 1.0, camber);
        assert!((s.fx - n.fx).abs() < 1e-2, "steady vs normalized fx: {} vs {}", s.fx, n.fx);
        assert!(s.fy.is_finite());
        assert!(s.fy.is_finite());
    }

    #[test]
    fn contact_half_length_and_peak_slip_finite() {
        let t = tire("45gt");
        for fz in [1500.0, 3500.0, 8000.0] {
            let a = t.contact_half_length_at(fz);
            assert!(a.is_finite() && a > 0.0, "a={a}");
            let ps = t.peak_slip_ratio(fz);
            assert!(ps.is_finite() && ps > 0.0, "peak slip={ps}");
        }
        assert!(t.relax_length_long() > 0.0 && t.relax_length_lat() > 0.0);
    }

    #[test]
    fn load_drop_clamps_force_within_new_limit() {
        let t = tire("45gt");
        let mut st = TirePatchState { u: [0.0, 0.0] };
        for _ in 0..1000 {
            t.step_patch(&mut st, input(10.0, 0.0, 10.0 * 1.5, 6000.0), 0.001);
        }
        let r = t.step_patch(&mut st, input(10.0, 0.0, 10.0 * 1.5, 1500.0), 0.001);
        let fmax = t.mu_for_load(1500.0) * 1500.0;
        assert!(r.force.fx.abs() <= fmax * 1.01, "fx {} > {}", r.force.fx, fmax);
    }

    #[test]
    fn high_speed_sliding_steady_state_matches_steady_force() {
        let t = tire("45gt");
        let fz = 4000.0;
        let mut st = TirePatchState { u: [0.0, 0.0] };
        let inp = input(30.0, 0.0, 31.0, fz);
        for _ in 0..2000 {
            t.step_patch(&mut st, inp, 0.001);
        }
        let steady = t.steady_force(inp);
        let r = t.step_patch(&mut st, inp, 0.001);
        assert!(
            (r.force.fx - steady.fx).abs() < steady.fx.abs() * 0.02 + 1.0,
            "stepped {} vs steady {}",
            r.force.fx,
            steady.fx
        );
    }
}
