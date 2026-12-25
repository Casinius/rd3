//! 刷子轮胎模型（brush model）+ TMeasy 低速域处理。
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
//! 这样得到的曲线**自带峰值与衰减**。纵向/侧向各有峰值滑移阈值、峰值力和
//! 峰值后衰减；侧向峰值用 `lat_mu_scale` 压低，组合滑移用力椭圆裁剪。
//! 组合滑移是自然产生的，不是事后打补丁。
//!
//! 推导结果（Pacejka《Tire and Vehicle Dynamics》§3.3，Rill TMeasy 同源）：
//!
//! ```text
//! 令 σ = 归一化滑移（纵向用 slip ratio，侧向用 tan(α)）
//!     σ_sl,long = 3·μ·Fz / (4·c_p,long·a·w)
//!     σ_sl,lat  = 3·μ·lat_mu_scale·Fz / (4·c_p,lat·a·w)
//!     Fx0 = μFz·shape_long(|s_x|/σ_sl,long)
//!     Fy0 = μ·lat_mu_scale·Fz·shape_lat(|s_y|/σ_sl,lat)
//!     |F| 按 (Fx0/Fx_max, Fy0/Fy_max) 的力椭圆裁剪
//!
//! φ < 1（附着区，部分滑动）：
//!     F = μ·Fz·(φ·(3-3φ+φ³) ... )  ← 三次多项式
//! φ ≥ 1（全滑移）：
//!     F = μ·Fz
//! ```
//!
//! # TMeasy 的低速域补丁
//!
//! 纯刷子在 `v→0` 时 `σ = v_slip/|v|` 发散。TMeasy 的做法是把速度域分三段：
//!
//! * `v > v_lim`（如 2 m/s）：正常刷子
//! * `v_skin < v < v_lim`：滑移量按速率平滑过渡到"力形式"（用速度差直接算力）
//! * `v < v_skin`（如 0.2 m/s）：完全用静摩擦（力与速度成正比，等效阻尼）
//!
//! 这样静止、发车、原地打滑都不会发散。

use glam::Vec3;

use crate::tire_profile::TireProfile;

/// 归一化分母的下限（m/s）。只用于低速 Mz 渐入等非滑移分母用途。
pub(crate) const V_MIN: f32 = 2.0;

/// 低速滑移正则化常数 V0（m/s）。
///
/// 滑移分母取 `√(Vx² + V0²)`，等价于 `σ_eff = σ·Vx/√(Vx²+V0²)`：
/// 低速时滑移量平滑衰减，而不是被 `max(|Vx|, V_MIN)` 硬截断，
/// 消除了分母在 |Vx|=V_MIN 处的斜率突变（旧式左导数 0、右导数 1）。
/// V0 取 1.5 m/s：文献建议 0.1–0.5，但 1 kHz 显式自由轮
/// 在更低 V0 下会重现已知的 ±f_max 符号翻转（见 tests/tire_transient.rs
/// 的 standstill_free_wheel_force_is_bounded），1.5 是实测稳定的下限量级。
pub(crate) const SLIP_V0: f32 = 1.5;

/// 接近停车（车轮基本不滚动）的最大轮上纵向速度（m/s）。
///
/// 只有在这个域内才用弹塑性 stick/塑性平台；滚动时 `u` 的 Dahl
/// 松弛项承担接触印迹对流，必须保留，否则稳态 brush 力曲线会被破坏。
/// 注意这是轮上 `v_long`，不是车体绝对速度。
pub(crate) const V_LOW: f32 = 0.02;

/// stick 下允许弹性积分的最大滑移速度（m/s）。超过即退出 stick 走 Dahl。
pub(crate) const V_BREAKAWAY: f32 = 0.01;

/// 滑动状态下重新进入 stick 的最大滑移速度（m/s）。
pub(crate) const V_RESTICK: f32 = 0.001;

/// 刷子模型的本体。
///
/// 参数直接来自 [`TireProfile`]，所有常数都是可标定的物理量，没有魔法数字。
#[derive(Debug, Clone, Copy)]
pub struct BrushTire {
    pub profile: TireProfile,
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
    /// `nominal_fz` 必须与运行时传给 `mu_for_load` / `contact_half_length_at` /
    /// `peak_slip_ratio` 的名义载荷是同一个基准（vehicle 侧取
    /// `mass * g / 4`）：刷毛刚度按该载荷反解，使名义载荷处峰值滑移达到
    /// 设计值 `shape_peak_phi / Cx`。旧实现这里硬编码 3500 N，而运行时用
    /// 车重/4，导致轻车（~1000 kg → 2450 N）的峰值滑移被系统性压低。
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
        // 这里用 profile 的 Cx 直接定 c_p，保证不同胎的峰值位置符合类别；
        // 关键是名义载荷基准与运行时一致。
        let sigma_peak_long = 1.0 / profile.brush_stiffness_long.max(1.0);
        let sigma_peak_lat = 1.0 / profile.brush_stiffness_lat.max(1.0);
        let tread_stiffness_n_per_m2 = 3.0 * profile.mu_peak * nominal_fz
            / (2.0 * sigma_peak_long.max(1e-3) * contact_half_length_m * profile.width_m * 2.0);
        let tread_stiffness_lat_n_per_m2 = 3.0 * profile.mu_peak * nominal_fz
            / (2.0 * sigma_peak_lat.max(1e-3) * contact_half_length_m * profile.width_m * 2.0);

        let mut tire = Self {
            profile,
            contact_half_length_m,
            tread_stiffness_n_per_m2,
            tread_stiffness_lat_n_per_m2,
            shape_peak: 1.0,
            shape_peak_phi: 0.0,
            shape_peak_lat: 1.0,
            shape_peak_phi_lat: 0.0,
        };

        // 找解析形状的峰值：归一化到峰值 1.0 后，μ_peak 才是实际峰值抓地。
        // （之前这一层是五点式/PCHIP 重采样；现在直接在力里用解析式。）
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

    /// 当前载荷下的接触印迹半长（m）。
    ///
    /// 接触印迹半长随载荷温和增长：`a = a₀·(Fz/Fz_nom)^0.25`，
    /// 在参考载荷处等于 [`Self::contact_half_length_m`]。指数 0.25 而非
    /// 几何平方根，是因为轮胎高度非线性：印迹长度实测增长远慢于
    /// 线性载荷，取 1/4 次幂既表达随载增长，又不会让轻/重载的峰值
    /// 滑移差被放大。`Fz/Fz_nom` 夹在 `[0.25, 4]`（对应 0.71–1.41×
    /// 印迹长度）内，避免悬空/极端冲击把印迹拉到不物理的尺寸；输出再夹到
    /// 绝对范围 `0.02–0.60 m`。
    pub fn contact_half_length_at(&self, fz: f32, nominal_fz: f32) -> f32 {
        let ratio = (fz.max(1.0) / nominal_fz.max(1.0)).clamp(0.25, 4.0);
        let scale = ratio.powf(0.25).clamp(0.5, 2.0);
        (self.contact_half_length_m * scale).clamp(0.02, 0.60)
    }

    /// 归一化形状：峰值归一化到 1.0 的 `F/(μ·Fz)`。
    ///
    /// 这是唯一的力-滑移形状来源；不再经过五点锚点/PCHIP。
    pub fn normalized_shape(&self, phi: f32) -> f32 {
        (self.analytic_shape(phi.max(0.0)) / self.shape_peak).clamp(0.0, 1.0)
    }

    /// 侧向归一化形状（独立峰值/衰减）。
    pub fn normalized_shape_lat(&self, phi: f32) -> f32 {
        (self.analytic_shape_lat(phi.max(0.0)) / self.shape_peak_lat).clamp(0.0, 1.0)
    }

    /// Stribeck 摩擦衰减因子（纵向）：`fade = 1 - drop·min(φ/φ_fade, 1)²`。
    ///
    /// 这是二维刷子局部滑动区的摩擦上限比：附着区仍是静摩擦 `μ_s`，
    /// 滑动区降到 `μ_k = μ_s · fade`。`drop` 按 `TireClass` 给定。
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
    ///
    /// # 二维刷子推导
    ///
    /// 印迹坐标 `y∈[-1,1]`，抛物线法向压力 `p(y)=(3/4)(1-y²)`。
    /// 局部刷毛剪切与驻点相对滑移成正比：对轴向归一化滑移
    /// `φ = s / σ_sl`，局部沿印迹的剪切利用率是 `r(y)=2φ/(1-y)`。
    /// 局部摩擦上限是 `μ_s·p(y)`，滑动区（`r>1`）的摩擦降到
    /// `μ_s·fade(φ)·p(y)`。对 `y` 积分（驻点区线性 + 滑动区常数）得：
    ///
    /// ```text
    /// 令 k = 2φ, K = k/fade
    /// y∈[-1, 1-K] 驻点：∫(3/4)(1-y²)·k/(1-y) dy = (3/8)(2-K)²·k
    /// y∈[1-K, 1] 滑动：∫(3/4)(1-y²)·fade dy = fade·((3/4)K² - K³/4)
    /// ```
    ///
    /// `K ≥ 2` 时整条印迹滑动，形状退化为 `fade`。无 fade 时该积分
    /// 精确等于 Fiala 刷子的 `3φ-3φ²+φ³`。峰值在附着区内部
    /// （φ≈0.75–0.81），随后按滑动区扩张自然下降，得到 `μs/μk≈1.1–1.4`。
    fn analytic_shape(&self, phi: f32) -> f32 {
        self.pure_brush_shape(phi, self.fade_long(phi.max(0.0)))
    }

    /// 侧向解析形状：同一二维刷子积分，但用侧向 Stribeck 衰减因子
    /// （峰值后掉得更明显）；峰值大小由 `Fy_max = μ·lat_mu_scale·Fz` 控制。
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
    ///
    /// `phi_peak = shape_peak_phi`（构造时在 φ 上扫描得到），而
    /// `phi = (v_slip / denom) / sigma_sl_long`，高速时 `denom ≈ |v_x|`，
    /// 因此 `slip_ratio_peak ≈ shape_peak_phi * sigma_sl_long`。
    pub fn peak_slip_ratio(&self, fz: f32, nominal_fz: f32) -> f32 {
        if fz <= 1.0 {
            return 0.1;
        }
        let f_max = self.mu_for_load(fz, nominal_fz) * fz;
        let a = self.contact_half_length_at(fz, nominal_fz);
        let sigma_sl =
            (3.0 * f_max / self.contact_area_at(a).max(1.0)).max(1e-3);
        (self.shape_peak_phi * sigma_sl).clamp(0.02, 0.5)
    }

    /// 带 camber 修正的侧向/纵向峰值比例（含 `lat_mu_scale` 与 1.2 上限）。
    ///
    /// * 负 camber（顶部内倾，γ<0）：印迹压力分布被拉平，侧向峰值附着上升，
    ///   `gain = 1 + camber_gain · min(-γ, 0.12)`；
    /// * 正 camber（γ>0）：印迹被压窄，侧向峰值附着下降，
    ///   `gain = max(1 - camber_gain · min(γ, 0.12), 0.5)`（下限 0.5 防极端）；
    /// * 最终 `lat_mu = clamp(lat_mu_scale * gain, 0, 1.2)`。
    ///
    /// 两处（滑移力与组合裁剪）必须共用这一函数，保证摩擦椭圆一致。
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

    /// 载荷修正后的有效 μ。
    ///
    /// `μ_eff = μ_peak · (Fz/Fz_nom)^-k`。这是刷子模型必须的：
    /// 没有它，载荷转移不会降低总抓地，车在弯里会"越压越抓"，不符合实际。
    pub fn mu_for_load(&self, fz: f32, nominal_fz: f32) -> f32 {
        let ratio = (fz.max(1.0) / nominal_fz.max(1.0)).max(0.05);
        self.profile.mu_peak * ratio.powf(-self.profile.load_sensitivity)
    }

    /// 滑移归一化分母（m/s）：`√(v_x² + SLIP_V0²)`。
    ///
    /// 低速正则化 `σ_eff = σ·Vx/√(Vx²+V0²)` 的等价分母形式：
    /// `σ = v_slip/Vx` 时 `σ_eff = v_slip/√(Vx²+V0²)`。
    /// 对 |Vx| 远大于 V0 的高速情形分母≈|Vx|，与旧 `max(|Vx|, V_MIN)` 一致；
    /// 低速时平滑趋于 V0 而非硬平台。
    ///
    /// **低速时间常数是近似**：松弛时间常数 `τ_i = L_i / denom =
    /// L_i / √(v_long² + V0²)`（i = 纵/侧）。高速 `τ_i ≈ L_i/|v_long|`；
    /// `|v_long| ≪ V0=1.5 m/s` 时 `τ_i → L_i/V0`，即时间常数被 V0 托底而
    /// 不会随 v→0 发散。这是数值正则化取舍（显式 1 kHz 在极小速度下
    /// 需要），**不是**真实的低速松弛物理；`|v_long| < V_LOW=0.02` 时另有
    /// 独立的弹塑性 stick 分支。
    pub fn slip_denominator(v_x: f32) -> f32 {
        v_x.hypot(SLIP_V0)
    }

    /// 接触面积（N/m 换算用）。纵向 `sigma_sl` 用本方法，侧向用
    /// [`Self::contact_area_lat_at`]。
    ///
    /// 注意：这里把印迹两侧和胎宽都算进来，得到 `4·c_p·a·w`；
    /// 部分教材把宽度/两侧因子合并进 `c_p` 定义，所以常数因子看起来不同。
    fn contact_area_for(&self, stiffness: f32, half_length_m: f32) -> f32 {
        2.0 * stiffness * half_length_m * self.profile.width_m * 2.0
    }

    fn contact_area_at(&self, half_length_m: f32) -> f32 {
        self.contact_area_for(self.tread_stiffness_n_per_m2, half_length_m)
    }

    fn contact_area_lat_at(&self, half_length_m: f32) -> f32 {
        self.contact_area_for(self.tread_stiffness_lat_n_per_m2, half_length_m)
    }

    /// 峰值摩擦对应的切向变形 `u_yield`（m），纵向/侧向分别用各自的 `L`。
    ///
    /// 在 `phi = shape_peak_phi` 处 brush 力达到 `f_max`，因此
    /// `u_yield = shape_peak_phi · L · sigma_sl`（纵/侧各自的 `L`）。`denom`
    /// 在 `phi = u/(L·sigma_sl)` 中抵消，所以这里不需要传 `v_x`。
    pub(crate) fn breakaway_deflections(
        &self,
        fz: f32,
        surface_mu: f32,
        nominal_fz: f32,
        relaxation_length_long_m: f32,
        relaxation_length_lat_m: f32,
    ) -> [f32; 2] {
        if !fz.is_finite()
            || fz <= 1.0
            || !surface_mu.is_finite()
            || !relaxation_length_long_m.is_finite()
            || !relaxation_length_lat_m.is_finite()
        {
            return [0.0; 2];
        }
        let f_max = self.mu_for_load(fz, nominal_fz) * surface_mu * fz;
        if !f_max.is_finite() || f_max <= 0.0 {
            return [0.0; 2];
        }
        let f_max_lat = f_max * self.profile.lat_mu_scale.clamp(0.0, 1.5);
        let a = self.contact_half_length_at(fz, nominal_fz);
        let sigma_long = (3.0 * f_max / self.contact_area_at(a).max(1.0)).max(1e-3);
        let sigma_lat = (3.0 * f_max_lat / self.contact_area_lat_at(a).max(1.0)).max(1e-3);
        [
            (self.shape_peak_phi * relaxation_length_long_m * sigma_long).max(0.0),
            (self.shape_peak_phi_lat * relaxation_length_lat_m * sigma_lat).max(0.0),
        ]
    }

    /// 纵向屈服变形；保留旧接口给纵向单测/诊断用。
    #[cfg(test)]
    pub(crate) fn breakaway_deflection(
        &self,
        fz: f32,
        surface_mu: f32,
        nominal_fz: f32,
        relaxation_length_long_m: f32,
        relaxation_length_lat_m: f32,
    ) -> f32 {
        self.breakaway_deflections(
            fz,
            surface_mu,
            nominal_fz,
            relaxation_length_long_m,
            relaxation_length_lat_m,
        )[0]
    }

    /// 低速弹塑性 Dahl 的切向状态更新。
    ///
    /// * 接近停车（`|v_long| < V_LOW`）：stick 下 `u += v_slip·dt`；
    ///   若试探越过 `u_yield`，或 `|v_slip| > V_BREAKAWAY`，退出 stick。
    /// * 退出后走原 Dahl 半隐式松弛；`|v_slip| <= V_RESTICK` 且
    ///   `|u| <= u_yield` 时重新进入 stick。
    /// * 滚动（`|v_long| >= V_LOW`）：提前返回原 Dahl，稳态曲线与改动前
    ///   逐位一致。
    ///
    /// 已知取舍：5 mm/s 级滑移破断后 Dahl 稳态 `u` 只有屈服变形的百分之几，
    /// 力会掉到峰值附近以下。近峰值塑性平台在 1 kHz 显式自由轮上会产生
    /// ±f_max 的符号翻转，需要半隐式/约束求解；本轮不引入。
    ///
    /// `v_slip` 的顺序与现有状态一致：`[v_sx, -v_lat]`。
    ///
    /// 纵/侧分别用 `relaxation_length_long_m` / `relaxation_length_lat_m`
    /// 两个时间常数：`decay_i = 1 + dt·denom/L_i`。注意 `denom =
    /// √(v_long²+V0²)`，所以低速时 `τ_i=L_i/denom` 被 `V0=1.5 m/s` 托底到
    /// `L_i/V0`（数值正则化近似，不是真实低速松弛物理）。
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn update_deflection(
        u: &mut [f32; 2],
        stuck: &mut bool,
        v_slip: [f32; 2],
        v_long: f32,
        fz: f32,
        dt: f32,
        denom: f32,
        relaxation_length_long_m: f32,
        relaxation_length_lat_m: f32,
        brush: &BrushTire,
        nominal_fz: f32,
        surface_mu: f32,
    ) -> [f32; 2] {
        let l_long = if relaxation_length_long_m.is_finite() {
            relaxation_length_long_m.clamp(0.02, 1.0)
        } else {
            0.12
        };
        let l_lat = if relaxation_length_lat_m.is_finite() {
            relaxation_length_lat_m.clamp(0.02, 1.0)
        } else {
            0.18
        };
        if !fz.is_finite() || fz <= 1.0 || !dt.is_finite() || dt <= 0.0 {
            *u = [0.0; 2];
            *stuck = false;
            return [0.0; 2];
        }
        let denom = if denom.is_finite() && denom > 0.0 {
            denom
        } else {
            SLIP_V0
        };
        let v_slip = [
            if v_slip[0].is_finite() {
                v_slip[0]
            } else {
                0.0
            },
            if v_slip[1].is_finite() {
                v_slip[1]
            } else {
                0.0
            },
        ];
        let standstill = v_long.is_finite() && v_long.abs() < V_LOW;

        // 滚动路径必须完全保留原 Dahl：不计算屈服面、不 clamp，也不改
        // `u` 的运算顺序。这样高速稳态与改动前逐位一致，且省掉每轮
        // 6 次 `mu_for_load`/`powf`。
        if !standstill {
            *stuck = false;
            // τ_long = l_long / denom, τ_lat = l_lat / denom；
            // denom=√(v_long²+V0²) 使低速 τ 被 V0 托底（数值近似，见 slip_denominator）。
            let decay_long = 1.0 + dt * denom / l_long;
            let decay_lat = 1.0 + dt * denom / l_lat;
            u[0] = (u[0] + dt * v_slip[0]) / decay_long;
            u[1] = (u[1] + dt * v_slip[1]) / decay_lat;
            if !u[0].is_finite() || !u[1].is_finite() {
                *u = [0.0; 2];
                *stuck = false;
            }
            return [
                u[0] / l_long * denom,
                u[1] / l_lat * denom,
            ];
        }

        let [u_yield_long, u_yield_lat] = brush.breakaway_deflections(
            fz,
            surface_mu,
            nominal_fz,
            l_long,
            l_lat,
        );
        if u_yield_long <= 0.0 || u_yield_lat <= 0.0 {
            *u = [0.0; 2];
            *stuck = false;
            return [0.0; 2];
        }
        let slip_speed = v_slip[0].hypot(v_slip[1]);
        let normalized_yield = |x: f32, y: f32| (x / u_yield_long).hypot(y / u_yield_lat);

        // 屈服面只约束接近停车的弹塑性状态；椭圆半径按纵/侧各自的 u_yield。
        let q0 = normalized_yield(u[0], u[1]);
        if q0 > 1.0 {
            u[0] /= q0;
            u[1] /= q0;
            *stuck = false;
        }

        if *stuck {
            if slip_speed <= V_BREAKAWAY {
                let trial = [u[0] + dt * v_slip[0], u[1] + dt * v_slip[1]];
                let q = normalized_yield(trial[0], trial[1]);
                if q <= 1.0 {
                    *u = trial;
                } else {
                    // 归一化径向回映到屈服椭圆后退出 stick，走稳定 Dahl。
                    u[0] = trial[0] / q;
                    u[1] = trial[1] / q;
                    *stuck = false;
                }
            } else {
                // 滑移速度超过 stick 域：直接退出，走稳定 Dahl。
                *stuck = false;
            }
        }

        if !*stuck {
            let decay_long = 1.0 + dt * denom / l_long;
            let decay_lat = 1.0 + dt * denom / l_lat;
            u[0] = (u[0] + dt * v_slip[0]) / decay_long;
            u[1] = (u[1] + dt * v_slip[1]) / decay_lat;
            let q = normalized_yield(u[0], u[1]);
            if slip_speed <= V_RESTICK && q <= 1.0 {
                *stuck = true;
            }
        }
        if !u[0].is_finite() || !u[1].is_finite() {
            *u = [0.0; 2];
            *stuck = false;
        }
        [u[0] / l_long * denom, u[1] / l_lat * denom]
    }

    /// 计算轮胎力。
    ///
    /// * `v_sx` 纵向滑移速度（m/s，= ω·r - v_long）
    /// * `v_sy` 侧向滑移速度（m/s，= v_lat）
    /// * `v_x` 车轮中心的纵向速度（m/s），用于低速域的归一化
    /// * `fz` 法向载荷（N）
    /// * `surface_mu` 路面相对附着系数（TARMAC = 1.0）
    pub fn force(
        &self,
        v_sx: f32,
        v_sy: f32,
        v_x: f32,
        fz: f32,
        surface_mu: f32,
        nominal_fz: f32,
    ) -> TireForce {
        self.force_cambermed(v_sx, v_sy, v_x, fz, surface_mu, nominal_fz, 0.0)
    }

    /// 带 camber 的 [`Self::force`]。
    ///
    /// `camber_rad` 是轮胎相对路面的外倾角（rad，负 = 顶部内倾）。负 camber
    /// 抬高侧向峰值附着，正 camber 压低侧向峰值附着：
    /// `μ_lat = clamp(lat_mu_scale * gain, 0, 1.2)`，`gain` 见
    /// [`Self::lat_mu_with_camber`]。
    ///
    /// 两条独立的 camber 效应分别建模，不要混：
    /// * **camber gain**（这里）：侧倾改变压力分布 → 侧偏刚度/峰值附着上升；
    /// * **camber thrust**（`vehicle.rs` 里另加）：侧倾直接产生的侧向力。
    ///
    /// 只作用于侧向：camber 对纵向附着几乎没有影响。
    pub fn force_cambermed(
        &self,
        v_sx: f32,
        v_sy: f32,
        v_x: f32,
        fz: f32,
        surface_mu: f32,
        nominal_fz: f32,
        camber_rad: f32,
    ) -> TireForce {
        if fz <= 1.0 {
            return TireForce::default();
        }
        let mu = self.mu_for_load(fz, nominal_fz) * surface_mu;
        let f_max = mu * fz;

        // ---- 矢量剪切：合成滑移幅值决定力的量级，滑移方向决定分配 ----
        //
        // 归一化分母取 `√(|v_long|² + SLIP_V0²)`（见 slip_denominator）。
        //
        // **不要**在这里加"低速用阻尼"的分支：那是刷子模型落地时最经典的陷阱。
        // 阻尼系数 `4·μFz/V_STICK` 在 1 kHz 下与轮子极小的转动惯量（≈2 kg·m²）
        // 构成正反馈，闭环增益 >8，`φ` 会指数发散到上千、轮子自转飞到 6000 rad/s。
        // 用固定的最小分母既让滑移量有界，又不引入刚度，是无条件稳定的。
        let denom = Self::slip_denominator(v_x);
        let sx = v_sx / denom;
        let sy = v_sy / denom;

        // 纵/侧各自的峰值和全滑移阈值。侧向峰值由 lat_mu_scale 压低，
        // 形状也走独立的 normalized_shape_lat。
        //
        // camber gain：负 camber（顶部内倾）抬高侧向峰值，正 camber 压低；
        // 两处统一走 `lat_mu_with_camber`（含 0.12 rad 倾角上限与 1.2 倍
        // 侧向峰值上限），避免滑移力与组合裁剪使用不同椭圆。
        let lat_mu = self.lat_mu_with_camber(camber_rad);
        let f_max_lat = f_max * lat_mu;
        let contact_half_length = self.contact_half_length_at(fz, nominal_fz);
        let sigma_sl_long =
            (3.0 * f_max / self.contact_area_at(contact_half_length).max(1.0)).max(1e-3);
        let sigma_sl_lat =
            (3.0 * f_max_lat / self.contact_area_lat_at(contact_half_length).max(1.0)).max(1e-3);
        let phi_x = sx.abs() / sigma_sl_long;
        let phi_y = sy.abs() / sigma_sl_lat;

        // ---- 二维稳态刷子：局部椭圆摩擦限制逐 y 积分 ----
        //
        // 局部剪切向量在印迹坐标 y 上为 (k_x, k_y)/(1-y)（k_i = 2φ_i）。
        // 每个局部点受各向异性摩擦椭圆限制，滑动区的摩擦上限再乘
        // 各自的 Stribeck 衰减 fade_x(φ_comb)/fade_y(φ_comb)。
        // 令 r_i(y) = k_i/(1-y)，局部椭圆利用率
        //   s(y) = hypot(r_x/fade_x, r_y/fade_y) = K/(1-y),  K = hypot(k_x/fade_x, k_y/fade_y)
        // 则滑动从 y = 1-K 开始；对 y 解析积分得到统一标量 S：
        //   Fx/f_max    = (k_x · S / shape_peak)       · sign(s_x)
        //   Fy/f_max_lat= (k_y · S / shape_peak_lat)   · sign(s_y)
        // 这与对局部刷毛逐点做“椭圆投影 + 积分”完全等价，但不需要数值求积。
        // 纯纵向退化为 analytic_shape，纯侧向退化为 analytic_shape_lat；
        // 组合滑移时两轴共用同一个 K/S，合力自然落在由局部椭圆积分出的
        // 全局椭圆内，因此不需要再做事后椭圆裁剪（唯一的事后裁剪是
        // clip_combined_cambermed 用于叠加 camber thrust）。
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
        // `phi` 保持“归一化滑移”的诊断语义，用于拖距/滑动比例。
        let phi = phi_comb;
        let slide_ratio = ((phi - 1.0) / 1.5).clamp(0.0, 1.0);

        // 气动拖距 trail(α)：只随**侧偏角 α** 衰减，纵向滑移不再压掉它
        // （旧实现用合成 φ，满油加速时 Mz 被错误衰减）。
        //
        // trail(α) 是几何力臂（m）：α→0 时取 a/3（半接地长/3，
        // brush/Fiala 经典结果），随 |α| 二次衰减到全滑移处归零；
        // α_sat 取“峰值侧向力对应的滑移角”的 1.5 倍，
        // 即 phi_pk·σ_sl_lat 换算到角度域（denom/v_x 把
        // 归一化滑移换回 tan α）。
        //
        // 力矩写成 `Mz = -Fz·trail_eff`，其中
        // `trail_eff = trail(α)·Fy/Fz` 是有效力臂：
        // α→0 时 Fy→0 ⇒ trail_eff→0 ⇒ Mz→0，
        // 与经典 `Mz = -Fy·trail` 等价但把滑移相关性显式放在 trail 上。
        // 符号：sy>0 → fy>0 → Mz<0（同旧约定）。
        let alpha = (v_sy / v_x.abs().max(0.5)).atan().abs();
        let alpha_sat = (self.shape_peak_phi_lat
            * sigma_sl_lat
            * (denom / v_x.abs().max(0.5))
            * 1.5)
            .max(1e-3);
        let s_trail = (alpha / alpha_sat).clamp(0.0, 1.0);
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

    /// **唯一的椭圆后裁剪**：把附加项（如 camber thrust）并入 (fx, fy) 后，
    /// 把合力限制在纵/侧摩擦上限构成的椭圆内。
    ///
    /// 滑移力本身由 [`Self::force_cambermed`] 的归一化滑移构造保证在椭圆内；
    /// 这里只处理“滑移力 + 附加力”的合成结果，保证 camber thrust 不会把
    /// 轮胎推过摩擦圆。
    pub fn clip_combined(
        &self,
        fx: f32,
        fy: f32,
        fz: f32,
        surface_mu: f32,
        nominal_fz: f32,
    ) -> (f32, f32) {
        self.clip_combined_cambermed(fx, fy, fz, surface_mu, nominal_fz, 0.0)
    }

    /// 带 camber 的 [`Self::clip_combined`]：侧向摩擦上限同样吃 camber gain，
    /// 否则 camber thrust 叠加滑移力时会按没有增益的椭圆裁剪，把增益吃掉。
    pub fn clip_combined_cambermed(
        &self,
        fx: f32,
        fy: f32,
        fz: f32,
        surface_mu: f32,
        nominal_fz: f32,
        camber_rad: f32,
    ) -> (f32, f32) {
        if fz <= 1.0 {
            return (0.0, 0.0);
        }
        let mu = self.mu_for_load(fz, nominal_fz) * surface_mu;
        let f_max = mu * fz;
        let f_max_lat = f_max * self.lat_mu_with_camber(camber_rad);
        let fx_norm = fx / f_max.max(1e-9);
        let fy_norm = fy / f_max_lat.max(1e-9);
        let r = fx_norm.hypot(fy_norm);
        if r > 1.0 {
            (fx / r, fy / r)
        } else {
            (fx, fy)
        }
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

    fn tire(class_id: &str) -> BrushTire {
        BrushTire::new(build_profile(class_id, None), 3500.0)
    }

    #[test]
    fn zero_slip_zero_force() {
        let t = tire("45gt");
        let f = t.force(0.0, 0.0, 30.0, 4000.0, 1.0, 3500.0);
        assert!(f.fx.abs() < 1e-3 && f.fy.abs() < 1e-3, "{f:?}");
    }

    #[test]
    fn force_saturates_at_mu_fz() {
        let t = tire("45gt");
        // 极大滑移 → 力应饱和在 μ·Fz 附近（考虑载荷敏感）
        let mu = t.mu_for_load(4000.0, 3500.0);
        let f = t.force(200.0, 0.0, 30.0, 4000.0, 1.0, 3500.0);
        let expected = mu * 4000.0;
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
        let a = t.force(0.0, 2.0, 30.0, 4000.0, 1.0, 3500.0);
        let b = t.force(0.0, -2.0, 30.0, 4000.0, 1.0, 3500.0);
        assert!(a.fy * b.fy < 0.0, "侧向力应随滑移方向反号");
        assert!((a.fy + b.fy).abs() < 1.0);
    }

    /// 组合滑移：纵向与侧向同时饱和时，合力不应超过摩擦圆。
    /// 这是刷子模型相对"纵向 MF + 横向 MF 各算各的"的核心优势。
    #[test]
    fn combined_slip_respects_friction_circle() {
        let t = tire("45gt");
        let f = t.force(60.0, 3.0, 30.0, 4000.0, 1.0, 3500.0);
        let mu = t.mu_for_load(4000.0, 3500.0);
        let mag = (f.fx * f.fx + f.fy * f.fy).sqrt();
        assert!(
            mag <= mu * 4000.0 * 1.01,
            "合力 {mag} 超出摩擦圆 {}",
            mu * 4000.0
        );
    }

    /// 载荷敏感：载荷翻倍，μ 应下降（不是线性翻倍）。
    #[test]
    fn load_sensitivity_reduces_mu() {
        let t = tire("45gt");
        let mu1 = t.mu_for_load(3500.0, 3500.0);
        let mu2 = t.mu_for_load(7000.0, 3500.0);
        assert!(mu2 < mu1, "载荷翻倍后 μ 应下降: {mu1} → {mu2}");
        assert!(mu2 > mu1 * 0.8, "下降不应过头: {mu2}");
    }

    /// 低速域不能发散：v→0 时力必须有限且被摩擦圆限制。
    #[test]
    fn low_speed_is_finite() {
        let t = tire("45gt");
        for v in [0.0f32, 0.01, 0.05, 0.2, 0.5, 1.0, 2.0, 2.1] {
            let f = t.force(0.5, 0.3, v, 4000.0, 1.0, 3500.0);
            assert!(f.fx.is_finite() && f.fy.is_finite(), "v={v} 产生 NaN");
            let mu = t.mu_for_load(4000.0, 3500.0);
            let mag = (f.fx * f.fx + f.fy * f.fy).sqrt();
            assert!(mag <= mu * 4000.0 * 1.05, "v={v} 超出摩擦圆: {mag}");
        }
    }

    /// 光头胎应比街胎更"咬"：同样滑移下给出更大的力。
    #[test]
    fn slick_has_more_grip_than_street() {
        let slick = BrushTire::new(build_profile("90gp", None), 3500.0);
        let street = BrushTire::new(build_profile("msv0", None), 3500.0);
        assert_eq!(slick.profile.class, TireClass::Slick);
        let fs = slick.force(3.0, 0.0, 30.0, 4000.0, 1.0, 3500.0);
        let ft = street.force(3.0, 0.0, 30.0, 4000.0, 1.0, 3500.0);
        assert!(fs.fx > ft.fx, "光头胎力应更大: {} vs {}", fs.fx, ft.fx);
    }

    /// 路面系数必须线性缩短轮胎力。
    #[test]
    fn surface_scales_force() {
        let t = tire("45gt");
        let dry = t.force(20.0, 0.0, 30.0, 4000.0, 1.0, 3500.0);
        let wet = t.force(20.0, 0.0, 30.0, 4000.0, 0.55, 3500.0);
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
        let f = t.force(10.0, 5.0, 30.0, 0.0, 1.0, 3500.0);
        assert_eq!(f.fx, 0.0);
        assert_eq!(f.fy, 0.0);
    }

    // ---- 二维刷子的纯滑移极限与组合滑移椭圆 ----

    fn sigma_long(t: &BrushTire, fz: f32, nominal: f32) -> f32 {
        let fmax = t.mu_for_load(fz, nominal) * fz;
        let a = t.contact_half_length_at(fz, nominal);
        (3.0 * fmax / t.contact_area_at(a).max(1.0)).max(1e-3)
    }

    fn sigma_lat(t: &BrushTire, fz: f32, nominal: f32) -> f32 {
        let fmax = t.mu_for_load(fz, nominal) * fz * t.profile.lat_mu_scale;
        let a = t.contact_half_length_at(fz, nominal);
        (3.0 * fmax / t.contact_area_lat_at(a).max(1.0)).max(1e-3)
    }

    #[test]
    fn two_d_brush_pure_limits_match_normalized_shapes() {
        for id in ["90gp", "msv0", "doff"] {
            let t = BrushTire::new(build_profile(id, None), 3500.0);
            let (fz, nominal) = (3500.0, 3500.0);
            let mu = t.mu_for_load(fz, nominal) * fz;
            let mu_lat = mu * t.profile.lat_mu_scale;
            let denom = BrushTire::slip_denominator(30.0);
            for phi in [0.2f32, 0.5, 0.75, 1.0, 1.5, 2.0] {
                let vsx = phi * sigma_long(&t, fz, nominal) * denom;
                let fx = t.force(vsx, 0.0, 30.0, fz, 1.0, nominal).fx;
                let want_x = mu * t.normalized_shape(phi);
                assert!(
                    (fx - want_x).abs() < want_x.max(1.0) * 1e-3,
                    "{id} phi={phi}: fx {fx} vs {want_x}"
                );
                let vsy = phi * sigma_lat(&t, fz, nominal) * denom;
                let fy = t.force(0.0, vsy, 30.0, fz, 1.0, nominal).fy;
                let want_y = mu_lat * t.normalized_shape_lat(phi);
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
            let t = BrushTire::new(build_profile(id, None), 3500.0);
            let (fz, nominal) = (4200.0, 3500.0);
            let mu = t.mu_for_load(fz, nominal) * fz;
            let mu_lat = mu * t.profile.lat_mu_scale;
            let denom = BrushTire::slip_denominator(30.0);
            let sx_u = sigma_long(&t, fz, nominal);
            let sy_u = sigma_lat(&t, fz, nominal);
            for phi_x in [0.0f32, 0.1, 0.4, 0.8, 1.2, 2.0, 4.0] {
                for phi_y in [0.0f32, 0.1, 0.4, 0.8, 1.2, 2.0, 4.0] {
                    if phi_x == 0.0 && phi_y == 0.0 {
                        continue;
                    }
                    let vsx = phi_x * sx_u * denom;
                    let vsy = phi_y * sy_u * denom;
                    let f = t.force(vsx, vsy, 30.0, fz, 1.0, nominal);
                    let nx = f.fx.abs() / mu.max(1e-6);
                    let ny = f.fy.abs() / mu_lat.max(1e-6);
                    let r = nx.hypot(ny);
                    assert!(
                        r <= 1.001,
                        "{id} φ=({phi_x},{phi_y}): normalized force {r} outside ellipse"
                    );
                    // 固定纵向滑移时，加入侧向滑移必然把纵向力吃掉
                    if phi_x > 0.0 && phi_y > 0.0 {
                        let pure = t.force(vsx, 0.0, 30.0, fz, 1.0, nominal);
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
        let fz = 3500.0;
        let denom = BrushTire::slip_denominator(30.0);
        let vsx = 1.0 * sigma_long(&t, fz, fz) * denom;
        let vsy = 0.8 * sigma_lat(&t, fz, fz) * denom;
        let a = t.force(vsx, vsy, 30.0, fz, 1.0, fz);
        let b = t.force(vsx, -vsy, 30.0, fz, 1.0, fz);
        assert!(a.fx > 0.0 && a.fy > 0.0, "{a:?}");
        assert!((a.fx - b.fx).abs() < 1e-3, "纵向分量不应随侧向符号变化");
        assert!((a.fy + b.fy).abs() < 1e-3, "侧向分量应镜像反号");
    }

    // ---- 低速弹塑性 Dahl ----

    const EP_FZ: f32 = 3500.0;
    const EP_NOMINAL: f32 = 3500.0;
    const EP_L_LONG: f32 = 0.12;
    const EP_L_LAT: f32 = 0.18;
    const EP_DENOM: f32 = SLIP_V0;
    const EP_DT: f32 = 0.001;

    fn ep_update(
        t: &BrushTire,
        u: &mut [f32; 2],
        stuck: &mut bool,
        v_slip: [f32; 2],
        v_long: f32,
        fz: f32,
        denom: f32,
    ) -> [f32; 2] {
        BrushTire::update_deflection(
            u,
            stuck,
            v_slip,
            v_long,
            fz,
            EP_DT,
            denom,
            EP_L_LONG,
            EP_L_LAT,
            t,
            EP_NOMINAL,
            1.0,
        )
    }

    #[test]
    fn breakaway_deflection_matches_peak_force() {
        let t = tire("45gt");
        let y = t.breakaway_deflection(EP_FZ, 1.0, EP_NOMINAL, EP_L_LONG, EP_L_LAT);
        assert!(y > 1e-4 && y < 0.1, "u_yield={y}");
        let f = t.force(y / EP_L_LONG * EP_DENOM, 0.0, 0.0, EP_FZ, 1.0, EP_NOMINAL);
        let f_max = t.mu_for_load(EP_FZ, EP_NOMINAL) * EP_FZ;
        let mag = f.fx.hypot(f.fy);
        assert!(
            (mag / f_max - 1.0).abs() < 0.01,
            "u_yield 处合力 {mag:.1} vs f_max {f_max:.1}"
        );
    }

    #[test]
    fn lateral_yield_matches_lateral_peak_force() {
        let t = tire("45gt");
        let [y_long, y_lat] = t.breakaway_deflections(EP_FZ, 1.0, EP_NOMINAL, EP_L_LONG, EP_L_LAT);
        assert!(
            y_long > 0.0 && y_lat > y_long,
            "y_long={y_long} y_lat={y_lat}"
        );
        let f = t.force(0.0, y_lat / EP_L_LAT * EP_DENOM, 0.0, EP_FZ, 1.0, EP_NOMINAL);
        let f_max_lat = t.mu_for_load(EP_FZ, EP_NOMINAL) * EP_FZ * t.profile.lat_mu_scale;
        assert!(
            (f.fy / f_max_lat - 1.0).abs() < 0.01,
            "侧向屈服处 Fy={:.1}，应≈{f_max_lat:.1}",
            f.fy
        );
        let peak = t.normalized_shape_lat(t.shape_peak_phi_lat);
        assert!((peak - 1.0).abs() < 1e-3, "侧向归一化峰值={peak}");
    }

    #[test]
    fn deep_longitudinal_slip_reduces_lateral_force() {
        let t = tire("45gt");
        let v_lat = 1.5;
        let pure = t.force(0.0, v_lat, 30.0, 4000.0, 1.0, 3500.0);
        let deep = t.force(6.0, v_lat, 30.0, 4000.0, 1.0, 3500.0);
        assert!(
            deep.fy.abs() < pure.fy.abs() * 0.6,
            "深纵滑下侧向力应明显下降: pure {:.1} vs deep {:.1}",
            pure.fy.abs(),
            deep.fy.abs()
        );
        let f_max = t.mu_for_load(4000.0, 3500.0) * 4000.0;
        let mag = deep.fx.hypot(deep.fy);
        assert!(
            mag < f_max * 0.95,
            "深组合滑移合力 {mag:.1} 太接近满椭圆 {f_max:.1}"
        );
    }

    #[test]
    fn lateral_peak_slip_is_later_than_longitudinal() {
        let t = tire("45gt");
        let f_max = t.mu_for_load(4000.0, 3500.0) * 4000.0;
        let (mut peak_x, mut force_x) = (0.0f32, 0.0f32);
        let (mut peak_y, mut force_y) = (0.0f32, 0.0f32);
        for i in 0..=600 {
            let s = i as f32 * 0.02;
            let fx = t.force(s, 0.0, 30.0, 4000.0, 1.0, 3500.0).fx;
            if fx > force_x {
                force_x = fx;
                peak_x = s;
            }
            let fy = t.force(0.0, s, 30.0, 4000.0, 1.0, 3500.0).fy;
            if fy > force_y {
                force_y = fy;
                peak_y = s;
            }
        }
        // 峰值滑移位置由两个比值决定：
        //   σ_sl,lat / σ_sl,long = lat_mu_scale · Cx / Cy
        //   （σ_sl = 3·μ·Fz / contact_area，而 contact_area ∝ c_p ∝ C）
        // 再乘各自形状峰值的 φ 位置（侧向 decay 更晚，峰值 φ 更大）。
        // 各向异性 μ 压低 σ_sl,lat，Cy<Cx 抬高它，两者部分抵消：
        // 街胎 lat_mu_scale=0.90、Cx/Cy=9/8 时净比值 ≈1.01，即侧向峰值
        // 滑移与纵向基本重合，这与实测（峰值滑移率 ~0.08-0.10、
        // 峰值侧偏角 ~0.08-0.12 rad）一致。
        let expected_ratio = (t.shape_peak_phi_lat / t.shape_peak_phi)
            * t.profile.lat_mu_scale
            * (t.profile.brush_stiffness_long / t.profile.brush_stiffness_lat);
        assert!(
            (peak_y / peak_x - expected_ratio).abs() < 0.05 * expected_ratio,
            "侧向峰值滑移 {peak_y:.4} / 纵向 {peak_x:.4} = {:.3}，\
             应≈{expected_ratio:.3}（lat_mu·Cx/Cy 与形状峰值）",
            peak_y / peak_x
        );
        assert!(
            (force_x / f_max - 1.0).abs() < 0.02,
            "纵向峰值 {force_x:.1}"
        );
        let expected_y = f_max * t.profile.lat_mu_scale;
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
        // 小组合滑移、等物理滑移：局部剪力 q ∝ (Cx·sx, Cy·sy)，
        // 所以 Fy/Fx 应趋近 Cy/Cx，而不是 (Cy/Cx)²。
        let f = t.force(0.02, 0.02, 30.0, 4000.0, 1.0, 3500.0);
        // lat_mu_scale 同时压低 Fy_max 和 sigma_sl_lat，在小滑移处抵消；
        // 初始侧偏刚度仍由 Cy/Cx 决定。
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
        let t = BrushTire::new(p, 3500.0);
        let f = t.force(0.03, 0.02, 30.0, 4000.0, 1.0, 3500.0);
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
        let changed = BrushTire::new(p, 3500.0);

        let long = base.force(1.0, 0.0, 30.0, 4000.0, 1.0, 3500.0);
        let b = changed.force(1.0, 0.0, 30.0, 4000.0, 1.0, 3500.0);
        assert!(
            (long.fx - b.fx).abs() < long.fx.abs().max(1.0) * 1e-5,
            "纯纵向力不应受 Cy 影响: {} vs {}",
            long.fx,
            b.fx
        );

        let a = base.force(0.0, 1.0, 30.0, 4000.0, 1.0, 3500.0);
        let b = changed.force(0.0, 1.0, 30.0, 4000.0, 1.0, 3500.0);
        assert!(
            (a.fy - b.fy).abs() > a.fy.abs() * 0.01,
            "纯侧向力应随 Cy 改变: {} vs {}",
            a.fy,
            b.fy
        );

        // 只改侧向峰值比例时，纯纵向力必须逐值不变。
        let mut p = build_profile("45gt", None);
        p.lat_mu_scale = 0.5;
        let changed = BrushTire::new(p, 3500.0);
        let c = changed.force(1.0, 0.0, 30.0, 4000.0, 1.0, 3500.0);
        assert!(
            (long.fx - c.fx).abs() < long.fx.abs().max(1.0) * 1e-5,
            "纯纵向力不应受 lat_mu_scale 影响: {} vs {}",
            long.fx,
            c.fx
        );
    }

    #[test]
    fn stick_holds_without_drift_at_rest() {
        let t = tire("45gt");
        let mut u = [0.001, -0.0005];
        let mut stuck = true;
        for _ in 0..1000 {
            ep_update(&t, &mut u, &mut stuck, [0.0, 0.0], 0.0, EP_FZ, EP_DENOM);
            assert!(stuck, "静止时不应退出 stick");
        }
        assert!((u[0] - 0.001).abs() < 1e-9, "u0 漂移: {u:?}");
        assert!((u[1] + 0.0005).abs() < 1e-9, "u1 漂移: {u:?}");
    }

    #[test]
    fn stick_is_elastic_before_breakaway() {
        let t = tire("45gt");
        let mut u = [0.0; 2];
        let mut stuck = true;
        for _ in 0..10 {
            ep_update(&t, &mut u, &mut stuck, [0.005, 0.0], 0.0, EP_FZ, EP_DENOM);
        }
        assert!(stuck, "小位移不应破断");
        assert!(
            (u[0] - 0.005 * 10.0 * EP_DT).abs() < 1e-9,
            "弹性预滑动 u={}",
            u[0]
        );
    }

    #[test]
    fn stick_integrates_both_axes() {
        let t = tire("45gt");
        let mut u = [0.0; 2];
        let mut stuck = true;
        for _ in 0..10 {
            ep_update(&t, &mut u, &mut stuck, [0.003, 0.004], 0.0, EP_FZ, EP_DENOM);
        }
        assert!(stuck, "二维小位移不应破断");
        assert!((u[0] - 3.0e-5).abs() < 1e-9, "u0={}", u[0]);
        assert!((u[1] - 4.0e-5).abs() < 1e-9, "u1={}", u[1]);
    }

    #[test]
    fn constant_slip_breaks_away_and_does_not_chatter() {
        let t = tire("45gt");
        let y = t.breakaway_deflection(EP_FZ, 1.0, EP_NOMINAL, EP_L_LONG, EP_L_LAT);
        let mut u = [0.0; 2];
        let mut stuck = true;
        let mut broke_at = None;
        for i in 0..6000 {
            ep_update(&t, &mut u, &mut stuck, [0.005, 0.0], 0.0, EP_FZ, EP_DENOM);
            if !stuck {
                broke_at = Some(i);
                break;
            }
        }
        let broke_at = broke_at.expect("恒滑移 5 mm/s 应在屈服后破断");
        assert!(broke_at > 10, "破断过早: {broke_at}");
        assert!(u[0].hypot(u[1]) <= y * 1.01, "破断后越出屈服面: {u:?}");
        // 5 mm/s > V_RESTICK：破断后应保持塑性滑动，不能每步重新 stick。
        for _ in 0..2000 {
            ep_update(&t, &mut u, &mut stuck, [0.005, 0.0], 0.0, EP_FZ, EP_DENOM);
            assert!(!stuck, "恒滑移下发生了 stick/slip 抖动");
            assert!(u[0].hypot(u[1]) <= y * 1.01, "塑性流动越出屈服面: {u:?}");
        }
        // 破断后走稳定 Dahl；低速小滑移下力会低于峰值，这是显式 1 kHz
        // 的已知取舍（真正的近峰值塑性平台需要半隐式/约束求解）。
        assert!(u[0].is_finite() && u[1].is_finite());
    }

    #[test]
    fn rolling_low_speed_uses_dahl_not_plateau() {
        let t = tire("45gt");
        let mut u = [0.0; 2];
        let mut stuck = false;
        let v_long = 0.1;
        let v_slip = 0.005;
        for _ in 0..2000 {
            ep_update(
                &t,
                &mut u,
                &mut stuck,
                [v_slip, 0.0],
                v_long,
                EP_FZ,
                EP_DENOM,
            );
        }
        let expected = v_slip * EP_L_LONG / EP_DENOM;
        assert!(!stuck, "滚动工况不应进入 stick");
        assert!(
            (u[0] / expected - 1.0).abs() < 0.01,
            "滚动稳态 u={} expected={expected}",
            u[0]
        );
    }

    #[test]
    fn sub_mm_slip_stays_stable() {
        let t = tire("45gt");
        let y = t.breakaway_deflection(EP_FZ, 1.0, EP_NOMINAL, EP_L_LONG, EP_L_LAT);
        let mut u = [y, 0.0];
        let mut stuck = true;
        for _ in 0..100 {
            ep_update(&t, &mut u, &mut stuck, [0.0005, 0.0], 0.0, EP_FZ, EP_DENOM);
            let f = t.force(u[0] / EP_L_LONG * EP_DENOM, 0.0, 0.0, EP_FZ, 1.0, EP_NOMINAL);
            assert!(f.fx.is_finite(), "0.5 mm/s 力出现 NaN");
            assert!(u[0].abs() <= y * 1.01, "0.5 mm/s 越出屈服面: {u:?}");
        }
    }

    #[test]
    fn sub_mm_creep_is_bounded_not_drift() {
        let t = tire("45gt");
        let mut u = [0.0; 2];
        let mut stuck = true;
        for _ in 0..1000 {
            ep_update(&t, &mut u, &mut stuck, [0.0002, 0.0], 0.0, EP_FZ, EP_DENOM);
        }
        assert!(stuck, "0.2 mm/s 应保持 stick");
        assert!(
            (u[0] - 0.0002).abs() < 1e-8,
            "0.2 mm/s 蠕滑 1 s 后 u={}，应约为 0.2 mm（不是无界漂移）",
            u[0]
        );
    }

    #[test]
    fn breakaway_deflection_bounded_for_offroad_and_heavy_load() {
        for id in ["45gt", "stru"] {
            let t = tire(id);
            for fz in [1500.0, 3500.0, 8000.0] {
                let y = t.breakaway_deflection(fz, 1.0, EP_NOMINAL, EP_L_LONG, EP_L_LAT);
                assert!(
                    y.is_finite() && y > 0.0 && y < 0.5,
                    "{id} fz={fz}: u_yield={y}"
                );
            }
        }
    }

    #[test]
    fn load_drop_clamps_to_new_yield_surface() {
        let t = tire("45gt");
        let y_hi = t.breakaway_deflection(6000.0, 1.0, EP_NOMINAL, EP_L_LONG, EP_L_LAT);
        let y_lo = t.breakaway_deflection(1500.0, 1.0, EP_NOMINAL, EP_L_LONG, EP_L_LAT);
        assert!(y_lo < y_hi, "低载屈服变形应更小: {y_lo} vs {y_hi}");
        let mut u = [y_hi * 0.9, 0.0];
        let mut stuck = true;
        ep_update(&t, &mut u, &mut stuck, [0.0, 0.0], 0.0, 1500.0, EP_DENOM);
        assert!(u[0] <= y_lo * 1.0001, "载荷下降后越出屈服面: {u:?}");
        let f = t.force(u[0] / EP_L_LONG * EP_DENOM, 0.0, 0.0, 1500.0, 1.0, EP_NOMINAL);
        let f_max = t.mu_for_load(1500.0, EP_NOMINAL) * 1500.0;
        assert!(
            f.fx <= f_max * 1.01,
            "载荷下降后力 {:.1} > {f_max:.1}",
            f.fx
        );
    }

    #[test]
    fn high_speed_sliding_keeps_dahl_steady_state() {
        let t = tire("45gt");
        let mut u = [0.0; 2];
        let mut stuck = false;
        let v_long = 30.0;
        let v_slip = 1.0;
        for _ in 0..2000 {
            ep_update(&t, &mut u, &mut stuck, [v_slip, 0.0], v_long, EP_FZ, v_long);
        }
        let expected = v_slip * EP_L_LONG / v_long;
        assert!(!stuck, "高速不应进入 stick");
        assert!(
            (u[0] / expected - 1.0).abs() < 0.01,
            "高速稳态 u={} expected={expected}",
            u[0]
        );
    }
}
