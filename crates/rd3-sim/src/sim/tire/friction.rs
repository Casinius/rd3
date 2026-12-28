//! 摩擦模型本构维度（friction law）。
//!
//! # 接口契约
//! [`FrictionModel`] 是**无状态**的摩擦本构：
//! * 载荷敏感：`mu_for_load(fz) = mu_peak·(Fz/Fz_nom)^-k`；
//! * Stribeck 滑移衰减：`fade_long/lat(φ)` 返回 `(0,1]` 的摩擦衰减倍数，
//!   小滑移与标定后的二次段 `1 - drop·(φ/φ_fade)²` 完全一致，在饱和点附近
//!   用五次 Hermite 平滑过渡到 `1 - drop`，全程 C2 连续、无斜率跳变；
//! * 刷子积分形状：`analytic_shape(_lat)` / `normalized_shape(_lat)` 返回
//!   `F/(μ·Fz)` 形状，峰值归一化为 1；partial slip → full sliding 的分界来自
//!   精确刷子积分，函数值与一阶导数连续（无硬截断）；
//! * camber：`lat_mu_with_camber(γ)` 只修正侧向峰值 μ（滑移力与最终椭圆共用）；
//!   camber thrust 推力系数通过 [`FrictionModel::camber_thrust_coeff`] 暴露；
//! * 各向异性摩擦椭圆平滑投影：[`FrictionModel::project_local`] 把局部试探力
//!   `(fx_trial, fy_trial)` 投影到 `lim_x/lim_y` 椭圆内；[`FrictionModel::clip_ellipse`]
//!   做整轮最终约束。两者都使用 C1 连续椭圆饱和（见 [`smooth_friction_scale`]），
//!   返回始终位于椭圆内的 `[Fx, Fy]`；力上限不因正则化被突破。
//!
//! 本层不计算轮胎几何、刷毛刚度或时间积分；调用方必须把载荷/滑移/camber 换算
//! 成这里的无量纲或力输入。

use glam::Vec2;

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

    /// Stribeck 摩擦衰减因子（纵向）：小滑移段与标定后的 `1 - drop·x²` 一致，
    /// 在 `x = φ/φ_fade ∈ [0.85, 1.15]` 用五次 Hermite 平滑饱和到 `1 - drop`。
    ///
    /// 峰值滑移位于 `x≈0.5 < 0.85`，因此不改变已标定的峰值位置与形状；
    /// 仅消除 `x=1` 处的导数跳变，函数与一阶、二阶导数连续。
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
        smooth_fade(phi, drop, phi_fade)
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
        smooth_fade(phi, drop, phi_fade)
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
            // 整条印迹滑动：fade。与下方部分滑动分支在 big_k = 2 处
            // 值连续且一阶导连续（精确刷子积分的 partial→full 过渡）。
            return k / big_k;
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

    /// 各向异性摩擦椭圆约束（整轮最终约束点）。
    ///
    /// 在归一化半径 r ≤ 1 附近用 C1 连续饱和代替硬 `if r>1` 裁剪：
    /// 小 r 保持试探力原值，r 接近/超过 1 时单调趋近椭圆边界但永不越界。
    pub fn clip_ellipse(&self, fx: f32, fy: f32, f_max: f32, f_max_lat: f32) -> (f32, f32) {
        let fx_norm = fx / f_max.max(1e-9);
        let fy_norm = fy / f_max_lat.max(1e-9);
        let r = fx_norm.hypot(fy_norm);
        let scale = smooth_friction_scale(r);
        (fx * scale, fy * scale)
    }

    /// 局部刷毛单元的黏着/滑移 return mapping：把试探力平滑投影到局部摩擦上限。
    ///
    /// 契约：输入试探力 `trial_fx/trial_fy`（N）与局部 x/y 椭圆上限
    /// `lim_x/lim_y`（N）；返回**仍满足 `|f|<=lim` 的力**，且在椭圆边界处
    /// C1 连续（无硬截断）。任一轴上限为 0 时该轴力清零、另一轴独立平滑饱和
    /// （不会把整站清零）。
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
            let scale = smooth_friction_scale(r);
            (trial_fx * scale, trial_fy * scale)
        } else if lim_x > 1e-12 {
            let r = (trial_fx / lim_x).abs();
            let scale = smooth_friction_scale(r);
            (trial_fx * scale, 0.0)
        } else if lim_y > 1e-12 {
            let r = (trial_fy / lim_y).abs();
            let scale = smooth_friction_scale(r);
            (0.0, trial_fy * scale)
        } else {
            (0.0, 0.0)
        }
    }
}

/// 平滑 Stribeck 衰减：小 x 精确为 x²，x∈[0.85,1.15] 用五次 Hermite 过渡到 1，
/// 之后保持 1；函数与一阶/二阶导数在两端连续（C2）。
#[inline]
fn smooth_fade(phi: f32, drop: f32, phi_fade: f32) -> f32 {
    const X0: f32 = 0.85;
    const X1: f32 = 1.15;
    let x = phi.max(0.0) / phi_fade.max(1e-6);
    let s = if x <= X0 {
        x * x
    } else if x >= X1 {
        1.0
    } else {
        let span = X1 - X0;
        let t = (x - X0) / span;
        let y0 = X0 * X0;
        let m0 = 2.0 * X0 * span;
        let d0 = 2.0 * span * span;
        let h0 = 1.0 - 10.0 * t * t * t + 15.0 * t * t * t * t - 6.0 * t * t * t * t * t;
        let h1 = t - 6.0 * t * t * t + 8.0 * t * t * t * t - 3.0 * t * t * t * t * t;
        let h2 = 0.5 * t * t - 1.5 * t * t * t + 1.5 * t * t * t * t - 0.5 * t * t * t * t * t;
        let h3 = 10.0 * t * t * t - 15.0 * t * t * t * t + 6.0 * t * t * t * t * t;
        y0 * h0 + m0 * h1 + d0 * h2 + h3
    };
    1.0 - drop * s
}

/// 椭圆归一化半径 r 的连续摩擦过渡起点（r ≤ 此值时保持精确线弹性试探）。
///
/// 过渡带很窄：峰值处（r=1）只比严格 Coulomb 低约 0.05%，避免改变已标定的
/// `μ_peak`；同时把 `min(r,1)` 的导数跳变替换为 C1 连续饱和，便于后续
/// 轮速/轮胎力隐式 Newton 求解器拿到连续切线。
const SMOOTH_ELLIPSE_ONSET: f32 = 0.999;

/// 连续椭圆饱和的力缩放系数。
///
/// 输入归一化半径 `r = hypot(fx/f_max, fy/f_max_lat)`，返回乘到试探力上的
/// 系数；输出归一化幅值为 `g(r) = min(r,1)` 的 C1 近似：r≤onset 时 g=r；
/// r>onset 时 `g(r) = 1 - (1-onset)^2 / (r + 1 - 2·onset)`，单调趋近 1，
/// 一阶导数在 onset 处连续且始终 ≥0。
#[inline]
pub(crate) fn smooth_friction_scale(r: f32) -> f32 {
    if !r.is_finite() || r <= SMOOTH_ELLIPSE_ONSET {
        return 1.0;
    }
    let eps = 1.0 - SMOOTH_ELLIPSE_ONSET;
    let denom = (r + 1.0 - 2.0 * SMOOTH_ELLIPSE_ONSET).max(1e-12);
    let g = 1.0 - eps * eps / denom;
    g / r
}

/// 材料点的法向返回。两轴共用速度倍率，故椭圆的轴比不随滑速改变。
/// 记 L=p·μs，b_i ∝ K_i/L_i²（最小分量归一到 1），塑性乘子 λ≥0：
/// τ_i = trial_i/(1+λ b_i)，ds_i = λ b_i τ_i/K_i，故 ds 平行于 τ/L²。
/// 只需求一个标量根，不做内外两层椭圆投影迭代。
pub(super) struct PointReturn {
    pub trial: Vec2,
    pub k: Vec2,
    pub limit: Vec2,
    pub dynamic_ratio: f32,
    pub vc: f32,
}

#[derive(Clone, Copy)]
pub(super) struct Slide {
    pub stress: Vec2,
    pub slip: Vec2,
    pub jump: bool,
}

struct Equation {
    b: Vec2,
    z2: Vec2,
    w2: Vec2,
    floor2: f32,
}

impl PointReturn {
    /// 从静止选最小正根；续滑选与上一步滑速最近的正根。None 表示分支终止。
    pub fn solve(&self, h: f32, previous: f32, iterations: &mut u32) -> Result<Option<Slide>, ()> {
        let z = self.trial / self.limit;
        let r2 = z.length_squared();
        let floor2 = self.dynamic_ratio * self.dynamic_ratio;
        if r2 <= floor2 {
            return Ok(None);
        }
        let b = self.k / (self.limit * self.limit);
        let b = b / b.min_element();
        let w = self.trial / self.k * b / (self.vc * h);
        let eq = Equation {
            b,
            z2: z * z,
            w2: w * w,
            floor2,
        };
        let r = r2.sqrt();
        let hi = r / self.dynamic_ratio - 1.0;
        let mut nearest = None;
        let mut distance = f32::INFINITY;
        let mut consider = |lo: f32, upper: f32| {
            let lambda = eq.root(lo, upper.min(hi), iterations)?;
            let stress = self.trial / (Vec2::ONE + b * lambda);
            let slip = stress / self.k * (b * lambda);
            let speed = slip.length() / h;
            let difference = (speed - previous).abs();
            if difference < distance && speed > 0.0 {
                distance = difference;
                // 在衰减斜率峰值附近 (v≈0.6vc) 检查跨支。沿固定试应力
                // 方向增载，若 -d log μ/d log v > max(b)λ 则该处反折。
                // λ ≤ (v/μ) / min(L b/K)，用此充分条件触发二分重试。
                let pivot = 0.6 * self.vc;
                let crosses = (speed - pivot) * (previous - pivot) < 0.0;
                let jump = if crosses && floor2 < 1.0 {
                    let capacity = (self.limit * b / self.k).min_element();
                    let fade = ((1.0 + 0.36 * floor2) / 1.36).sqrt();
                    let weakening = (1.0 - floor2) * 0.6 / (1.36 * 1.36 * fade);
                    capacity * weakening > self.vc * h * b.max_element()
                } else {
                    false
                };
                nearest = Some(Slide { stress, slip, jump });
            }
            Ok(())
        };

        // -d log(μ)/d log(v) ≤ (1-d)/(1+d)，也 ≤ (1-d²)·v/(2vc)。
        // -d log(r)/d log(v) ≥ λ，且根上 λ ≥ (r_trial-1)/max(b)。
        // 常见的大滑移、弱衰减及恒 μ 情况只可能有一个向下过零的根。
        let drop = 1.0 - floor2;
        let d = self.dynamic_ratio;
        if r - 1.0 >= b.max_element() * (1.0 - d) / (1.0 + d)
            || drop * drop * eq.w2.element_sum() <= 4.0
        {
            if r2 > 1.0 {
                consider(0.0, hi)?;
            }
        } else {
            eq.isolate(&mut consider)?;
        }
        Ok(nearest)
    }
}

impl Equation {
    /// μ²/μs² = d² + (1-d²)/(1+v²/vc²)。返回平方残差及对 λ 的导数。
    #[inline]
    fn evaluate(&self, lambda: f32) -> (f32, f32) {
        let q = (Vec2::ONE + self.b * lambda).recip();
        let z2 = self.z2 * q * q;
        let w2 = self.w2 * q * q;
        let inv = 1.0 / (1.0 + lambda * lambda * w2.element_sum());
        let fade = (1.0 - self.floor2) * inv;
        let value = z2.element_sum() - (self.floor2 + fade);
        let slope = 2.0 * (fade * inv * lambda * w2.dot(q) - z2.dot(self.b * q));
        (value, slope)
    }

    /// 带区间保护的 Newton；不能仅凭步长判定收敛（短驻留时衰减很陡）。
    fn root(&self, mut lo: f32, mut hi: f32, iterations: &mut u32) -> Result<f32, ()> {
        // λ=0 恰在静态面时，右邻域残差为负，零根不属于续滑支路。
        let lower = self.evaluate(lo).0;
        // Bernstein subdivision may put the root exactly on a shared edge.
        // A one-ulp sign error there must not reverse the search direction.
        if lo > 0.0 && lower.abs() <= 1.5e-6 {
            return Ok(lo);
        }
        let descending = lower > 0.0;
        let mut x = if lo == 0.0 && descending {
            // 以静态面起步，保留刚越界时很小的塑性增量。
            ((self.z2.element_sum().sqrt() - 1.0) / self.b.max_element()).max(0.0)
        } else {
            (lo + hi) * 0.5
        };
        // Sub-nanosecond intervals can occur between nearly coincident edges.
        // The continued sliding root then has λ ~ h (often < 1e-7). Reserve
        // enough bisections to resolve its relative error, not just its magnitude.
        for i in 0..56 {
            *iterations += 1;
            let (value, slope) = self.evaluate(x);
            if value.abs() <= 1.5e-6 && x > 0.0 {
                return Ok(x);
            }
            if (value > 0.0) == descending {
                lo = x;
            } else {
                hi = x;
            }
            let next = x - value / slope;
            x = if i < 8 && next > lo && next < hi {
                next
            } else {
                (lo + hi) * 0.5
            };
        }
        Err(())
    }

    /// 仅在可能多根的窄区间使用。消去正分母：D=∏(1+b_i λ)²，
    /// r²=Z/D，(v/vc)²=λ²W/D，P=(Z-D)D + λ²(Z-d²D)W。
    /// 令 t=λ/(1+λ)，P 的幂系数除以二项式系数即 (1-t)^8 P 的
    /// Bernstein 系数。按符号变化数隔离根，避免等距扫速漏掉折点旁的近根。
    fn isolate(&self, visit: &mut impl FnMut(f32, f32) -> Result<(), ()>) -> Result<(), ()> {
        let a = self.b.x + self.b.y;
        let b = self.b.x * self.b.y;
        let denom = [1.0, 2.0 * a, a * a + 2.0 * b, 2.0 * a * b, b * b];
        let other = Vec2::new(self.b.y, self.b.x);
        let quadratic = |v: Vec2| [v.element_sum(), 2.0 * v.dot(other), v.dot(other * other)];
        let z = quadratic(self.z2);
        let w = quadratic(self.w2);
        let mut coeff = [0.0; 9];
        for i in 0..5 {
            let zi = if i < 3 { z[i] } else { 0.0 };
            for j in 0..5 {
                coeff[i + j] += (zi - denom[i]) * denom[j];
            }
            for j in 0..3 {
                coeff[i + j + 2] += (zi - self.floor2 * denom[i]) * w[j];
            }
        }
        for (c, binom) in coeff
            .iter_mut()
            .zip([1., 8., 28., 56., 70., 56., 28., 8., 1.])
        {
            *c /= binom;
        }
        Self::split(coeff, 0.0, 1.0, 0, visit)
    }

    fn split(
        mut c: [f32; 9],
        lo: f32,
        hi: f32,
        depth: u32,
        visit: &mut impl FnMut(f32, f32) -> Result<(), ()>,
    ) -> Result<(), ()> {
        let mut changes = 0;
        let mut last = 0.0;
        for x in c {
            if x != 0.0 {
                changes += u32::from(last != 0.0 && (last > 0.0) != (x > 0.0));
                last = x;
            }
        }
        if changes == 0 {
            return Ok(());
        }
        if changes == 1 {
            return visit(lo / (1.0 - lo), hi / (1.0 - hi));
        }
        if depth == 48 {
            return Err(());
        }
        let mut left = [0.0; 9];
        left[0] = c[0];
        for i in 1..=8 {
            for j in 0..=8 - i {
                c[j] = 0.5 * (c[j] + c[j + 1]);
            }
            left[i] = c[0];
        }
        let mid = 0.5 * (lo + hi);
        Self::split(left, lo, mid, depth + 1, visit)?;
        if c[0] == 0.0 {
            visit(mid / (1.0 - mid), mid / (1.0 - mid))?;
        }
        Self::split(c, mid, hi, depth + 1, visit)
    }
}
