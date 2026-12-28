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

use glam::Vec2;

use super::friction::PointReturn;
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

/// 材料点短期状态。两个向量均在同一前/右切向基下，由输运层换基。
#[derive(Clone, Copy, Debug, Default)]
pub struct PointState {
    /// 弹性挠度 (m)，不含外倾偏置。
    pub u: Vec2,
    /// 最后一次塑性滑速 (m/s)，零向量即黏着。
    pub velocity: Vec2,
}

#[derive(Clone, Copy, Debug, Default)]
pub struct PointStep {
    pub state: PointState,
    /// 步末应力 (Pa)，包含外倾偏置。
    pub stress: Vec2,
    pub slip_m: f32,
    /// 以下各项均为 J/m²。仅 heat 进入热源。
    pub heat: f32,
    /// 外部切向输入功（应力梯形求积）。
    pub work: f32,
    /// 卸载/清除的储能。
    pub release: f32,
    /// 偏置对弹性挠度做功，按 work - bias_work 核对储能与耗散。
    pub bias_work: f32,
    pub iterations: u32,
    pub jumps: u32,
}

#[derive(Clone, Copy, Debug)]
pub enum PointError {
    InvalidInput,
    NoConvergence,
    NegativeDissipation,
}

/// 按车轮或切片预计算。压力只用于局部 p·μ 上限和外倾推力。
#[derive(Clone, Copy, Debug)]
pub struct PointLaw {
    /// 单位面积刚度 (N/m³)，与瞬时载荷、材料点数和路面无关。
    pub k: Vec2,
    /// 两轴静摩擦系数，已含路面和整轮温度倍率。
    pub mu: Vec2,
    pub dynamic_ratio: f32,
    /// 衰减特征速度 (m/s)。
    pub vc: f32,
    /// 单位压力的侧向外倾偏置。
    pub bias: f32,
}

impl PointLaw {
    pub fn new(tire: &super::BrushTire, fz: f32, surface_thermal: f32, camber: f32) -> Self {
        let a = tire.contact_half_length_m;
        let width = tire.profile.width_m;
        let f = &tire.friction;
        // 名义小滑移斜率 = 3 μ Fz / (σ_peak · shape_peak)。新刷毛从前缘
        // 起线性累积挠度，积分 K·(a-x)·width dx = 2 K a² width。
        let slope = Vec2::new(
            tire.rubber.contact_area_long(a, width) / f.shape_peak,
            tire.rubber.contact_area_lat(a, width) / f.shape_peak_lat,
        );
        let mu =
            Vec2::new(1.0, f.lat_mu_with_camber(camber)) * (f.mu_for_load(fz) * surface_thermal);
        // 暂借该类别的纵向深滑平台，保持椭圆轴比。8 m/s 是 20 m/s
        // 名义工况峰值的迁移标定值，不是实测胶料参数。
        let dynamic_ratio = f.fade_long(4.0);
        let bias = -f.camber_thrust_coeff() * camber;
        Self {
            k: slope / (2.0 * a * a * width),
            mu,
            dynamic_ratio,
            vc: 8.0,
            bias: bias.signum() * bias.abs().min(mu.y * dynamic_ratio),
        }
    }

    pub fn constant_mu(mut self) -> Self {
        self.dynamic_ratio = 1.0;
        self
    }

    pub fn energy(&self, state: PointState) -> f32 {
        0.5 * state.u.dot(self.k * state.u)
    }

    /// displacement = ∫(ωR−Vx, −Vy−yaw_rate·x) dt，h 为实际接触时长。
    pub fn step(
        &self,
        mut old: PointState,
        mut displacement: Vec2,
        h: f32,
        pressure: f32,
    ) -> Result<PointStep, PointError> {
        if !old.u.is_finite()
            || !old.velocity.is_finite()
            || !displacement.is_finite()
            || !pressure.is_finite()
            || !h.is_finite()
            || h <= 0.0
            || !self.k.is_finite()
            || self.k.min_element() <= 0.0
            || !self.mu.is_finite()
            || !self.bias.is_finite()
            || !(self.dynamic_ratio > 0.0 && self.dynamic_ratio <= 1.0)
            || !self.vc.is_finite()
            || self.vc <= 0.0
        {
            return Err(PointError::InvalidInput);
        }
        let mut limit = self.mu * pressure;
        if pressure <= 0.0 || limit.max_element() <= 0.0 {
            return Ok(PointStep {
                release: self.energy(old),
                ..Default::default()
            });
        }
        let mut bias = Vec2::Y * (self.bias * pressure);
        let mut release = 0.0;
        // 退化轴直接卸载；保留另一轴的一维返回，不用极小分母代替零上限。
        if limit.min_element() <= 0.0 {
            let i = usize::from(limit.y <= 0.0);
            release = 0.5 * self.k[i] * old.u[i] * old.u[i];
            old.u[i] = 0.0;
            old.velocity[i] = 0.0;
            displacement[i] = 0.0;
            bias[i] = 0.0;
            limit[i] = limit[1 - i];
        }
        let mut result = self.advance(old, displacement, h, limit, bias, 0)?;
        result.release += release;
        if !result.state.u.is_finite()
            || !result.state.velocity.is_finite()
            || !result.stress.is_finite()
            || !result.heat.is_finite()
            || !result.work.is_finite()
            || !result.release.is_finite()
            || !result.bias_work.is_finite()
            || !result.slip_m.is_finite()
        {
            return Err(PointError::NoConvergence);
        }
        Ok(result)
    }

    fn advance(
        &self,
        old: PointState,
        d: Vec2,
        h: f32,
        limit: Vec2,
        bias: Vec2,
        depth: u32,
    ) -> Result<PointStep, PointError> {
        const STOP: f32 = 1e-4;
        const MIN_H: f32 = 1.0 / 16000.0;
        let u = old.u + d;
        let trial = self.k * u + bias;
        let inside = (trial / limit).length_squared() <= 1.0 + 4.0 * f32::EPSILON;
        let sliding = old.velocity.length_squared() > STOP * STOP;
        let elastic = || PointStep {
            state: PointState {
                u,
                velocity: Vec2::ZERO,
            },
            stress: trial,
            work: (self.k * (old.u + u) * 0.5 + bias).dot(d),
            bias_work: bias.dot(d),
            ..Default::default()
        };
        if !sliding && inside {
            return Ok(elastic());
        }

        // 试应力的屈服法向反转：在线性路径上定位其沿旧滑向的零点。
        // 若零点可黏着，以此状态从零速重新加载，不把反向滑动接到旧支路。
        let direction = old.velocity / (limit * limit);
        let end = trial.dot(direction);
        let reversed = sliding && end <= 0.0;
        if reversed {
            if inside {
                return Ok(elastic());
            }
            let start = (self.k * old.u + bias).dot(direction);
            if start > 0.0 && end < 0.0 {
                let t = start / (start - end);
                let stop = PointState {
                    u: old.u + d * t,
                    velocity: Vec2::ZERO,
                };
                if t < 1.0 && ((self.k * stop.u + bias) / limit).length_squared() <= 1.0 {
                    let mut next =
                        self.advance(stop, d * (1.0 - t), h * (1.0 - t), limit, bias, depth + 1)?;
                    next.work += (self.k * (old.u + stop.u) * 0.5 + bias).dot(d * t);
                    next.bias_work += bias.dot(d * t);
                    return Ok(next);
                }
            }
        }
        let previous = if sliding && !reversed {
            old.velocity.length()
        } else {
            0.0
        };
        let map = PointReturn {
            trial,
            k: self.k,
            limit,
            dynamic_ratio: self.dynamic_ratio,
            vc: self.vc,
        };
        let mut iterations = 0;
        // 恒速续滑的旧解若仍满足流动法则，直接保留它。折点附近反复
        // 投影同一个解会放大 f32 舍入误差，甚至误跳到另一个根。
        let start_stress = self.k * old.u + bias;
        if previous > 0.0 && d == old.velocity * h {
            let normal = start_stress / (limit * limit);
            let ratio2 = self.dynamic_ratio * self.dynamic_ratio;
            let fade2 = ratio2 + (1.0 - ratio2) / (1.0 + (previous / self.vc).powi(2));
            if ((start_stress / limit).length_squared() - fade2).abs() <= 1.5e-6
                && (normal.normalize_or_zero() - old.velocity / previous).length_squared() < 1e-10
            {
                let heat = start_stress.dot(d);
                return Ok(PointStep {
                    state: old,
                    stress: start_stress,
                    slip_m: d.length(),
                    heat,
                    work: heat,
                    ..Default::default()
                });
            }
        }
        let mut solution = map.solve(h, previous, &mut iterations);
        // 各向异性返回会旋转法向；还须检查投影后的真实塑性滑向。
        if previous > 0.0 && matches!(solution, Ok(Some(s)) if s.slip.dot(old.velocity) <= 0.0) {
            if inside {
                return Ok(PointStep {
                    iterations,
                    ..elastic()
                });
            }
            solution = map.solve(h, 0.0, &mut iterations);
        }
        let lost = match solution {
            Ok(Some(s)) => s.jump,
            Ok(None) => previous > STOP && self.dynamic_ratio < 1.0,
            Err(()) => true,
        };
        if lost && depth < 4 && 0.5 * h >= MIN_H {
            let first = self.advance(old, d * 0.5, h * 0.5, limit, bias, depth + 1)?;
            let mut last = self.advance(first.state, d * 0.5, h * 0.5, limit, bias, depth + 1)?;
            last.iterations += iterations + first.iterations;
            last.jumps += first.jumps;
            last.slip_m += first.slip_m;
            last.work += first.work;
            last.bias_work += first.bias_work;
            last.heat += first.heat;
            last.release += first.release;
            return Ok(last);
        }
        let slide = solution.map_err(|_| PointError::NoConvergence)?;
        if inside && (lost || slide.is_none_or(|s| s.slip.length_squared() <= (STOP * h).powi(2))) {
            return Ok(PointStep {
                iterations,
                jumps: u32::from(lost),
                ..elastic()
            });
        }
        let slide = slide.ok_or(PointError::NoConvergence)?;
        let stress = slide.stress;
        let heat = stress.dot(slide.slip);
        if heat < 0.0 {
            return Err(PointError::NegativeDissipation);
        }
        let state = PointState {
            u: (stress - bias) / self.k,
            velocity: slide.slip / h,
        };
        // 降压后原应力已不可行。塑性位移上从旧到新应力的卸载三角形
        // 只计释放，不把弹簧损失的全部储能都当成摩擦热。
        let release = if (start_stress / limit).length_squared() > 1.0 + 4.0 * f32::EPSILON {
            0.5 * (start_stress - stress).dot(slide.slip).max(0.0)
        } else {
            0.0
        };
        Ok(PointStep {
            state,
            stress,
            heat,
            release,
            iterations,
            jumps: u32::from(lost),
            slip_m: slide.slip.length(),
            work: ((start_stress + stress) * 0.5).dot(d),
            bias_work: bias.dot(state.u - old.u),
        })
    }
}

#[cfg(test)]
#[path = "point_tests.rs"]
mod tests;
