//! 数值离散维度（discretization）：分布式 2D 接触印迹的半拉格朗日推进。
//!
//! # 接口契约
//! [`FootprintStepper`] 只负责**数值离散与推进**：
//! * [`FootprintGrid::build`]：由印迹半长 `a(Fz)`、纵向速度/轮面速度、dt 生成固定
//!   `FOOTPRINT_NX` 站的网格权重（抛物线压力归一化）、位置 `x`、对流步长
//!   `flow` 与滚动方向；
//! * [`sample_upstream`]：半拉格朗日上游采样（印迹外为 0，内部线性插值）；
//! * [`FootprintStepper::step_slice`]：输入截面状态 [`FootprintSliceState`] 与
//!   [`FootprintInput`]，按接口调用
//!   * 接触标定 [`crate::sim::tire::contact::contact_scales`]（几何/胶料/摩擦），
//!   * 胶料线弹性 [`TreadRubberConstitutive::elastic_stress`]，
//!   * 摩擦局部投影 [`FrictionModel::project_local`] 与最终椭圆
//!     [`FrictionModel::clip_ellipse`]，
//!
//!   推进印迹材料对流并返回该截面 [`TireForce`]。本层不改变解析 oracle 的
//!   力-滑移公式；稳态与解析 `force_from_normalized_slip` 只差 Nx 离散误差。

use super::contact::contact_scales;
use super::friction::FrictionModel;
use super::geometry::ContactPatchGeometry;
use super::rubber::TreadRubberConstitutive;
use super::types::{FOOTPRINT_NX, FootprintInput, FootprintSliceState, TireForce};

/// 半拉格朗日对流每个内部子步最多跨越的网格单元数（CFL 限制）。
const FOOTPRINT_MAX_CFL_CELLS: f32 = 0.5;
/// 单个外部步允许的最大内部子步数，避免异常 dt 造成无界开销。
const FOOTPRINT_MAX_SUBSTEPS: usize = 16;

/// 固定 `FOOTPRINT_NX` 站的印迹网格与滚动对流参数。
#[derive(Clone, Copy, Debug)]
pub struct FootprintGrid {
    pub dy: f32,
    /// 归一化抛物线压力权重（和 = 1）。
    pub weight: [f32; FOOTPRINT_NX],
    /// 每站在轮胎坐标系中的纵向位置 `x`（m）；前缘正/后缘负。
    pub x: [f32; FOOTPRINT_NX],
    /// 本步沿 y 的对流距离（网格 y∈[0,2]）。
    pub flow: f32,
    /// 滚动方向（+1/-1），用于 `x` 映射与倒车力矩反向。
    pub direction: f32,
}

impl FootprintGrid {
    /// 构造印迹网格。
    ///
    /// 契约：`half_length` 是接触印迹半长（m）；返回 `None` 仅当权重归一化
    /// 非有限/非正（理论上不会发生，作为数值安全出口）。`flow` 被限制到 8 格，
    /// 参考对流速度为 `|v_long|`，与解析归一化滑移使用同一参考速度。
    pub fn build(half_length: f32, v_long: f32, wheel_surface_speed: f32, dt: f32) -> Option<Self> {
        let dy = 2.0 / FOOTPRINT_NX as f32;
        let mut weight = [0.0f32; FOOTPRINT_NX];
        let mut weight_sum = 0.0f32;
        for i in 0..FOOTPRINT_NX {
            let y = (i as f32 + 0.5) * dy;
            let raw = 0.75 * y * (2.0 - y) * dy;
            weight[i] = raw;
            weight_sum += raw;
        }
        if !weight_sum.is_finite() || weight_sum <= 0.0 {
            return None;
        }
        for w in weight.iter_mut() {
            *w /= weight_sum;
        }

        let v_abs_long = v_long.abs();
        let flow = if v_abs_long > 1e-5 {
            (v_abs_long * dt / half_length.max(1e-4)).min(8.0)
        } else {
            0.0
        };
        let direction = if v_abs_long > 1e-4 {
            if v_long >= 0.0 { 1.0 } else { -1.0 }
        } else if wheel_surface_speed.abs() > 1e-4 {
            if wheel_surface_speed >= 0.0 {
                1.0
            } else {
                -1.0
            }
        } else {
            1.0
        };

        let mut x = [0.0f32; FOOTPRINT_NX];
        for i in 0..FOOTPRINT_NX {
            let y = (i as f32 + 0.5) * dy;
            x[i] = direction * half_length * (1.0 - y);
        }
        Some(Self {
            dy,
            weight,
            x,
            flow,
            direction,
        })
    }
}

/// 沿印迹采样旧挠度（前/后缘外为 0，内部线性插值；半拉格朗日上游取值）。
#[inline]
pub fn sample_upstream(u: &[f32; FOOTPRINT_NX], y_src: f32, dy: f32) -> f32 {
    if y_src <= 0.0 || y_src >= 2.0 {
        return 0.0;
    }
    let pos = y_src / dy; // 网格中心在 pos = 0.5, 1.5, ...
    if pos < 0.5 {
        u[0] * (pos / 0.5)
    } else if pos >= FOOTPRINT_NX as f32 - 0.5 {
        let t = (FOOTPRINT_NX as f32 - pos) / 0.5;
        u[FOOTPRINT_NX - 1] * t
    } else {
        let j = ((pos - 0.5).floor() as usize).min(FOOTPRINT_NX - 2);
        let t = pos - (j as f32 + 0.5);
        u[j] * (1.0 - t) + u[j + 1] * t
    }
}

/// 分布式印迹的数值推进接口。
pub struct FootprintStepper<'a> {
    pub geometry: &'a ContactPatchGeometry,
    pub rubber: &'a TreadRubberConstitutive,
    pub friction: &'a FrictionModel,
    /// 半胎宽（profile.width_m）。
    pub width_m: f32,
}

impl<'a> FootprintStepper<'a> {
    /// 按每个子步的对流 CFL 计算内部子步数（`min(1..=16)`）。
    ///
    /// 外部 dt 过大时，半拉格朗日一步跨越整个印迹会带来明显数值耗散/相位误差；
    /// 这里只把时间步细分，不改变任何物理系数或稳态方程。
    fn substep_count(&self, input: &FootprintInput, dt: f32) -> usize {
        if !dt.is_finite()
            || dt <= 0.0
            || !input.v_long.is_finite()
            || !input.fz_total.is_finite()
            || input.fz_total <= 1.0
        {
            return 1;
        }
        let a = self.geometry.half_length_at(input.fz_total);
        let advance_y = input.v_long.abs() * dt / a.max(1e-4);
        let dy = 2.0 / FOOTPRINT_NX as f32;
        let cells = advance_y / dy;
        let raw = (cells / FOOTPRINT_MAX_CFL_CELLS).ceil();
        if !raw.is_finite() || raw <= 1.0 {
            1
        } else if raw >= FOOTPRINT_MAX_SUBSTEPS as f32 {
            FOOTPRINT_MAX_SUBSTEPS
        } else {
            raw as usize
        }
    }

    /// 推进一个横向截面的 `FOOTPRINT_NX` 站，更新 `state` 并返回截面力。
    ///
    /// 接口契约与单步求解相同；当外部 `dt` 使对流传导数超过半个网格单元时，
    /// 内部自动等分 `dt` 为多个 CFL 子步（最多 16 个），逐步推进状态并返回
    /// 最后子步的截面力。子步不改变物理时间、不引入人工阻尼，只提高半拉格朗日
    /// 对流与局部黏着/滑移投影的时间分辨率。
    ///
    /// 契约（按顺序）：
    /// 1. 校验输入（有限、Fz_total/Fz_slice > 1、dt>0、附着倍率>0），无效则清空
    ///    状态并返回 0 力；
    /// 2. 用总 Fz 标定接触几何与归一化滑移，用 `fz_slice` 缩放局部摩擦上限与
    ///    截面刚度（`load_frac = fz_slice/fz_total`）；
    /// 3. 半拉格朗日对流 + 每站线弹性试探 + 局部椭圆投影，写回已投影挠度；
    /// 4. camber thrust 作用于截面中心，最终 `(Fx, Fy)` 统一椭圆裁剪并同步缩放
    ///    `Mz`；`trail_m = -Mz/Fy`（可正可负）。
    pub fn step_slice(
        &self,
        state: &mut FootprintSliceState,
        input: FootprintInput,
        dt: f32,
    ) -> TireForce {
        let substeps = self.substep_count(&input, dt);
        if substeps <= 1 {
            return self.step_slice_once(state, input, dt);
        }
        let sub_dt = dt / substeps as f32;
        let mut force = TireForce::default();
        for _ in 0..substeps {
            force = self.step_slice_once(state, input, sub_dt);
        }
        force
    }

    fn step_slice_once(
        &self,
        state: &mut FootprintSliceState,
        input: FootprintInput,
        dt: f32,
    ) -> TireForce {
        let valid = input.fz_total.is_finite()
            && input.fz_total > 1.0
            && input.fz_slice.is_finite()
            && input.fz_slice > 1.0
            && dt.is_finite()
            && dt > 0.0
            && input.v_long.is_finite()
            && input.v_lat.is_finite()
            && input.v_lat_grad.is_finite()
            && input.wheel_surface_speed.is_finite()
            && input.surface_mu_scale.is_finite()
            && input.surface_mu_scale > 0.0;
        if !valid {
            state.clear();
            return TireForce::default();
        }
        let fz = input.fz_total;
        let fz_slice = input.fz_slice;
        let mu = self.friction.mu_for_load(fz) * input.surface_mu_scale;
        let f_max_slice = mu * fz_slice;
        if !f_max_slice.is_finite() || f_max_slice <= 0.0 {
            state.clear();
            return TireForce::default();
        }
        let lat_mu = self.friction.lat_mu_with_camber(input.camber_rad);
        let f_max_lat_slice = f_max_slice * lat_mu;
        let a = self.geometry.half_length_at(fz);
        let scales = contact_scales(
            fz,
            input.surface_mu_scale,
            input.camber_rad,
            self.geometry,
            self.rubber,
            self.friction,
            self.width_m,
        );
        let load_frac = (fz_slice / fz).clamp(0.0, 1.0);
        let k = self.rubber.local_slice_stiffness(
            self.width_m,
            load_frac,
            self.friction.shape_peak,
            self.friction.shape_peak_lat,
        );
        let k_long = k[0];
        let k_lat = k[1];
        if k_long <= 0.0 || k_lat <= 0.0 {
            state.clear();
            return TireForce::default();
        }
        let grid = match FootprintGrid::build(a, input.v_long, input.wheel_surface_speed, dt) {
            Some(grid) => grid,
            None => {
                state.clear();
                return TireForce::default();
            }
        };

        let ws = input.wheel_surface_speed;
        let v_abs_long = input.v_long.abs();
        // 与解析 oracle / steady_force 同一规范化：sx = v_slip/|v_long|。
        // 对流与归一化共用 |v_long|，避免有限滑移时出现 κ/(1+κ) 的混合约定。
        let v_ref = v_abs_long.max(1e-5);
        let v_slip_long = ws - input.v_long;
        let v_slip_lat_center = -input.v_lat;
        let sx_slip = v_slip_long / v_ref;
        let sy_slip = v_slip_lat_center / v_ref;
        let phi_comb = (sx_slip.abs() / scales.sigma_long.max(1e-6))
            .hypot(sy_slip.abs() / scales.sigma_lat.max(1e-6));
        let fade_x = self.friction.fade_long(phi_comb);
        let fade_y = self.friction.fade_lat(phi_comb);

        let source_long = v_slip_long;
        let inv_shape_x = 1.0 / self.friction.shape_peak.max(1e-6);
        let inv_shape_y = 1.0 / self.friction.shape_peak_lat.max(1e-6);

        let old = *state;
        let mut fx_sum = 0.0f32;
        let mut fy_sum = 0.0f32;
        let mut mz_sum = 0.0f32;
        for i in 0..FOOTPRINT_NX {
            let y = (i as f32 + 0.5) * grid.dy;
            let x = grid.x[i];
            let y_src = y - grid.flow;
            let u_long_trial = sample_upstream(&old.u_long, y_src, grid.dy) + source_long * dt;
            let v_lat_i = input.v_lat + input.v_lat_grad * x;
            let source_lat = -v_lat_i;
            let u_lat_trial = sample_upstream(&old.u_lat, y_src, grid.dy) + source_lat * dt;

            let trial = self
                .rubber
                .elastic_stress(k_long, k_lat, u_long_trial, u_lat_trial);
            let fx_t = trial[0];
            let fy_t = trial[1];
            let lim_x = f_max_slice * fade_x * grid.weight[i] * inv_shape_x;
            let lim_y = f_max_lat_slice * fade_y * grid.weight[i] * inv_shape_y;
            let (fx, fy) = self.friction.project_local(fx_t, fy_t, lim_x, lim_y);
            let u = self.rubber.deflection_for_stress(k_long, k_lat, fx, fy);
            state.u_long[i] = u[0];
            state.u_lat[i] = u[1];
            fx_sum += fx;
            fy_sum += fy;
            mz_sum += x * fy;
        }
        if !fx_sum.is_finite()
            || !fy_sum.is_finite()
            || !mz_sum.is_finite()
            || state.u_long.iter().any(|v| !v.is_finite())
            || state.u_lat.iter().any(|v| !v.is_finite())
        {
            state.clear();
            return TireForce::default();
        }

        // Camber thrust 作用在截面接触中心（不产生 local Mz），与解析 oracle
        // 一样最后统一裁到 (f_max_slice, f_max_lat_slice) 各向异性椭圆。
        let camber = if input.camber_rad.is_finite() {
            input.camber_rad
        } else {
            0.0
        };
        let fy_cam = -self.friction.camber_thrust_coeff() * camber * fz_slice;
        let fy_total_pre = fy_sum + fy_cam;
        let r_pre =
            (fx_sum / f_max_slice.max(1e-9)).hypot(fy_total_pre / f_max_lat_slice.max(1e-9));
        let (fx, fy) =
            self.friction
                .clip_ellipse(fx_sum, fy_total_pre, f_max_slice, f_max_lat_slice);
        let clip_scale = if r_pre > 1.0 { 1.0 / r_pre } else { 1.0 };
        let mz = mz_sum * clip_scale;
        let trail_m = if fy.abs() > 1e-3 { -mz / fy } else { 0.0 };
        let slide_ratio = ((phi_comb - 1.0) / 1.5).clamp(0.0, 1.0);
        TireForce {
            fx,
            fy,
            mz,
            slide_ratio,
            phi: phi_comb,
            trail_m,
        }
    }
}
