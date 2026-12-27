//! 松弛维度（relaxation）：集总胎体/带束层切向一阶松弛。
//!
//! # 接口契约
//! [`RelaxationModel`] 只负责单点/胎体集总的切向状态更新，**不除以速度分母**：
//!
//! ```text
//! du/dt = v_slip - (|v_long| / L) · u
//! u[n+1] = u_eq + (u[n] - u_eq)·exp(-|v_long|·dt/L)
//! u_eq   = v_slip·L / |v_long|
//! ```
//!
//! 采用该线性 ODE 的**指数积分器**（解析稳态 + 指数衰减），而非隐式欧拉：
//! 对任意 dt 无条件稳定，且不会在大步长下低估松弛时间常数或产生过冲；
//! 当 `|v_long|→0` 时自然退化为 `u += dt·v_slip`（静态蠕变/驻车保持）。
//!
//! * [`RelaxationModel::is_valid_input`]：输入有效性契约（有限、Fz>1、dt>0）。
//! * [`RelaxationModel::advance`]：输入 `sigma_long/sigma_lat`（来自摩擦/几何/胶料
//!   的归一化滑移标定），输出更新后的归一化滑移 `[sx, sy]`，同时写回
//!   [`TirePatchState`]；深滑移按 `PHI_CAP` 径向限幅。
//! * 本层不计算力/力矩，也不做纯滑移分母 `v_long` 的除法。

use crate::tire_profile::TireProfile;

use super::types::{PHI_CAP, TireInput, TirePatchState};

/// 纵/侧向集总松弛长度模型。
#[derive(Clone, Copy, Debug)]
pub struct RelaxationModel {
    long_length_m: f32,
    lat_length_m: f32,
}

impl RelaxationModel {
    /// 指数积分器的稳定标量更新。
    ///
    /// 对 `u' = v - k·u`（常系数）精确解为：
    /// `u(t+dt) = u·e^{-k dt} + v·dt·(1-e^{-k dt})/(k dt)`。
    /// 这里用 `exp_m1` 计算小 `x` 的 `(1-e^{-x})/x`，避免消去误差；`x` 极小时
    /// 直接退化为显式增量（此时 `k·dt` 对状态变化可忽略）。
    #[inline]
    fn integrate_component(u: f32, v_slip: f32, k: f32, dt: f32) -> f32 {
        let x = k * dt;
        if !x.is_finite() || x <= 1e-6 {
            return u + v_slip * dt;
        }
        let alpha = (-x).exp();
        let one_minus_over_x = if x < 1e-4 {
            -(-x).exp_m1() / x
        } else {
            (1.0 - alpha) / x
        };
        u * alpha + v_slip * dt * one_minus_over_x
    }

    /// 从轮胎档案读取并钳制纵/侧向松弛长度（m）：有限时夹在 `0.02..=1.0`，
    /// 非法时分别回退 `0.12 / 0.18`。
    pub fn from_profile(profile: &TireProfile) -> Self {
        let long = profile.relaxation_length_long_m;
        let lat = profile.relaxation_length_lat_m;
        Self {
            long_length_m: if long.is_finite() {
                long.clamp(0.02, 1.0)
            } else {
                0.12
            },
            lat_length_m: if lat.is_finite() {
                lat.clamp(0.02, 1.0)
            } else {
                0.18
            },
        }
    }

    /// 返回 `(L_long, L_lat)`，单位 m。
    pub fn lengths(&self) -> (f32, f32) {
        (self.long_length_m, self.lat_length_m)
    }

    pub fn relax_length_long(&self) -> f32 {
        self.long_length_m
    }

    pub fn relax_length_lat(&self) -> f32 {
        self.lat_length_m
    }

    /// 输入有效性契约：载荷有限且 >1 N，dt 有限且 >0，三个速度有限。
    pub fn is_valid_input(input: &TireInput, dt: f32) -> bool {
        input.fz.is_finite()
            && input.fz > 1.0
            && dt.is_finite()
            && dt > 0.0
            && input.v_long.is_finite()
            && input.v_lat.is_finite()
            && input.wheel_surface_speed.is_finite()
    }

    /// 推进一阶松弛状态并返回归一化滑移 `[sx, sy]`。
    ///
    /// 契约：调用前须通过 [`Self::is_valid_input`]；`sigma_long/sigma_lat` 是由
    /// 摩擦/几何/胶料层算出的峰值归一化滑移标定。更新后的挠度写回 `state.u`，
    /// 若 phi 超过 `PHI_CAP` 则按径向比例缩放（保持方向），返回缩放后的
    /// `u/L`。
    pub fn advance(
        &self,
        state: &mut TirePatchState,
        input: &TireInput,
        dt: f32,
        sigma_long: f32,
        sigma_lat: f32,
    ) -> [f32; 2] {
        let l_long = self.long_length_m;
        let l_lat = self.lat_length_m;
        let v_sx = input.wheel_surface_speed - input.v_long;
        let v_sy = -input.v_lat;
        let k_long = input.v_long.abs() / l_long;
        let k_lat = input.v_long.abs() / l_lat;
        let mut u0 = Self::integrate_component(state.u[0], v_sx, k_long, dt);
        let mut u1 = Self::integrate_component(state.u[1], v_sy, k_lat, dt);
        if !u0.is_finite() || !u1.is_finite() {
            u0 = 0.0;
            u1 = 0.0;
        }

        // 深滑移径向限幅：把归一化滑移大小 φ 限制在 PHI_CAP 内，保持方向不变。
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
        [u0 / l_long, u1 / l_lat]
    }
}
