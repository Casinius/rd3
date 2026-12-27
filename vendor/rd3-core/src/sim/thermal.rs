//! 轮胎热状态（胎温/胎压 → 附着）与制动热状态（刹车盘温度 → 热衰退）。
//!
//! 所有状态都是每轮独立的，**确定性**：没有随机、没有墙钟，只由 1 kHz 固定步长的
//! 滑移功率与对流散热驱动。
//!
//! # 标定约定（关键）
//!
//! * 初始状态：胎温 = 环境温度 20°C、刹车盘温度 = 20°C。
//! * `μ(T)` 曲线在 20°C 处**恰好等于 1.0**：这样车队/测试/回归基线里的
//!   `μ_peak` 语义不变（`μ_peak` 就是 20°C 冷胎的峰值附着），热状态是叠加在
//!   其上的动态项。
//! * 刹车衰退 `brake_fade` 在 20°C 处也是 1.0。
//!
//! # 物理量级
//!
//! 胎温热容 `C_tire = 2.0 kJ/K`（225 宽轮胎约 10 kg 橡胶+轮辋热容），
//! 静止自然对流 `k = 20 W/K`（时间常数 100 s）；行驶时迎面气流带来
//! 额外强制散热，每 1 m/s 车速增加 `1 W/K`（约 30 m/s 时时间常数降至
//! 40 s），滑移积累的热量会在正常行驶中逐渐散掉。
//! 所以「冷胎 → 最佳工作温 80°C」需要约 6×10⁴ J 的滑移功，相当于 3 秒内
//! 持续侧滑 20 kW —— 比赛中两三圈才能热起来，符合真实。
//!
//! 刹车盘热容 `C_brake = 1.2 kJ/K`，散热 `k = 30 W/K`（时间常数 40 s），
//! 衰退起点 400°C、完全衰退（×0.55）在 700°C：连续重刹 3-4 次足以上到
//! 500°C 以上，山道/赛道重刹后明显体验得到。
//!
//! 胎压：理想气体 `p ∝ T`（绝对温度），胎压用来给出**下调**的附着上限——
//! 过高胎压让接地印迹变窄、侧偏刚度下降并轻微掉 μ，过低让印迹变软、
//! 滚动阻力上升。两者在 20°C 处都归一化为 1.0，只在偏离基准温度很大时生效。

/// 环境/冷态温度（°C）。初始态 = 此值，此时 μ 乘子 = 1.0。
pub const AMBIENT_C: f32 = 20.0;

/// 轮胎热容量（J/K）。
const TIRE_HEAT_CAPACITY_J_PER_K: f32 = 2000.0;
/// 轮胎静止时对空气的一阶换热系数（W/K）。
const TIRE_COOLING_W_PER_K: f32 = 20.0;
/// 行驶气流带来的附加轮胎换热系数（每 m/s 车速增加的 W/K）。
const TIRE_AIRFLOW_COOLING_W_PER_K_PER_MPS: f32 = 1.0;
/// 气流散热计算的车速上限（m/s），避免异常速度导致数值极端。
const TIRE_AIRFLOW_COOLING_MAX_SPEED_MPS: f32 = 100.0;

/// 刹车盘热容量（J/K）。
const BRAKE_HEAT_CAPACITY_J_PER_K: f32 = 1200.0;
/// 刹车盘对空气的一阶换热系数（W/K）。
const BRAKE_COOLING_W_PER_K: f32 = 30.0;

/// 附着 μ 乘子的峰值温度（°C）。
pub const MU_PEAK_TEMP_C: f32 = 80.0;
/// μ 乘子的最大值（最佳工作温度处）。
pub const MU_PEAK_GAIN: f32 = 1.12;
/// 过热时 μ 乘子的下限（70%）。
const MU_HOT_FLOOR: f32 = 0.70;
/// 过热衰减的尺度（°C），从峰值温度起每升高这么多度线性掉到 1。
const MU_OVERHEAT_SCALE_C: f32 = 70.0;

/// 刹车衰退开始温度（°C）。
pub const BRAKE_FADE_START_C: f32 = 400.0;
/// 刹车衰退完全生效温度（°C）。
pub const BRAKE_FADE_FULL_C: f32 = 700.0;
/// 完全衰退时剩余的制动附着比例。
const BRAKE_FADE_FLOOR: f32 = 0.55;

/// 胎压相对基准（冷胎 / 20°C）的允许范围与 μ 损失。
///
/// 热胎压升高（`p ∝ T`）是**正常工作现象**：工作温 80°C 时胎压已比冷胎高约
/// 13%，不能因此掉 μ。只有严重超压（> +25%）才轻微损失附着。
const PRESSURE_DEV_SCALE: f32 = 0.25;
const PRESSURE_MU_LOSS: f32 = 0.10;

/// 单轮的热状态。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ThermalState {
    /// 胎面温度（°C）。
    pub tire_temp_c: f32,
    /// 轮胎冷态基准温度（°C）：胎压的参考点。
    pub tire_base_c: f32,
    /// 刹车盘/卡钳温度（°C）。
    pub brake_temp_c: f32,
}

impl Default for ThermalState {
    fn default() -> Self {
        Self::cold()
    }
}

impl ThermalState {
    /// 冷态：胎温与刹车盘温都等于环境温度。
    pub fn cold() -> Self {
        Self {
            tire_temp_c: AMBIENT_C,
            tire_base_c: AMBIENT_C,
            brake_temp_c: AMBIENT_C,
        }
    }

    /// 胎温相对基准的**相对**胎压（理想气体 `p ∝ T_abs`）。
    pub fn tire_pressure_ratio(&self) -> f32 {
        let t = self.tire_temp_c.max(-60.0) + 273.15;
        let t0 = self.tire_base_c.max(-60.0) + 273.15;
        (t / t0).clamp(0.5, 2.0)
    }

    /// 胎温/胎压对峰值附着的乘子。`μ_eff = μ_peak · tire_mu_multiplier()`。
    ///
    /// 标定约定：`μ_peak` 已经是**冷胎（20°C）标定值**，所以：
    ///
    /// * 20°C → `MU_PEAK_TEMP_C`（80°C）：`1.00 → 1.12`。冷胎落地时轮胎还没到
    ///   工作温度，实车上冷胎确实比工作温低 10% 左右；升温把附着还回来。
    ///   用光滑 `smoothstep`，20°C 处导数为 0，与基线连续。
    /// * `MU_PEAK_TEMP_C` 以上：过热线性衰减，到 `+MU_OVERHEAT_SCALE_C`
    ///   处达到 `MU_HOT_FLOOR`（0.70）。
    /// * 再乘 `tire_pressure_multiplier()`（胎压偏离基准的损失）。
    pub fn tire_mu_multiplier(&self) -> f32 {
        let t = self.tire_temp_c.max(AMBIENT_C);
        let warm = ((t - AMBIENT_C) / (MU_PEAK_TEMP_C - AMBIENT_C)).clamp(0.0, 1.0);
        let warm = warm * warm * (3.0 - 2.0 * warm);
        let mu_temp = 1.0 + (MU_PEAK_GAIN - 1.0) * warm;
        // 过热衰减：从峰值温度起线性下降，到 `MU_PEAK_TEMP_C + MU_OVERHEAT_SCALE_C`
        // 处达到最低值。
        let over = ((t - MU_PEAK_TEMP_C) / MU_OVERHEAT_SCALE_C).clamp(0.0, 1.0);
        let mu_hot = MU_PEAK_GAIN + (MU_HOT_FLOOR - MU_PEAK_GAIN) * over;
        let mu_thermal = mu_temp.min(mu_hot);
        mu_thermal * self.tire_pressure_multiplier()
    }

    /// 胎压偏离基准带来的附着乘子（1.0 = 基准胎压）。
    ///
    /// `Δp = (p/p0 - 1)`，在 |Δp| < PRESSURE_DEV_SCALE 内不损失，
    /// 超过后线性损失，最多丢掉 `PRESSURE_MU_LOSS`。
    pub fn tire_pressure_multiplier(&self) -> f32 {
        let dev = (self.tire_pressure_ratio() - 1.0).abs();
        let excess = ((dev - PRESSURE_DEV_SCALE) / PRESSURE_DEV_SCALE).clamp(0.0, 1.0);
        1.0 - PRESSURE_MU_LOSS * excess
    }
    /// 刹车热衰退乘子（1.0 = 冷态全制动，0.55 = 完全衰退）。
    ///
    /// 用于乘在制动扭矩上。刹车盘越热，摩擦系数越低，制动距离越长。
    pub fn brake_fade_multiplier(&self) -> f32 {
        let hot = ((self.brake_temp_c - BRAKE_FADE_START_C)
            / (BRAKE_FADE_FULL_C - BRAKE_FADE_START_C))
            .clamp(0.0, 1.0);
        1.0 - (1.0 - BRAKE_FADE_FLOOR) * hot
    }

    /// 推进一个子步（无迎面气流的静止/基准情形）。
    ///
    /// * `tire_slip_power_w`：滑移耗散的功率（W，≥0，`≈ |F_slip|·|v_slip|`）
    /// * `brake_power_w`：制动摩擦的功率（W，≥0，`≈ |T_brake|·|ω|`）
    pub fn step(&mut self, tire_slip_power_w: f32, brake_power_w: f32, dt: f32) {
        self.step_with_airspeed(tire_slip_power_w, brake_power_w, 0.0, dt);
    }

    /// 推进一个子步，并按迎面气流速度计算轮胎强制对流散热。
    ///
    /// 轮胎静止时散热时间常数仍为 100 s；车速越高，轮拱内的气流越强，
    /// 冷却越接近"正常行驶后热胎逐渐回落"的物理表现。刹车盘沿用原有
    /// 恒定对流系数。
    ///
    /// * `airspeed_mps`：车辆相对空气的速度大小（m/s，≥0）
    pub fn step_with_airspeed(
        &mut self,
        tire_slip_power_w: f32,
        brake_power_w: f32,
        airspeed_mps: f32,
        dt: f32,
    ) {
        let ambient = AMBIENT_C;
        let p_tire = tire_slip_power_w.max(0.0);
        let p_brake = brake_power_w.max(0.0);
        let airspeed = if airspeed_mps.is_finite() {
            airspeed_mps.clamp(0.0, TIRE_AIRFLOW_COOLING_MAX_SPEED_MPS)
        } else {
            0.0
        };
        let tire_cooling = TIRE_COOLING_W_PER_K
            + TIRE_AIRFLOW_COOLING_W_PER_K_PER_MPS * airspeed;
        self.tire_temp_c +=
            ((p_tire - tire_cooling * (self.tire_temp_c - ambient)) / TIRE_HEAT_CAPACITY_J_PER_K) * dt;
        self.brake_temp_c +=
            ((p_brake - BRAKE_COOLING_W_PER_K * (self.brake_temp_c - ambient))
                / BRAKE_HEAT_CAPACITY_J_PER_K)
                * dt;
        // 数值安全钳：温度永远有限且不低于环境（被动冷却不会低于环境）。
        self.tire_temp_c = self.tire_temp_c.clamp(ambient - 40.0, 400.0);
        self.brake_temp_c = self.brake_temp_c.clamp(ambient - 40.0, 1400.0);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cold_state_is_unity() {
        let s = ThermalState::cold();
        assert!((s.tire_mu_multiplier() - 1.0).abs() < 1e-4);
        assert!((s.brake_fade_multiplier() - 1.0).abs() < 1e-4);
        assert!((s.tire_pressure_ratio() - 1.0).abs() < 1e-4);
    }

    #[test]
    fn mu_rises_to_peak_then_falls_when_overheated() {
        let mut s = ThermalState::cold();
        s.tire_temp_c = MU_PEAK_TEMP_C;
        let peak = s.tire_mu_multiplier();
        // 该温度的 μ 乘子直接由公式算：`μ_peak` 是 20°C 冷胎的 μ，
        // 升温到 80°C 的瞬时值 = 温度因子；胎压因子在 80°C 时已略低于 1。
        assert!((peak - MU_PEAK_GAIN).abs() < 0.05, "peak = {peak}");
        s.tire_temp_c = 50.0;
        assert!(s.tire_mu_multiplier() > 1.0);
        assert!(s.tire_mu_multiplier() < peak);
        s.tire_temp_c = 200.0;
        assert!(s.tire_mu_multiplier() < 1.0);
    }

    #[test]
    fn pressure_ratio_tracks_absolute_temperature() {
        let mut s = ThermalState::cold();
        s.tire_temp_c = 60.0;
        // (60+273.15)/(20+273.15) = 1.136
        assert!((s.tire_pressure_ratio() - 1.136).abs() < 0.01);
    }

    #[test]
    fn heat_cools_back_toward_ambient() {
        let mut s = ThermalState::cold();
        // 100 kW 加热 1 秒 → 胎温上升 50 K
        for _ in 0..1000 {
            s.step(100_000.0, 0.0, 0.001);
        }
        assert!(s.tire_temp_c > AMBIENT_C + 30.0);
        // 无输入若干分钟（3 倍时间常数 × 2）后回到接近环境
        for _ in 0..600_000 {
            s.step(0.0, 0.0, 0.001);
        }
        assert!((s.tire_temp_c - AMBIENT_C).abs() < 1.0);
    }

    #[test]
    fn airflow_cools_tires_faster_than_stationary() {
        let mut parked = ThermalState::cold();
        let mut moving = ThermalState::cold();
        parked.tire_temp_c = 120.0;
        moving.tire_temp_c = 120.0;
        for _ in 0..10_000 {
            parked.step(0.0, 0.0, 0.001);
            moving.step_with_airspeed(0.0, 0.0, 30.0, 0.001);
        }
        assert!(moving.tire_temp_c < parked.tire_temp_c - 5.0);
        assert!(moving.tire_temp_c < 100.0);
        assert!(parked.tire_temp_c < 120.0);
    }

    #[test]
    fn brake_fade_is_monotonic() {
        let sample = |t: f32| {
            let mut s = ThermalState::cold();
            s.brake_temp_c = t;
            s.brake_fade_multiplier()
        };
        assert!(sample(BRAKE_FADE_START_C) >= 0.999);
        let mid = sample(0.5 * (BRAKE_FADE_START_C + BRAKE_FADE_FULL_C));
        assert!(mid < 1.0 && mid > BRAKE_FADE_FLOOR);
        assert!((sample(BRAKE_FADE_FULL_C) - BRAKE_FADE_FLOOR).abs() < 1e-3);
    }
}
