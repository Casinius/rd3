//! 离合器：发动机侧与变速器输入轴之间的两质量耦合（摩擦片滑摩 + 静摩擦锁止）。
//!
//! 取代旧传动里的“一阶假滑移跟随”（`1 - |v|/15` + `free_rev` + `18/s`）：
//! 发动机有自己的角速度状态 `engine_omega`，按 `I_e·dω/dt = T_e − T_c` 积分；
//! 离合器从动侧（变速器输入轴）角速度由轮端经差速器反推：
//! `gearbox_omega = shell_omega · reduction · gear_sign`（倒挡轮速为负，
//! 乘 `gear_sign = −1` 后输入轴与发动机同向为正）。
//!
//! 传递扭矩的法则（纯确定性，无墙钟/随机，同输入同输出）：
//!
//! * **锁止（静摩擦）**：`|engine − gearbox| ≤ lock_omega_band` 且
//!   `capacity ≥ |T_e|` 时刚性：`T_c = T_e`，`engine_omega_out = gearbox_omega`。
//!   轮侧仍保留 `inertia_w` 里折算的发动机惯量（见 `vehicle.rs`），所以发动机侧
//!   不再重复积分，避免双计。
//! * **滑摩（库仑摩擦）**：`dir = sign(engine − gearbox)`（等速/容量不足时按
//!   发动机扭矩方向开始打滑），
//!   `shape = clamp(|slip| / slip_smoothing_rad_s, 0, 1)`（速差归零时扭矩连续
//!   衰减，避免 1 kHz 显式积分的不连续跳变），
//!   `T_c = dir · capacity · kinetic_friction_ratio · shape`，
//!   发动机侧 `engine_omega_out = engine_omega + (T_e − T_c)/I_e · dt`。
//!   符号约定：`T_c > 0` = 发动机驱动变速器；`T_c < 0` = 车轮反拖发动机。
//!
//! 先验常数（全部是**假设**：资产 `cardata`/`Mech` 没有离合器规格，见
//! [`ClutchSpec::PRIOR`] / [`ClutchSpec::from_car`]）。

use super::vehicle::CarParams;

/// 发动机 + 飞轮 + 离合器的总转动惯量先验（kg·m²），沿用原 `vehicle.rs` 常量。
pub const DEFAULT_ENGINE_INERTIA_KG_M2: f32 = 0.08;

/// 发动机软限转的默认带宽（rad/s）：`redline ± band` 内扭矩因子 1→0。
pub const REDLINE_SOFT_BAND_RAD_S: f32 = 50.0;

/// 离合器规格（不可变参数）。与可变状态 [`ClutchState`] 分开，便于回放确定性。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClutchSpec {
    /// 最大静摩擦扭矩（发动机侧，N·m）。先验 = 1.6 · peak_torque_nm
    /// （保证满油门锁止不打滑）。真实上由 摩擦系数 × 压紧力 × 有效半径 ×
    /// 摩擦面数 组成，资产无来源，先压缩成一个容量参数。
    pub capacity_torque_nm: f32,
    /// 动/静摩擦扭矩比（0..1），先验 0.85。
    pub kinetic_friction_ratio: f32,
    /// 滑摩扭矩从 0 到动摩擦满值的相对角速度平滑尺度（rad/s），先验 1.5。
    pub slip_smoothing_rad_s: f32,
    /// 锁止判定带：`|engine − gearbox| ≤ 此值` 且静容量足够即锁止（rad/s）。
    /// 先验 1.6 ≈ `slip_smoothing_rad_s`(1.5) + 0.1：滑摩分支的平衡速差约等于
    /// smoothing（摩擦扭矩 = 容量·kinetic·s/smoothing = 发动机扭矩处），
    /// 锁止带必须略大于它，否则重载下滑摩永远停在带外、无法进入静摩擦锁止
    /// （torque 曲线在 shape<1 段还会打折，0-100 系统性变慢）。
    pub lock_omega_band_rad_s: f32,
    /// 执行器接合速率（engagement 0..1 每秒变化量），先验 6.0。
    pub engage_rate_per_s: f32,
    /// 执行器分离速率，先验 20.0（0.12 s 换挡内分离约 0.05 s）。
    pub release_rate_per_s: f32,
    /// 起步油门阈值（无资产来源），先验 0.02。
    pub launch_throttle_threshold: f32,
    /// 低于此车速且无油门时自动分离防熄火（m/s），先验 0.5。
    pub standstill_speed_mps: f32,
    /// 发动机 + 飞轮 + 离合器惯量（kg·m²），先验 0.08。
    pub engine_inertia_kg_m2: f32,
    /// 滑摩期轮侧折算惯量比例：阶段 1 先取 1.0（等价当前数值正则）；
    /// 标定稳定后再降到 0..1（不是物理真值，是数值正则参数）。
    pub slip_inertia_scale: f32,
    /// 发动机制动系数（沿用原 0.06 量级，改为 rpm 因子）。
    pub engine_brake_coeff: f32,
    /// 怠速调节器增益（N·m / (rad/s)），先验取 peak_torque / idle 的量级。
    pub idle_gain_nm_per_rad_s: f32,
}

impl ClutchSpec {
    /// 320 N·m 兜底峰值（`CarParams::peak_torque_nm` 无数据时的默认）对应的先验规格。
    pub const PRIOR: Self = Self {
        capacity_torque_nm: 320.0 * 1.6,
        kinetic_friction_ratio: 0.85,
        slip_smoothing_rad_s: 1.5,
        lock_omega_band_rad_s: 1.6,
        engage_rate_per_s: 6.0,
        release_rate_per_s: 20.0,
        launch_throttle_threshold: 0.02,
        standstill_speed_mps: 0.5,
        engine_inertia_kg_m2: DEFAULT_ENGINE_INERTIA_KG_M2,
        slip_inertia_scale: 1.0,
        engine_brake_coeff: 0.06,
        // peak/idle = 320/100 = 3.2 N·m per rad/s：怠速下垂 1 rad/s 约补 3 N·m，
        // 足以抵消约 2.7 N·m 的发动机制动力（100 rad/s、700 红线）。
        idle_gain_nm_per_rad_s: 320.0 / 100.0,
    };

    /// 从已有车辆参数派生先验（只用已有 `peak_torque_nm / idle_rad_s`，
    /// 不修改 `CarParams` 字段列表；以后要逐车覆盖再加原型字段）。
    pub fn from_car(params: &CarParams) -> Self {
        let peak = params.peak_torque_nm.max(1.0);
        let idle = params.idle_rad_s.max(1.0);
        Self {
            capacity_torque_nm: peak * 1.6,
            kinetic_friction_ratio: 0.85,
            slip_smoothing_rad_s: 1.5,
            lock_omega_band_rad_s: 1.6,
            engage_rate_per_s: 6.0,
            release_rate_per_s: 20.0,
            launch_throttle_threshold: 0.02,
            standstill_speed_mps: 0.5,
            engine_inertia_kg_m2: DEFAULT_ENGINE_INERTIA_KG_M2,
            slip_inertia_scale: 1.0,
            engine_brake_coeff: 0.06,
            idle_gain_nm_per_rad_s: peak / idle,
        }
    }
}

impl Default for ClutchSpec {
    fn default() -> Self {
        Self::PRIOR
    }
}

/// 离合器的可变状态（上一子步结果），随 `Drivetrain` 持有与重置。
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ClutchState {
    /// 执行器接合量 0..1（0 完全分离，1 完全压紧）。
    pub engagement: f32,
    /// 上一子步是否锁止（静摩擦约束）。
    pub locked: bool,
    /// 上一子步实际由离合器传给变速器的扭矩（发动机侧 N·m，
    /// 可负 = 车轮反拖发动机）。
    pub transmitted_torque_nm: f32,
    /// 上一子步相对角速度 engine − gearbox（rad/s）。
    pub slip_omega_rad_s: f32,
}

/// 离合器组件本体。
pub struct Clutch {
    pub spec: ClutchSpec,
    pub state: ClutchState,
}

/// 一次 `step` 的输入。
#[derive(Debug, Clone, Copy)]
pub struct ClutchInput {
    pub dt: f32,
    /// 发动机侧当前角速度（rad/s）。
    pub engine_omega_rad_s: f32,
    /// 变速器输入轴角速度（rad/s，已含档位减速比与倒挡符号）。
    pub gearbox_omega_rad_s: f32,
    /// 发动机侧净指示扭矩（已含油门/TC/红线/发动机制动/怠速调节，N·m）。
    pub engine_torque_nm: f32,
    /// 执行器指令 0..1（由换挡/起步状态机给出）。
    pub engagement_command: f32,
}

/// 一次 `step` 的输出（纯值，便于回放/测试）。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClutchOutput {
    pub engine_omega_rad_s: f32,
    pub transmitted_torque_nm: f32,
    pub slip_omega_rad_s: f32,
    pub locked: bool,
    pub engagement: f32,
}

impl Clutch {
    pub fn new(spec: ClutchSpec) -> Self {
        Self {
            spec,
            state: ClutchState::default(),
        }
    }

    /// 恢复到初始状态（`respawn` 重建 `Drivetrain` 时也自然清零）。
    pub fn reset(&mut self) {
        self.state = ClutchState::default();
    }

    /// 轮侧折算惯量比例（阶段 1 返回 1.0，见 `spec.slip_inertia_scale`）。
    pub fn inertia_scale(&self) -> f32 {
        self.spec.slip_inertia_scale
    }

    /// 推进一个子步。同子步内可重复调用，纯确定性，无墙钟/随机。
    pub fn step(&mut self, input: ClutchInput) -> ClutchOutput {
        let spec = self.spec;
        let dt = input.dt.max(0.0);
        let cmd = input.engagement_command.clamp(0.0, 1.0);

        // 1) 执行器速率限制：接合慢、分离快。
        let rate = if cmd > self.state.engagement {
            spec.engage_rate_per_s
        } else {
            spec.release_rate_per_s
        };
        let engagement = move_toward(
            self.state.engagement,
            cmd,
            rate.max(0.0) * dt,
        );

        // 2) 当前静摩擦容量。
        let capacity = spec.capacity_torque_nm.max(0.0) * engagement;

        let slip = input.engine_omega_rad_s - input.gearbox_omega_rad_s;

        // 3) 锁止判定（先判定）：速差在锁止带内且容量足够扛住发动机扭矩。
        let output = if slip.abs() <= spec.lock_omega_band_rad_s.max(0.0)
            && capacity >= input.engine_torque_nm.abs()
        {
            let transmitted = input.engine_torque_nm;
            self.state.locked = true;
            self.state.transmitted_torque_nm = transmitted;
            self.state.slip_omega_rad_s = 0.0;
            ClutchOutput {
                // 刚性：发动机角速度被变速器输入轴钳住，轮侧惯量已包含发动机惯量。
                engine_omega_rad_s: input.gearbox_omega_rad_s,
                transmitted_torque_nm: transmitted,
                slip_omega_rad_s: 0.0,
                locked: true,
                engagement,
            }
        } else {
            // 4) 滑摩：库仑摩擦，方向由相对角速度（或容量不足时的扭矩）定。
            let dir = if slip.abs() > 1e-6 {
                slip.signum()
            } else {
                sign_or_zero(input.engine_torque_nm)
            };
            let shape = (slip.abs() / spec.slip_smoothing_rad_s.max(1e-6)).clamp(0.0, 1.0);
            let friction = capacity
                * spec.kinetic_friction_ratio.clamp(0.0, 1.0)
                * shape;
            // T_c > 0 表示发动机把扭矩交给变速器；反作用使发动机减速。
            let inertia = spec.engine_inertia_kg_m2.max(1e-4);
            // 防穿越 gearbox 转速钳位（显式积分数值稳定）：
            // 本步允许传递的扭矩上限 = 沿滑摩方向的发动机扭矩 + I_e·|slip|/dt，
            // 这样 `engine_omega_out − gearbox_omega` 不会在单步内跨过 0 变号。
            // 没有它，满容量动摩擦（~435 N·m）+ I_e=0.08 时 Δω ≈ 5.4 rad/s/步，
            // 远大于锁止带 0.5 rad/s，发动机会围绕 gearbox 转速每步正负翻转（抖动）。
            // 钳住后：若进入锁止带且静容量足够，下一子步走上面的刚性锁止分支；
            // 若始终打滑，则扭矩上限随 slip 归零而降到 0，等价于收敛到同步点。
            let magnitude = if dt > 0.0 {
                let sync_limit = input.engine_torque_nm * dir + inertia * slip.abs() / dt;
                friction.min(sync_limit.max(0.0))
            } else {
                friction
            };
            let transmitted = dir * magnitude;
            let mut engine_omega = input.engine_omega_rad_s
                + (input.engine_torque_nm - transmitted) / inertia * dt;
            // 仍可能因发动机扭矩反向（如发动机制动）在单步内越过 gearbox 转速：
            // 钳在 gearbox 转速上，避免 1 kHz 正负穿越抖动。
            let new_slip = engine_omega - input.gearbox_omega_rad_s;
            if (slip > 0.0 && new_slip < 0.0) || (slip < 0.0 && new_slip > 0.0) {
                engine_omega = input.gearbox_omega_rad_s;
            }
            self.state.locked = false;
            self.state.transmitted_torque_nm = transmitted;
            self.state.slip_omega_rad_s = slip;
            ClutchOutput {
                engine_omega_rad_s: engine_omega,
                transmitted_torque_nm: transmitted,
                slip_omega_rad_s: slip,
                locked: false,
                engagement,
            }
        };

        self.state.engagement = engagement;
        output
    }
}

/// 把 `current` 朝 `target` 移动至多 `max_delta`。
fn move_toward(current: f32, target: f32, max_delta: f32) -> f32 {
    let delta = target - current;
    current + delta.clamp(-max_delta, max_delta)
}

/// 与 `f32::signum` 不同：0 返回 0（避免零扭矩给出虚假方向）。
fn sign_or_zero(v: f32) -> f32 {
    if v > 0.0 {
        1.0
    } else if v < 0.0 {
        -1.0
    } else {
        0.0
    }
}

/// 纯函数：自动离合执行器指令（换挡 / 起步 / 行驶 / 刹停 / 倒挡共用）。
///
/// * 换挡中（`shifting`）或空档（`gear == 0`）：分离（0）。
/// * 无油门（`throttle ≤ launch_throttle_threshold`）：
///   * 静止（`|v| ≤ standstill_speed`）→ 分离（防蠕动/熄火）；
///   * 行驶中 → 接合（锁止，提供发动机制动和反拖）；
///     但若变速器输入轴已近停转且发动机也近怠速（刹停过程）→ 自动分离。
/// * 有油门：
///   * 静止或输入轴停转（起步）→ 按油门线性给出部分接合（0.30..0.95，
///     随发动机转速略升），让发动机先升到扭矩区、由离合器滑摩限扭驱动；
///   * 已正常行驶 → 全接合（1.0，速差进锁止带即锁止）。
/// * 倒挡：`forward_speed_mps` 倒车时为负，这里只看 `|v|`；输入轴转速的
///   正负由调用方用 `gear_sign` 折算，使倒挡时与发动机同向。
pub fn engagement_command(
    throttle: f32,
    shifting: bool,
    gear: i8,
    forward_speed_mps: f32,
    engine_omega_rad_s: f32,
    gearbox_omega_rad_s: f32,
    idle_rad_s: f32,
    redline_rad_s: f32,
    spec: &ClutchSpec,
) -> f32 {
    if shifting || gear == 0 {
        return 0.0;
    }
    let throttle = throttle.clamp(0.0, 1.0);
    let speed = forward_speed_mps.abs();
    let gearbox_stalled = gearbox_omega_rad_s.abs() < idle_rad_s * 0.6;
    let launch = throttle > spec.launch_throttle_threshold;

    if !launch {
        if speed <= spec.standstill_speed_mps {
            return 0.0;
        }
        if gearbox_stalled && engine_omega_rad_s <= idle_rad_s * 1.1 {
            return 0.0;
        }
        // 行驶中松油门：只有已同步（锁止带内或相对速差 ≤ 25%）才满接合
        // 提供发动机制动/反拖；若还在大速差滑摩中（如 TC 突然收油、换挡
        // 刚结束），先分离，避免把满容量摩擦扭矩一下子砸给车轮造成新一轮
        // 空转（TC 与离合的振荡）。
        let slip_abs = (engine_omega_rad_s - gearbox_omega_rad_s).abs();
        let rel_slip = slip_abs / engine_omega_rad_s.abs().max(idle_rad_s).max(1.0);
        if slip_abs <= spec.lock_omega_band_rad_s.max(0.0) || rel_slip <= 0.25 {
            return 1.0;
        }
        return 0.0;
    }

    if speed <= spec.standstill_speed_mps || gearbox_stalled {
        return launch_slip_command(throttle, engine_omega_rad_s, idle_rad_s, redline_rad_s);
    }

    // 已行驶：只有速差已接近同步（锁止带内或相对速差 ≤ 25%）且发动机
    // 转速已达到该油门的起步目标带（rf ≥ rf_t）才给满接合。
    // * 速差仍很大（低速起步过程中速度刚超 standstill 阈值，或换挡后
    //   重新接合）→ 继续用转速目标滑摩，避开“突然满压紧→满容量摩擦扭矩
    //   把发动机动能砸进传动系”的尖峰；
    // * 已锁止但发动机转速低于目标（高档低速踩油门 / 刚收油后又给油）→
    //   不完全压紧，而是像自动离合那样滑摩把发动机拉到目标转速带
    //   （否则低转速区扭矩曲线低、提速偏慢）。
    let slip_abs = (engine_omega_rad_s - gearbox_omega_rad_s).abs();
    let rel_slip = slip_abs / engine_omega_rad_s.abs().max(idle_rad_s).max(1.0);
    let synced = slip_abs <= spec.lock_omega_band_rad_s.max(0.0) || rel_slip <= 0.25;
    let span = (redline_rad_s - idle_rad_s).max(1.0);
    let rf = ((engine_omega_rad_s - idle_rad_s) / span).clamp(0.0, 1.0);
    let rf_t = (0.45 * throttle).clamp(0.0, 1.0);
    if synced && rf + 0.03 >= rf_t {
        1.0
    } else {
        launch_slip_command(throttle, engine_omega_rad_s, idle_rad_s, redline_rad_s)
    }
}

/// 起步/滑摩同步时的接合指令：按发动机转速到目标转速的反馈。
///
/// * 目标转速带 `rf_t = 0.45·throttle`（油门越大 → 目标转速与传递扭矩越大）；
/// * 目标摩擦扭矩 = 目标转速处的发动机扭矩（用默认扭矩形状的粗近似
///   `g(rf) ≈ 0.55 + 0.8·rf`）：`a = (320/435)·g(rf_t)`，
///   `cmd_eq = a·throttle`（1.6·peak 容量 × 0.85 动摩擦系数 ≈ 1.36·peak）；
/// * 反馈 `2·(rf − rf_t)`：低于目标转速时指令为负（夹到 0，离合器分离→
///   发动机自由升转），高于目标时摩擦扭矩升高把发动机拉回。增益取 2：
///   同步时间常数 ~0.06 s，同时不会在转速略超目标时让摩擦扭矩远大于
///   发动机（TC 限扭后的）扭矩——否则会把发动机动能一次性砸给车轮，
///   触发 TC 收油 → 离合分离 → 再升转的振荡。
fn launch_slip_command(
    throttle: f32,
    engine_omega_rad_s: f32,
    idle_rad_s: f32,
    redline_rad_s: f32,
) -> f32 {
    let throttle = throttle.clamp(0.0, 1.0);
    let span = (redline_rad_s - idle_rad_s).max(1.0);
    let rev_frac = ((engine_omega_rad_s - idle_rad_s) / span).clamp(0.0, 1.0);
    let rf_t = (0.45 * throttle).clamp(0.0, 1.0);
    let g_t = (0.55 + 0.8 * rf_t).min(1.0);
    let a = 0.7357 * g_t;
    (a * throttle + 2.0 * (rev_frac - rf_t)).clamp(0.0, 0.95)
}

/// 扭矩曲线归一化形状的峰值平台中心位置（0..1 的转速带上）；
/// 曲线为空/单点时退化为 0.45（旧模型 free_rev 的 0.55·redline 量级）。
fn torque_peak_rf(shape: &[f32]) -> f32 {
    if shape.len() < 2 {
        return 0.45;
    }
    let mut vmax = f32::NEG_INFINITY;
    for &v in shape {
        if v.is_finite() && v > vmax {
            vmax = v;
        }
    }
    if !vmax.is_finite() || vmax <= 0.0 {
        return 0.45;
    }
    let cutoff = vmax * 0.98;
    let (mut first, mut last) = (usize::MAX, 0usize);
    for (i, &v) in shape.iter().enumerate() {
        if v >= cutoff {
            first = first.min(i);
            last = last.max(i);
        }
    }
    if first == usize::MAX {
        return 0.45;
    }
    let mid = 0.5 * (first + last) as f32;
    (mid / (shape.len() - 1) as f32).clamp(0.05, 0.95)
}

/// 与 [`engagement_command`] 相同的模式判断，但起步/滑摩的摩擦扭矩目标用
/// **实际发动机扭矩曲线**计算（`Drivetrain::update` 使用）。
///
/// 车辆扭矩曲线形状差异很大（例如 45gt 峰值在 0.9 转速带，hc06 在 0.37）：
/// 固定按“默认形状 0.45·throttle”估目标会把工况点拖到低扭矩区。这里：
///
/// * `rf_t = torque_peak_rf(shape) · throttle`（油门越大目标转速越高）；
/// * 目标摩擦扭矩 = 峰值扭矩 × `shape(rf_t)` × throttle（即目标转速处的扭矩）；
/// * 反馈 `4·peak·(rf − rf_t)`（N·m per rf）：低于目标时减扭（夹到 0 → 分离
///   让发动机自由升转），高于目标时增大摩擦把发动机拉回；斜率大于发动机
///   扭矩曲线斜率（≤ 2·peak/rf），收敛快。
/// * `torque_cap_nm`：抓地预算（`Drivetrain` 的 `applied_limit`，TC 关闭为 ∞）。
///   滑摩传递扭矩被钳在 `min(target, torque_cap_nm)`：target 随油门/TC 收油
///   缩小（收油即降扭）；若不钳在 target，转速高于目标时摩擦扭矩可达
///   `capacity·kinetic ≈ 1.36·peak`，超过油门需求/抓地预算把发动机动能倒给
///   车轮 → 轮上超速 → TC 快切慢回 → 离合分离 → 再升转的振荡。用 target 而非
///   当前 requested 作上限，是为了让扭矩曲线下降段的发动机仍能被摩擦拉回
///   目标转速。
#[allow(clippy::too_many_arguments)]
pub fn engagement_command_for_engine(
    throttle: f32,
    shifting: bool,
    gear: i8,
    forward_speed_mps: f32,
    engine_omega_rad_s: f32,
    gearbox_omega_rad_s: f32,
    idle_rad_s: f32,
    redline_rad_s: f32,
    spec: &ClutchSpec,
    torque_shape: &[f32],
    peak_torque_nm: f32,
    torque_cap_nm: f32,
) -> f32 {
    if shifting || gear == 0 {
        return 0.0;
    }
    let throttle = throttle.clamp(0.0, 1.0);
    let speed = forward_speed_mps.abs();
    let gearbox_stalled = gearbox_omega_rad_s.abs() < idle_rad_s * 0.6;
    let launch = throttle > spec.launch_throttle_threshold;
    let slip_abs = (engine_omega_rad_s - gearbox_omega_rad_s).abs();
    // 满接合只认锁止带（|slip| ≤ lock_omega_band）：相对速差判据（≤25%）在
    // 高转速下会把换挡后的 190 rad/s 滑摩误判为“已同步”，瞬间满压紧把
    // 1.36·peak 摩擦扭矩砸给车轮（超出 TC 前馈预算 → 轮上超速 → TC 收油振荡）。
    let synced = slip_abs <= spec.lock_omega_band_rad_s.max(0.0);
    let span = (redline_rad_s - idle_rad_s).max(1.0);
    let rf = ((engine_omega_rad_s - idle_rad_s) / span).clamp(0.0, 1.0);

    if !launch {
        if speed <= spec.standstill_speed_mps {
            return 0.0;
        }
        if gearbox_stalled && engine_omega_rad_s <= idle_rad_s * 1.1 {
            return 0.0;
        }
        // 松油门：已同步（带内）→ 满接合锁止/发动机制动；速差相对发动机
        // 转速很小（≤15%，例如刚起步加速完松油门、换挡后收油）也接合，
        // 否则刹车时离合器分离、发动机制动失效且 rpm 要好几秒才掉回怠速；
        // 只有大速差（如 TC 突然收油而发动机还高速空转）才分离避扭矩尖峰。
        let rel_small = slip_abs <= 0.15 * engine_omega_rad_s.abs().max(idle_rad_s);
        return if synced || rel_small { 1.0 } else { 0.0 };
    }

    let rf_t = (torque_peak_rf(torque_shape) * throttle).clamp(0.0, 1.0);
    if speed > spec.standstill_speed_mps && !gearbox_stalled && synced && rf + 0.03 >= rf_t {
        return 1.0;
    }

    let peak = peak_torque_nm.max(1.0);
    let omega_t = idle_rad_s + rf_t * span;
    let shape_t = super::drivetrain::torque_shape_at(torque_shape, omega_t, idle_rad_s, redline_rad_s);
    let target = peak * shape_t.max(0.0) * throttle;
    let gain_torque = 4.0 * peak; // N·m per unit rf
    let cap_kinetic = spec.capacity_torque_nm * spec.kinetic_friction_ratio;
    let cmd = (target + gain_torque * (rf - rf_t)) / cap_kinetic.max(1e-3);
    // 滑摩传递扭矩上限 = min(目标转速处的需求扭矩, 抓地预算 torque_cap_nm)：
    // `target` 随油门/TC 收油同比例缩小（收油即降扭，不把发动机动能砸给车轮），
    // 同时不会因当前 rpm 落在扭矩曲线下降段（requested 变小）而卡住发动机、
    // 让它回不到目标转速（doff 2/3 档卡在 683 rad/s + 极速掉 60 km/h 的教训）。
    let cap_kinetic = cap_kinetic.max(1e-3);
    let cap_nm = if torque_cap_nm.is_finite() {
        target.min(torque_cap_nm).max(0.0)
    } else {
        target.max(0.0)
    };
    cmd.clamp(0.0, (cap_nm / cap_kinetic).clamp(0.0, 0.95))
}

/// 纯函数：发动机制动扭矩大小（N·m，非负，调用方从指示扭矩里减去）。
///
/// `peak · shape · coeff · (1 − throttle) · (ω / redline).clamp(0, 1)`：
/// 改为按发动机角速度（rpm）而非车速给制动，替代旧的 `|v|/3` 因子。
pub fn engine_brake_torque(
    peak_torque_nm: f32,
    torque_shape: f32,
    engine_omega_rad_s: f32,
    redline_rad_s: f32,
    throttle: f32,
    spec: &ClutchSpec,
) -> f32 {
    let rpm_frac = (engine_omega_rad_s / redline_rad_s.max(1e-3)).clamp(0.0, 1.0);
    peak_torque_nm.max(0.0)
        * torque_shape.max(0.0)
        * spec.engine_brake_coeff.max(0.0)
        * (1.0 - throttle.clamp(0.0, 1.0))
        * rpm_frac
}

/// 纯函数：怠速调节器扭矩（N·m，非负）。
///
/// 发动机低于怠速且油门基本关闭（`throttle ≤ 0.05`）时补正扭矩
/// `(idle − ω) · gain`，保证静止怠速稳定不熄火；超过怠速或踩油门后为 0。
/// 离合分离时这个扭矩只作用于发动机，不会让车轮蠕动。
pub fn idle_governor_torque(
    engine_omega_rad_s: f32,
    idle_rad_s: f32,
    throttle: f32,
    spec: &ClutchSpec,
) -> f32 {
    if throttle > 0.05 || engine_omega_rad_s >= idle_rad_s {
        return 0.0;
    }
    (idle_rad_s - engine_omega_rad_s) * spec.idle_gain_nm_per_rad_s.max(0.0)
}

/// 纯函数：红线软限转因子（只乘正驱动扭矩，不砍发动机制动负扭矩）。
///
/// `ω ≤ redline − band` → 1；`ω ≥ redline + band` → 0；带内用 smoothstep 平滑降到 0。
pub fn redline_torque_factor(
    engine_omega_rad_s: f32,
    redline_rad_s: f32,
    band_rad_s: f32,
) -> f32 {
    let band = band_rad_s.max(1e-3);
    let start = redline_rad_s - band;
    let end = redline_rad_s + band;
    if engine_omega_rad_s <= start {
        1.0
    } else if engine_omega_rad_s >= end {
        0.0
    } else {
        let t = ((engine_omega_rad_s - start) / (end - start)).clamp(0.0, 1.0);
        1.0 - t * t * (3.0 - 2.0 * t)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn prior() -> Clutch {
        Clutch::new(ClutchSpec::PRIOR)
    }

    fn input(
        engine_omega: f32,
        gearbox_omega: f32,
        torque: f32,
        cmd: f32,
        dt: f32,
    ) -> ClutchInput {
        ClutchInput {
            dt,
            engine_omega_rad_s: engine_omega,
            gearbox_omega_rad_s: gearbox_omega,
            engine_torque_nm: torque,
            engagement_command: cmd,
        }
    }

    #[test]
    fn spec_prior_and_from_car_match() {
        let prior = ClutchSpec::PRIOR;
        assert_eq!(prior.capacity_torque_nm, 512.0);
        assert_eq!(prior.kinetic_friction_ratio, 0.85);
        assert_eq!(prior.slip_smoothing_rad_s, 1.5);
        assert_eq!(prior.lock_omega_band_rad_s, 1.6);
        assert_eq!(prior.engage_rate_per_s, 6.0);
        assert_eq!(prior.release_rate_per_s, 20.0);
        assert_eq!(prior.launch_throttle_threshold, 0.02);
        assert_eq!(prior.standstill_speed_mps, 0.5);
        assert_eq!(prior.engine_inertia_kg_m2, DEFAULT_ENGINE_INERTIA_KG_M2);
        assert_eq!(prior.slip_inertia_scale, 1.0);
        assert_eq!(prior.engine_brake_coeff, 0.06);
        assert_eq!(prior.idle_gain_nm_per_rad_s, 3.2);

        use crate::assets::{CarData, Mech, MechFile};
        let car = CarData {
            car_id: "test".into(),
            mech: MechFile {
                named: Mech {
                    mass_kg: Some(1200.0),
                    drive_layout: Some("Rear".into()),
                    ..Default::default()
                },
            },
            sim_mech: None,
            curve: None,
        };
        let params = CarParams::from_car(&car);
        let from = ClutchSpec::from_car(&params);
        // 默认车（无引擎数据）：peak=320、idle=100 → 与 PRIOR 同量级先验。
        assert_eq!(from.capacity_torque_nm, params.peak_torque_nm * 1.6);
        assert!((from.idle_gain_nm_per_rad_s - params.peak_torque_nm / params.idle_rad_s).abs() < 1e-4);
        assert_eq!(from.engine_inertia_kg_m2, 0.08);
        assert_eq!(Clutch::new(from).inertia_scale(), 1.0);
    }

    #[test]
    fn lock_is_rigid_and_passes_engine_torque() {
        let mut c = prior();
        c.state.engagement = 1.0;
        let out = c.step(input(100.0, 100.0, 100.0, 1.0, 0.001));
        assert!(out.locked);
        assert_eq!(out.transmitted_torque_nm, 100.0);
        assert_eq!(out.engine_omega_rad_s, 100.0);
        assert_eq!(out.slip_omega_rad_s, 0.0);
        assert!(c.state.locked);

        // 锁止带内（slip 0.2 ≤ 0.5）：转速被齿轮箱钳住，输出全扭矩。
        let out = c.step(input(100.2, 100.0, 80.0, 1.0, 0.001));
        assert!(out.locked);
        assert_eq!(out.engine_omega_rad_s, 100.0);
        assert_eq!(out.transmitted_torque_nm, 80.0);
    }

    #[test]
    fn lock_rejected_when_capacity_below_engine_torque() {
        let mut c = prior();
        c.state.engagement = 0.05; // capacity = 25.6 < 200
        let out = c.step(input(100.2, 100.0, 200.0, 0.05, 0.001));
        assert!(!out.locked, "容量不足时不能锁止");
        let capacity = c.spec.capacity_torque_nm * out.engagement;
        assert!(out.transmitted_torque_nm.abs() <= capacity * c.spec.kinetic_friction_ratio + 1e-4);
        // 发动机被剩余扭矩加速：(200 − T_c)/I·dt > 0
        assert!(out.engine_omega_rad_s > 100.2);
    }

    #[test]
    fn slip_direction_and_capacity_bound() {
        let full_capacity = ClutchSpec::PRIOR.capacity_torque_nm;
        let kinetic = ClutchSpec::PRIOR.kinetic_friction_ratio;
        let cap = full_capacity * kinetic;

        // 正滑摩：发动机更快 → 发动机把正扭矩交给变速器。
        let mut c = prior();
        c.state.engagement = 1.0;
        let out = c.step(input(200.0, 100.0, 50.0, 1.0, 0.001));
        assert!(!out.locked);
        assert!(out.slip_omega_rad_s > 0.0);
        assert!(out.transmitted_torque_nm > 0.0);
        assert!(out.transmitted_torque_nm.abs() <= cap + 1e-3);
        // |slip| = 100 >> smoothing → shape=1，满动摩擦：0.85·capacity
        assert!((out.transmitted_torque_nm - cap).abs() < 1e-2);
        // 发动机减速：(50 − 435.2)/0.08·0.001 < 0
        assert!(out.engine_omega_rad_s < 200.0);

        // 负滑摩：变速器更快（车轮反拖发动机）→ 传递负扭矩。
        let mut c = prior();
        c.state.engagement = 1.0;
        let out = c.step(input(100.0, 200.0, 50.0, 1.0, 0.001));
        assert!(!out.locked);
        assert!(out.transmitted_torque_nm < 0.0);
        assert!(out.transmitted_torque_nm.abs() <= cap + 1e-3);
        // (50 − (−435.2))/0.08·0.001 > 0：发动机被反拖加速。
        assert!(out.engine_omega_rad_s > 100.0);

        // 速差在锁止带内但发动机扭矩 600 > 容量 512 → 不能锁止，走滑摩。
        let mut c = prior();
        c.state.engagement = 1.0;
        let o_small = c.step(input(100.3, 100.0, 600.0, 1.0, 0.001));
        let mut c = prior();
        c.state.engagement = 1.0;
        let o_big = c.step(input(101.5, 100.0, 600.0, 1.0, 0.001));
        assert!(!o_small.locked);
        assert!(!o_big.locked);
        assert!(o_small.transmitted_torque_nm > 0.0);
        assert!(o_small.transmitted_torque_nm < o_big.transmitted_torque_nm);
        assert!(o_big.transmitted_torque_nm <= cap + 1e-3);
    }

    #[test]
    fn engine_omega_integrates_with_inertia() {
        let mut c = prior();
        c.state.engagement = 1.0;
        let out = c.step(input(200.0, 100.0, 300.0, 1.0, 0.001));
        let inertia = ClutchSpec::PRIOR.engine_inertia_kg_m2;
        let expected = 200.0 + (300.0 - out.transmitted_torque_nm) / inertia * 0.001;
        assert!((out.engine_omega_rad_s - expected).abs() < 1e-4);

        // dt = 0：不积分、不跳变（滑摩分支）。
        let mut c = prior();
        c.state.engagement = 1.0;
        let out = c.step(input(200.0, 100.0, 300.0, 1.0, 0.0));
        assert_eq!(out.engine_omega_rad_s, 200.0);
        assert!(out.transmitted_torque_nm.is_finite());
    }

    #[test]
    fn disengaged_clutch_has_no_capacity_and_no_transmission() {
        let mut c = prior();
        let out = c.step(input(100.0, 0.0, 200.0, 0.0, 0.001));
        assert_eq!(out.engagement, 0.0);
        assert!(!out.locked);
        assert_eq!(out.transmitted_torque_nm, 0.0);
        // 发动机只受自身扭矩加速：200/0.08·0.001 = 2.5 rad/s
        assert!((out.engine_omega_rad_s - 102.5).abs() < 1e-3);
    }

    #[test]
    fn actuator_rates_move_toward_command() {
        let mut c = prior();
        // 接合：6/s，dt=0.01 → +0.06
        let out = c.step(input(100.0, 0.0, 0.0, 1.0, 0.01));
        assert!((out.engagement - 0.06).abs() < 1e-6);
        assert!((c.state.engagement - 0.06).abs() < 1e-6);
        // 分离：20/s，dt=0.01 → −0.2（夹到当前值 0.06 → 0）
        let out = c.step(input(100.0, 0.0, 0.0, 0.0, 0.01));
        assert_eq!(out.engagement, 0.0);
        // 不会越过指令。
        c.state.engagement = 0.5;
        let out = c.step(input(100.0, 0.0, 0.0, 1.0, 0.5));
        assert_eq!(out.engagement, 1.0);
        c.state.engagement = 1.0;
        let out = c.step(input(100.0, 0.0, 0.0, 0.0, 0.1));
        assert!((out.engagement - 0.0).abs() < 1e-6);
        c.state.engagement = 1.0;
        let out = c.step(input(100.0, 0.0, 0.0, 0.0, 0.001));
        assert!((out.engagement - 0.98).abs() < 1e-5);
    }

    #[test]
    fn reset_and_determinism() {
        let mut a = prior();
        let mut b = prior();
        let mut first_outputs = Vec::new();
        for i in 0..200 {
            let throttle = if i < 50 { 0.6 } else { 0.1 };
            let cmd = if i < 120 { 1.0 } else { 0.0 };
            let inp = input(
                100.0 + (i as f32) * 0.1,
                50.0 + (i as f32) * 0.05,
                200.0 * throttle,
                cmd,
                0.001,
            );
            let oa = a.step(inp);
            let ob = b.step(inp);
            assert_eq!(oa, ob, "同输入必须逐位一致（第 {i} 步）");
            first_outputs.push(oa);
        }
        a.reset();
        assert_eq!(a.state, ClutchState::default());
        assert_eq!(a.state, Clutch::new(ClutchSpec::PRIOR).state);
        // 重置后重跑同样序列，结果逐位一致。
        for (i, expected) in first_outputs.iter().enumerate() {
            let throttle = if i < 50 { 0.6 } else { 0.1 };
            let cmd = if i < 120 { 1.0 } else { 0.0 };
            let inp = input(
                100.0 + (i as f32) * 0.1,
                50.0 + (i as f32) * 0.05,
                200.0 * throttle,
                cmd,
                0.001,
            );
            assert_eq!(a.step(inp), *expected);
        }
    }

    #[test]
    fn idle_governor_holds_idle() {
        let spec = ClutchSpec::PRIOR;
        assert_eq!(idle_governor_torque(100.0, 100.0, 0.0, &spec), 0.0);
        assert_eq!(idle_governor_torque(110.0, 100.0, 0.0, &spec), 0.0);
        assert_eq!(idle_governor_torque(90.0, 100.0, 0.2, &spec), 0.0);
        let t90 = idle_governor_torque(90.0, 100.0, 0.0, &spec);
        let t99 = idle_governor_torque(99.0, 100.0, 0.0, &spec);
        assert!((t90 - 10.0 * spec.idle_gain_nm_per_rad_s).abs() < 1e-5);
        assert!(t99 > 0.0 && t99 < t90);
        // 先验自洽性：怠速下垂 1 rad/s 的补偿应大于同转速下的发动机制动力。
        let brake_at_idle =
            engine_brake_torque(320.0, 1.0, 100.0, 700.0, 0.0, &spec);
        assert!(t99 > brake_at_idle, "怠速调节器应能把静止怠速稳在怠速附近: {t99} vs {brake_at_idle}");
    }

    #[test]
    fn redline_factor_is_monotone_and_bounded() {
        let redline = 700.0;
        let band = REDLINE_SOFT_BAND_RAD_S;
        assert_eq!(redline_torque_factor(600.0, redline, band), 1.0);
        assert_eq!(redline_torque_factor(redline - band, redline, band), 1.0);
        assert_eq!(redline_torque_factor(redline + band, redline, band), 0.0);
        assert_eq!(redline_torque_factor(900.0, redline, band), 0.0);
        assert!((redline_torque_factor(redline, redline, band) - 0.5).abs() < 1e-5);
        let mut prev = 1.0;
        for i in 0..=100 {
            let omega = redline - band + (2.0 * band) * (i as f32 / 100.0);
            let f = redline_torque_factor(omega, redline, band);
            assert!((0.0..=1.0).contains(&f));
            assert!(f <= prev + 1e-6, "应单调不增");
            prev = f;
        }
    }

    #[test]
    fn engine_brake_scales_with_rpm_and_throttle() {
        let spec = ClutchSpec::PRIOR;
        assert_eq!(engine_brake_torque(320.0, 1.0, 0.0, 700.0, 0.0, &spec), 0.0);
        assert_eq!(engine_brake_torque(320.0, 1.0, 350.0, 700.0, 1.0, &spec), 0.0);
        let low = engine_brake_torque(320.0, 1.0, 200.0, 700.0, 0.0, &spec);
        let mid = engine_brake_torque(320.0, 1.0, 400.0, 700.0, 0.0, &spec);
        let high = engine_brake_torque(320.0, 1.0, 700.0, 700.0, 0.0, &spec);
        assert!(low > 0.0 && low < mid && mid < high);
        assert!((high - 320.0 * 1.0 * 0.06).abs() < 1e-4);
        let half_throttle = engine_brake_torque(320.0, 1.0, 700.0, 700.0, 0.5, &spec);
        assert!((half_throttle - high * 0.5).abs() < 1e-4);
    }

    #[test]
    fn engagement_command_covers_all_regimes() {
        let spec = ClutchSpec::PRIOR;
        let idle = 100.0;
        let redline = 700.0;

        // 换挡中：完全分离。
        assert_eq!(
            engagement_command(1.0, true, 2, 20.0, 400.0, 300.0, idle, redline, &spec),
            0.0
        );
        // 空档：分离。
        assert_eq!(
            engagement_command(1.0, false, 0, 20.0, 400.0, 300.0, idle, redline, &spec),
            0.0
        );
        // 静止无油门：分离（防蠕动）。
        assert_eq!(
            engagement_command(0.0, false, 1, 0.0, idle, 0.0, idle, redline, &spec),
            0.0
        );
        // 静止轻油门（≤ 阈值）：仍分离。
        assert_eq!(
            engagement_command(0.01, false, 1, 0.0, idle, 0.0, idle, redline, &spec),
            0.0
        );
        // 静止踩油门：怠速时先分离，让发动机自己升入目标转速带（油门越小目标越低）。
        assert_eq!(
            engagement_command(0.1, false, 1, 0.0, idle, 0.0, idle, redline, &spec),
            0.0
        );
        // 到目标转速带（rf = 0.45·throttle）后部分接合（0 < cmd < 1），随油门增大。
        let eq = |t: f32| idle + 0.45 * t * (redline - idle);
        let launch_lo =
            engagement_command(0.1, false, 1, 0.0, eq(0.1), 0.0, idle, redline, &spec);
        let launch_hi =
            engagement_command(1.0, false, 1, 0.0, eq(1.0), 0.0, idle, redline, &spec);
        assert!(launch_lo > 0.0 && launch_lo < launch_hi);
        assert!(launch_hi < 1.0, "起步保留滑摩，不直接满接合");
        // 行驶中踩油门：全接合。
        assert_eq!(
            engagement_command(0.5, false, 3, 20.0, 400.0, 350.0, idle, redline, &spec),
            1.0
        );
        // 行驶中松油门：接合（发动机制动）。
        assert_eq!(
            engagement_command(0.0, false, 3, 20.0, 400.0, 350.0, idle, redline, &spec),
            1.0
        );
        // 刹停过程（车速已低且输入轴已停转、发动机近怠速）：自动分离。
        assert_eq!(
            engagement_command(0.0, false, 2, 0.2, idle * 1.05, 30.0, idle, redline, &spec),
            0.0
        );
        // 倒挡：倒车速度为负，但同样能接合/起步（符号由调用方 gear_sign 处理）。
        let rev_launch =
            engagement_command(0.5, false, -1, 0.0, eq(0.5), 0.0, idle, redline, &spec);
        assert!(rev_launch > 0.0 && rev_launch < 1.0);
        assert_eq!(
            engagement_command(0.5, false, -1, -8.0, 300.0, 280.0, idle, redline, &spec),
            1.0
        );
        // 倒挡松油门滑行（低速但仍有输入轴转速）：保持接合。
        assert_eq!(
            engagement_command(0.0, false, -1, -8.0, 300.0, 280.0, idle, redline, &spec),
            1.0
        );
    }

    #[test]
    fn engagement_default_spec_is_prior() {
        assert_eq!(ClutchSpec::default(), ClutchSpec::PRIOR);
    }
}
