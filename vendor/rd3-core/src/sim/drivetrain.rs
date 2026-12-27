//! 传动：档位、转速、轮上驱动力。
//!
//! 资产里的 `gear_ratio_inverse_slot_N` 是 **反向比**（`1/ratio`）：0.091 → 11:1 的一档，
//! 0.222 → 4.5:1 的五档。单调递增，槽位 6 常为 0（表示没有该档）。
//!
//! 换挡耗时、牵引力控制与发动机制动在本文件里；扭矩怎么分到左右轮见
//! [`super::differential`]（开放式，资产里没有限滑规格）。
//! 还缺的：离合/液力变矩器、涡轮迟滞。这些没有资产来源，必须自己写。

use super::clutch::{
    engagement_command_for_engine, engine_brake_torque, idle_governor_torque, redline_torque_factor,
    Clutch, ClutchInput, ClutchSpec, REDLINE_SOFT_BAND_RAD_S,
};
use super::differential::{DiffInput, Differential, DifferentialState};
use super::vehicle::{CarParams, DriveLayout, VehicleInput, VehicleState};

/// 本子步传动计算的只读诊断值；不参与动力学计算。
#[derive(Debug, Clone, Copy)]
pub struct DrivetrainDiagnostics {
    pub shifting: bool,
    pub shift_remaining_s: f32,
    pub tc_applied: f32,
    pub traction_limit_n: f32,
    pub torque_limit_nm: f32,
    pub torque_limited: bool,
    pub actual_throttle: f32,
    /// 离合器传给变速器输入轴的扭矩（N·m）；等于 `Drivetrain.engine_torque_nm`。
    pub engine_torque_nm: f32,
    /// 发动机侧指示净扭矩（油门/TC/限转/发动机制动/怠速调节合成后、过离合器前）。
    pub indicated_engine_torque_nm: f32,
    /// 发动机角速度（rad/s，真实状态，可超出 idle..redline）。
    pub engine_omega_rad_s: f32,
    /// 离合器执行器接合量 0..1。
    pub clutch_engagement: f32,
    /// 上一子步离合器是否静摩擦锁止。
    pub clutch_locked: bool,
    /// 上一子步离合器相对角速度 engine − gearbox（rad/s）。
    pub clutch_slip_rad_s: f32,
    /// 差速器分给各轮（FL, FR, RL, RR）的传动扭矩（N·m），非驱动轮为 0。
    pub wheel_torque_nm: [f32; 4],
}

pub struct Drivetrain {
    pub gear: i8,
    pub rpm: f32,
    /// 当前轮上驱动力（N），由 `update` 算好供 `drive_force_n` 读取（旧接口，保留）。
    pub drive_force_n: f32,
    /// 离合器传给变速器输入轴的净扭矩（N·m）。旧字段名保持不变：
    /// `axle_input_torque_nm` 与 `tests/differential.rs` 的扭矩守恒用它。
    pub engine_torque_nm: f32,
    /// 当前总减速比 = 1 / gear_ratio_inverse。
    pub reduction: f32,
    shift_timer: f32,
    /// 最近一次 TC 修正后的油门（诊断用；写回 state.throttle）。
    pub last_throttle: f32,
    /// TC 当前生效比例（快切慢回的内部状态）。
    tc_applied: f32,
    /// 牵引力控制总开关（含前馈限扭与滑移率反馈）。默认关闭，由
    /// `CarParams::traction_control` / `vehicles.toml` 逐车开启；
    /// 关闭后发动机扭矩不受电子限扭，用于隔离差速器的机械行为。
    tc_enabled: bool,
    traction_limit_n: f32,
    torque_limit_nm: f32,
    torque_limited: bool,
    last_wheel_torque_nm: [f32; 4],
    /// 发动机真实角速度（rad/s）：离合器锁止时被 gearbox 转速钳住，
    /// 滑摩时按 `I_e·dω/dt = T_e − T_c` 积分，可超过 redline（由软限转压回）。
    engine_omega_rad_s: f32,
    /// 离合器（规格 + 状态）。
    clutch: Clutch,
    /// 上一子步的 dt，供 `wheel_torques_nm` 推进有状态差速器。
    last_dt: f32,
    /// 发动机侧指示净扭矩（过离合器前），诊断用。
    indicated_engine_torque_nm: f32,
    /// 最近一次离合器输出状态（诊断）。
    clutch_locked: bool,
    clutch_slip_rad_s: f32,
    /// 中央 / 两根轴的轮间差速器状态（LSD/Locked 耦合用；Open/FixedSplit 忽略）。
    diff_state_center: Option<DifferentialState>,
    diff_state_axle: [DifferentialState; 2],
}

const SHIFT_TIME_S: f32 = 0.12;
const DRIVETRAIN_EFFICIENCY: f32 = 0.9;

impl Drivetrain {
    pub fn new(params: &CarParams) -> Self {
        Self {
            gear: 1,
            rpm: params.idle_rad_s,
            drive_force_n: 0.0,
            engine_torque_nm: 0.0,
            reduction: 1.0,
            shift_timer: 0.0,
            last_throttle: 0.0,
            tc_applied: 1.0,
            tc_enabled: params.traction_control,
            traction_limit_n: 0.0,
            torque_limit_nm: 0.0,
            torque_limited: false,
            last_wheel_torque_nm: [0.0; 4],
            engine_omega_rad_s: params.idle_rad_s,
            clutch: Clutch::new(ClutchSpec::from_car(params)),
            last_dt: 0.0,
            indicated_engine_torque_nm: 0.0,
            clutch_locked: false,
            clutch_slip_rad_s: 0.0,
            diff_state_center: params
                .center_differential
                .map(|_| DifferentialState::default()),
            diff_state_axle: [DifferentialState::default(); 2],
        }
    }

    pub fn diagnostics(&self) -> DrivetrainDiagnostics {
        DrivetrainDiagnostics {
            shifting: self.shift_timer > 0.0,
            shift_remaining_s: self.shift_timer,
            tc_applied: self.tc_applied,
            traction_limit_n: self.traction_limit_n,
            torque_limit_nm: self.torque_limit_nm,
            torque_limited: self.torque_limited,
            actual_throttle: self.last_throttle,
            engine_torque_nm: self.engine_torque_nm,
            indicated_engine_torque_nm: self.indicated_engine_torque_nm,
            engine_omega_rad_s: self.engine_omega_rad_s,
            clutch_engagement: self.clutch.state.engagement,
            clutch_locked: self.clutch_locked,
            clutch_slip_rad_s: self.clutch_slip_rad_s,
            wheel_torque_nm: self.last_wheel_torque_nm,
        }
    }

    /// 发动机+飞轮+离合换算到驱动轮的惯量系数（阶段 1 默认 0.08 kg·m²）
    /// 与滑摩期折算比例（阶段 1 = 1.0，保持与旧常数数值等价）。
    pub fn engine_inertia_kg_m2(&self) -> f32 {
        self.clutch.spec.engine_inertia_kg_m2
    }

    pub fn clutch_inertia_scale(&self) -> f32 {
        self.clutch.inertia_scale()
    }

    /// 当前离合器规格（只读诊断/测试用）。
    pub fn clutch_spec(&self) -> ClutchSpec {
        self.clutch.spec
    }

    /// 覆盖离合器规格（标定/测试用，不涉及 FFI）。
    pub fn set_clutch_spec(&mut self, spec: ClutchSpec) {
        self.clutch.spec = spec;
    }

    /// 发动机角速度（rad/s）诊断。
    pub fn engine_omega_rad_s(&self) -> f32 {
        self.engine_omega_rad_s
    }

    /// 有状态差速器用的 dt 钩子（内联单测直接调 `wheel_torques_nm` 时用）。
    pub fn set_last_dt(&mut self, dt: f32) {
        self.last_dt = dt;
    }

    pub fn drive_force_n(&self, _params: &CarParams) -> f32 {
        self.drive_force_n
    }

    /// 开关牵引力控制。关闭时前馈限扭与滑移率反馈都不生效，
    /// 便于观察开放式差速器本身的扭矩分配与单侧空转。
    pub fn set_tc_enabled(&mut self, enabled: bool) {
        self.tc_enabled = enabled;
        if !enabled {
            self.tc_applied = 1.0;
        }
    }

    pub fn tc_enabled(&self) -> bool {
        self.tc_enabled
    }

    /// 发动机经过离合器、变速箱、主减和效率之后，送到差速器壳上的扭矩（N·m）。
    /// 正值驱动车辆前进；倒挡或发动机制动时为负。
    pub fn axle_input_torque_nm(&self) -> f32 {
        let direction = if self.gear < 0 { -1.0 } else { 1.0 };
        direction * self.engine_torque_nm * self.reduction * DRIVETRAIN_EFFICIENCY
    }

    /// 每个车轮（FL, FR, RL, RR）这一子步得到的传动扭矩（N·m），非驱动轮为 0。
    ///
    /// 扭矩经 [`Differential::split_step`] 分配：四驱先过中央差速器再到前后轴的
    /// 轮间差速器，两驱只过一根轴的轮间差速器。每个差速器持有自己的
    /// [`DifferentialState`]（LSD/Locked 的弹性-塑性耦合）；Open/FixedSplit 忽略
    /// state 与 dt。`dt` 取 `update` 记下的 `last_dt`（内联单测可用 `set_last_dt`）。
    /// `wheel_omega` 是各轮**上一步**的角速度。
    pub fn wheel_torques_nm(&mut self, params: &CarParams, wheel_omega: &[f32; 4]) -> [f32; 4] {
        let mut out = [0.0; 4];
        let input = self.axle_input_torque_nm();
        let axle_omega = [
            [wheel_omega[0], wheel_omega[1]],
            [wheel_omega[2], wheel_omega[3]],
        ];
        let axle_mean_omega = [
            (axle_omega[0][0] + axle_omega[0][1]) * 0.5,
            (axle_omega[1][0] + axle_omega[1][1]) * 0.5,
        ];
        let dt = self.last_dt;
        match params.center_differential {
            // 四驱：中央差速器先分给前后轴，每根轴再由自己的轮间差速器分给左右轮。
            Some(center) => {
                let center_state = self
                    .diff_state_center
                    .get_or_insert_with(DifferentialState::default);
                let c = center.split_step(
                    center_state,
                    &DiffInput {
                        input_torque_nm: input,
                        omega: axle_mean_omega,
                    },
                    dt,
                );
                for axle in 0..2 {
                    let a = params.axle_differential.split_step(
                        &mut self.diff_state_axle[axle],
                        &DiffInput {
                            input_torque_nm: c.output_torque_nm[axle],
                            omega: axle_omega[axle],
                        },
                        dt,
                    );
                    out[axle * 2..axle * 2 + 2].copy_from_slice(&a.output_torque_nm);
                }
            }
            // 两驱：只有一根轴的轮间差速器；另一根轴是自由的。
            // 四驱但中央差速器是 None（配置缺失）：按前后 50/50 均分
            // （等价 `FixedSplit { front_bias: 0.5 }`），不能静默把后轴丢掉。
            None => match params.drive {
                DriveLayout::Front | DriveLayout::Rear => {
                    let driven = if params.drive == DriveLayout::Front { 0 } else { 1 };
                    let a = params.axle_differential.split_step(
                        &mut self.diff_state_axle[driven],
                        &DiffInput {
                            input_torque_nm: input,
                            omega: axle_omega[driven],
                        },
                        dt,
                    );
                    out[driven * 2..driven * 2 + 2].copy_from_slice(&a.output_torque_nm);
                }
                DriveLayout::All => {
                    debug_assert!(
                        params.center_differential.is_some(),
                        "DriveLayout::All 应有 center_differential；缺失时按 50/50 均分"
                    );
                    let mut center_state = DifferentialState::default();
                    let c = Differential::FixedSplit { front_bias: 0.5 }.split_step(
                        &mut center_state,
                        &DiffInput {
                            input_torque_nm: input,
                            omega: axle_mean_omega,
                        },
                        dt,
                    );
                    for axle in 0..2 {
                        let a = params.axle_differential.split_step(
                            &mut self.diff_state_axle[axle],
                            &DiffInput {
                                input_torque_nm: c.output_torque_nm[axle],
                                omega: axle_omega[axle],
                            },
                            dt,
                        );
                        out[axle * 2..axle * 2 + 2].copy_from_slice(&a.output_torque_nm);
                    }
                }
            },
        }
        self.last_wheel_torque_nm = out;
        out
    }

    /// 差速器壳（变速箱输入轴）当前角速度（rad/s），由各轮角速度经差速器
    /// 模型反推。发动机转速与红线切断都用它，而不是某个单轮的转速。
    pub fn driveline_omega(&self, params: &CarParams, wheel_omega: &[f32; 4]) -> f32 {
        driveline_omega(params, wheel_omega)
    }

    /// 每子步调用。把 `state.gear` / `state.rpm` 写成一致的值。
    pub fn update(
        &mut self,
        dt: f32,
        state: &mut VehicleState,
        input: &VehicleInput,
        params: &CarParams,
        traction_cap_n: [f32; 4],
        slip_target: f32,
    ) {
        self.last_dt = dt;
        self.shift_timer = (self.shift_timer - dt).max(0.0);

        let near_stop = state.forward_speed_mps.abs() < 1.0;
        if input.shift_up && self.shift_timer <= 0.0 {
            if self.gear < 0 {
                if near_stop {
                    self.begin_shift(1);
                }
            } else if (self.gear as usize) < params.gear_ratios.len() {
                self.begin_shift(self.gear + 1);
            }
        }
        if input.shift_down && self.shift_timer <= 0.0 {
            if self.gear > 1 {
                self.begin_shift(self.gear - 1);
            } else if self.gear == 1 && near_stop {
                self.begin_shift(-1);
            }
        }

        // 传动输入轴（差速器壳）的角速度来自**驱动轮**，而不是车身速度：
        // 单侧低附着空转时，转速会随空转轮升高，这是开放式差速器的行为。
        // 轮速顺序恒为 [FL, FR, RL, RR]。
        let wheel_omega = [
            state.wheels[0].spin_vel,
            state.wheels[1].spin_vel,
            state.wheels[2].spin_vel,
            state.wheels[3].spin_vel,
        ];
        let shell_omega = driveline_omega(params, &wheel_omega);
        let reduction = self.reduction(params);
        let gear_sign = if self.gear < 0 { -1.0 } else { 1.0 };
        // 变速器输入轴（离合器从动侧）角速度：倒车时轮速为负，
        // 乘 gear_sign 后输入轴与发动机同向为正（解决旧模型倒车被 clamp 到 idle）。
        let gearbox_omega = shell_omega * reduction * gear_sign;

        // 牵引力控制：前馈限扭 + 滑移率反馈（快切慢回）。
        //
        // 1) 前馈：驱动轮当前载荷下的纵向附着上限（取各轮预算的最弱一侧，见下），
        //    换算成发动机扭矩上限（取峰值附着的 96%，让轮胎工作点在力-滑移
        //    曲线的上升段，那里对驱动力矩是稳定的）。
        // 2) 反馈：滑移率超过目标带时快速收油，回到带内后以有限速率
        //    恢复。真实的 TC 也是“快切慢回”，纯瞬时 bang-bang 在
        //    AWD 大齿比车（doff 1 档 18.3:1）上会 25 Hz 正负抖动。
        //
        // 目标滑移率取轮胎纵向峰值滑移率 `peak_slip_ratio`：低于它
        // 说明还在上升段，不应该干预；超过 ~1.5 倍说明已滑到下降段。
        let driven = driven_wheels(params.drive);
        let mut tc_target = 1.0f32;
        if !self.tc_enabled {
            self.tc_applied = 1.0;
        } else {
            if input.throttle > 0.05 && slip_target > 1e-4 {
                let mut max_slip = 0.0f32;
                for &i in driven {
                    max_slip = max_slip.max(state.wheels[i].slip_ratio.abs());
                }
                let lo = slip_target;
                let span = (0.8 * slip_target).max(0.06);
                tc_target = (1.0 - ((max_slip - lo) / span).clamp(0.0, 1.0)).clamp(0.0, 1.0);
            }
            // 快切慢回：收油可以瞬时，回油最慢 4/s（0.25 s 从 0 回到 1）。
            if tc_target < self.tc_applied {
                self.tc_applied = tc_target;
            } else {
                self.tc_applied = (self.tc_applied + dt * 4.0).min(tc_target);
            }
        }
        let tc = self.tc_applied;
        // 换挡时切断动力；松油门留一点发动机制动。
        let throttle = if self.shift_timer > 0.0 {
            0.0
        } else {
            input.throttle * tc
        };
        // 前馈附着限扭：engine_torque ≤ traction_force·r / (reduction·eff)。
        //
        // 已改为“最弱一侧”公式（P0 阶段先行落地）：traction_force =
        // n_driven · min(各驱动轮预算)，开放式差速器下最弱一侧先空转。
        // doff / 极限测试的标定留到后续阶段。
        let traction_force_n: f32 = driven.len() as f32
            * driven
                .iter()
                .map(|&i| traction_cap_n[i].max(0.0))
                .fold(f32::INFINITY, f32::min)
                .max(0.0);
        let tq_limit = if traction_force_n > 1.0 {
            traction_force_n * params.wheel_radius_avg()
                / (reduction.abs() * DRIVETRAIN_EFFICIENCY).max(1e-3)
        } else {
            0.0
        };
        let applied_limit = if self.tc_enabled {
            tq_limit
        } else {
            f32::INFINITY
        };

        // 发动机扭矩：曲线按**真实** engine_omega（不是 HUD 的 rpm clamp）。
        let idle = params.idle_rad_s;
        let redline = params.redline_rad_s;
        let spec = self.clutch.spec;
        let engine_omega = self.engine_omega_rad_s;
        let shape = torque_shape_at(&params.torque_shape, engine_omega, idle, redline);
        let requested_torque = params.peak_torque_nm * shape * throttle;
        // 红线软限转：只乘正驱动扭矩，发动机制动负扭矩保留。
        let redline_factor =
            redline_torque_factor(engine_omega, redline, REDLINE_SOFT_BAND_RAD_S);
        // 发动机制动按发动机角速度（rpm）给，替代旧的 |v|/3 车速因子。
        let engine_brake = engine_brake_torque(
            params.peak_torque_nm,
            shape,
            engine_omega,
            redline,
            throttle,
            &spec,
        );
        // 怠速调节器：低于怠速且松油门时补扭，保证静止怠速不熄火；
        // 离合分离时只作用于发动机，不会让车轮蠕动。
        let idle_torque = idle_governor_torque(engine_omega, idle, throttle, &spec);
        let indicated_torque = requested_torque.min(applied_limit) * redline_factor
            - engine_brake
            + idle_torque;

        // 离合器：自动执行器指令（换挡/起步/刹停/行驶/倒挡）→ 滑摩或锁止。
        let cmd = engagement_command_for_engine(
            throttle,
            self.shift_timer > 0.0,
            self.gear,
            state.forward_speed_mps,
            engine_omega,
            gearbox_omega,
            idle,
            redline,
            &spec,
            &params.torque_shape,
            params.peak_torque_nm,
            // 抓地预算（TC 关闭为 ∞）；离合内部再按 target·throttle 钳。
            applied_limit,
        );
        let co = self.clutch.step(ClutchInput {
            dt,
            engine_omega_rad_s: engine_omega,
            gearbox_omega_rad_s: gearbox_omega,
            engine_torque_nm: indicated_torque,
            engagement_command: cmd,
        });
        self.engine_omega_rad_s = co.engine_omega_rad_s;
        self.clutch_locked = co.locked;
        self.clutch_slip_rad_s = co.slip_omega_rad_s;
        self.indicated_engine_torque_nm = indicated_torque;
        // 对外语义：engine_torque_nm = 离合器传给变速器输入轴的扭矩
        //（`axle_input_torque_nm` 与扭矩守恒测试用它）。
        self.engine_torque_nm = co.transmitted_torque_nm;
        // state.rpm 保持 HUD/FFI 兼容：真实发动机角速度夹在 idle..redline。
        self.rpm = co.engine_omega_rad_s.clamp(idle, redline);
        self.traction_limit_n = traction_force_n;
        self.torque_limit_nm = tq_limit;
        self.torque_limited = self.tc_enabled && requested_torque > tq_limit + 1e-4;
        self.reduction = reduction;
        let direction = if self.gear < 0 { -1.0 } else { 1.0 };
        self.drive_force_n = direction * self.engine_torque_nm * reduction * DRIVETRAIN_EFFICIENCY
            / params.wheel_radius_avg();

        // 自动换挡（占位：阈值逻辑本阶段不变，用本步子更新后的 rpm/engine_omega
        // 判断；只加降挡过转保护——新档对应转速超过 redline*0.98 则禁止降挡）。
        // 只有离合器已锁止（发动机与当前档位同步）才换挡：否则换挡后发动机仍
        // 高速滑摩（离合器分开、转速不降）会连锁升到最高档（旧模型的假 rpm
        // 跟随会在一步内降 1.8% 自动避开）。
        let synced = self.clutch_locked;
        if self.shift_timer <= 0.0 && synced && params.gear_ratios.len() > 1 && self.gear >= 1 {
            if self.rpm > redline * 0.985 && (self.gear as usize) < params.gear_ratios.len() {
                self.begin_shift(self.gear + 1);
            } else if self.rpm < idle * 1.25 && self.gear > 1 && state.forward_speed_mps < 30.0 {
                let new_gear = self.gear - 1;
                let new_reduction = Self::reduction_for(new_gear, params);
                let target_omega = (shell_omega * new_reduction * gear_sign).abs();
                if target_omega <= redline * 0.98 {
                    self.begin_shift(new_gear);
                }
            }
        }

        self.last_throttle = throttle;
        state.gear = self.gear;
        state.rpm = self.rpm;
    }

    /// 开始换挡：立即切到新档并启动换挡计时。离合器分离由
    /// `engagement_command(shifting = true)` 下发（cmd = 0），保持旧模型
    /// “档位立即切换”的时间语义。
    fn begin_shift(&mut self, new_gear: i8) {
        self.gear = new_gear;
        self.shift_timer = SHIFT_TIME_S;
    }

    fn reduction_for(gear: i8, params: &CarParams) -> f32 {
        if gear < 0 {
            return 1.0 / params.reverse_ratio_inverse.max(1e-6);
        }
        let idx = (gear.max(1) as usize) - 1;
        params
            .gear_ratios
            .get(idx)
            .copied()
            .filter(|r| *r > 1e-6)
            .map(|r| 1.0 / r)
            .unwrap_or(1.0)
    }

    fn reduction(&self, params: &CarParams) -> f32 {
        Self::reduction_for(self.gear, params)
    }
}

/// 该驱动布局下被驱动的车轮（顺序恒为 FL, FR, RL, RR）。
fn driven_wheels(drive: DriveLayout) -> &'static [usize] {
    match drive {
        DriveLayout::Front => &[0, 1],
        DriveLayout::Rear => &[2, 3],
        DriveLayout::All => &[0, 1, 2, 3],
    }
}

/// 变速器/主减输入侧（差速器壳）角速度，单位 rad/s。
///
/// 两驱取该轴轮间差速器的纯运动学输入角速度（左右平均）；四驱取中央
/// 差速器的输入角速度（前后轴平均）。用 [`Differential::input_omega`]，
/// 不再用 0 扭矩的 `split`（后者会带入扭矩耦合逻辑/状态）。
fn driveline_omega(params: &CarParams, wheel_omega: &[f32; 4]) -> f32 {
    let front = (wheel_omega[0] + wheel_omega[1]) * 0.5;
    let rear = (wheel_omega[2] + wheel_omega[3]) * 0.5;
    match params.center_differential {
        Some(center) => center.input_omega([front, rear]),
        None => match params.drive {
            DriveLayout::Front => params
                .axle_differential
                .input_omega([wheel_omega[0], wheel_omega[1]]),
            DriveLayout::Rear => params
                .axle_differential
                .input_omega([wheel_omega[2], wheel_omega[3]]),
            // 四驱但中央差速器缺失：按前后 50/50 均分（与 wheel_torques_nm 一致）。
            DriveLayout::All => {
                let front = params
                    .axle_differential
                    .input_omega([wheel_omega[0], wheel_omega[1]]);
                let rear = params
                    .axle_differential
                    .input_omega([wheel_omega[2], wheel_omega[3]]);
                0.5 * front + 0.5 * rear
            }
        },
    }
}

/// 在 `idle..redline` 区间上按比例采样归一化扭矩形状。
pub fn torque_shape_at(shape: &[f32], rpm: f32, idle: f32, redline: f32) -> f32 {
    if shape.is_empty() {
        return 1.0;
    }
    if shape.len() == 1 {
        return shape[0];
    }
    let span = (redline - idle).max(1e-3);
    let t = ((rpm - idle) / span).clamp(0.0, 1.0);
    let x = t * (shape.len() - 1) as f32;
    let i = x.floor() as usize;
    let j = (i + 1).min(shape.len() - 1);
    let f = x - i as f32;
    shape[i] * (1.0 - f) + shape[j] * f
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::differential::Differential;

    #[test]
    fn torque_shape_samples_endpoints() {
        let s = [0.5, 1.0, 0.75];
        assert!((torque_shape_at(&s, 100.0, 100.0, 700.0) - 0.5).abs() < 1e-6);
        assert!((torque_shape_at(&s, 700.0, 100.0, 700.0) - 0.75).abs() < 1e-6);
        // 中点 = 1.0
        assert!((torque_shape_at(&s, 400.0, 100.0, 700.0) - 1.0).abs() < 1e-6);
    }

    #[test]
    fn torque_shape_clamps_outside() {
        let s = [0.5, 1.0, 0.75];
        assert!((torque_shape_at(&s, 0.0, 100.0, 700.0) - 0.5).abs() < 1e-6);
        assert!((torque_shape_at(&s, 5000.0, 100.0, 700.0) - 0.75).abs() < 1e-6);
    }

    fn layout_params(layout: &str) -> CarParams {
        use crate::assets::{CarData, Mech, MechFile};
        let car = CarData {
            car_id: "test".into(),
            mech: MechFile {
                named: Mech {
                    mass_kg: Some(1200.0),
                    drive_layout: Some(layout.into()),
                    ..Default::default()
                },
            },
            sim_mech: None,
            curve: None,
        };
        CarParams::from_car(&car)
    }

    #[test]
    fn driveline_omega_comes_from_driven_wheel_speeds() {
        let mut params = layout_params("Rear");
        params.axle_differential = Differential::Open;
        // 后驱：后轴左右平均。
        assert_eq!(driveline_omega(&params, &[999.0, 999.0, 10.0, 60.0]), 35.0);
        params = layout_params("Front");
        params.axle_differential = Differential::Open;
        assert_eq!(driveline_omega(&params, &[10.0, 60.0, 999.0, 999.0]), 35.0);
        params = layout_params("Four");
        params.center_differential = Some(Differential::Open);
        // 四驱：中央差速器取前后轴平均轮速的平均。
        assert_eq!(
            driveline_omega(&params, &[10.0, 60.0, 20.0, 40.0]),
            32.5
        );
        // 单侧空转：开放式差速器壳转速是两侧平均，会随空转侧上升。
        let mut open_rear = layout_params("Rear");
        open_rear.axle_differential = Differential::Open;
        let spin = driveline_omega(&open_rear, &[0.0, 0.0, 10.0, 90.0]);
        assert_eq!(spin, 50.0);
    }

    #[test]
    fn traction_control_follows_car_params() {
        let mut params = layout_params("Rear");
        assert!(!params.traction_control, "默认应关闭 TC");
        assert!(!Drivetrain::new(&params).tc_enabled());
        params.traction_control = true;
        assert!(Drivetrain::new(&params).tc_enabled());
    }

    #[test]
    fn wheel_torques_split_equally_regardless_of_wheel_speed() {
        let mut dt = Drivetrain::new(&layout_params("Rear"));
        dt.engine_torque_nm = 400.0;
        dt.reduction = 3.0;
        let input = 400.0 * 3.0 * DRIVETRAIN_EFFICIENCY;
        let mut params = layout_params("Rear");
        params.axle_differential = Differential::Open;
        // 轮速差异不影响开式扭矩分配。
        for omega in [[0.0; 4], [0.0, 0.0, 10.0, 90.0], [-5.0, -5.0, -10.0, -10.0]] {
            let t = dt.wheel_torques_nm(&params, &omega);
            assert_eq!(t[0], 0.0);
            assert_eq!(t[1], 0.0);
            assert!((t[2] - input * 0.5).abs() < 1e-4);
            assert_eq!(t[2], t[3]);
        }
        assert_eq!(dt.diagnostics().wheel_torque_nm[2], input * 0.5);

        let mut dt = Drivetrain::new(&layout_params("Front"));
        dt.engine_torque_nm = 400.0;
        dt.reduction = 3.0;
        let mut front = layout_params("Front");
        front.axle_differential = Differential::Open;
        let t = dt.wheel_torques_nm(&front, &[0.0; 4]);
        assert!((t[0] - input * 0.5).abs() < 1e-4);
        assert_eq!(t[0], t[1]);
        assert_eq!((t[2], t[3]), (0.0, 0.0));

        let mut dt = Drivetrain::new(&layout_params("Four"));
        dt.engine_torque_nm = 400.0;
        dt.reduction = 3.0;
        let mut four = layout_params("Four");
        four.center_differential = Some(Differential::Open);
        let t = dt.wheel_torques_nm(&four, &[0.0; 4]);
        for v in t {
            assert!((v - input * 0.25).abs() < 1e-4);
        }
    }
}
