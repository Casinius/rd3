//! 传动：档位、转速、轮上驱动力。
//!
//! 资产里的 `gear_ratio_inverse_slot_N` 是 **反向比**（`1/ratio`）：0.091 → 11:1 的一档，
//! 0.222 → 4.5:1 的五档。单调递增，槽位 6 常为 0（表示没有该档）。
//!
//! 换挡耗时、牵引力控制与发动机制动在本文件里；扭矩怎么分到左右轮见
//! [`super::differential`]（开放式，资产里没有限滑规格）。
//! 还缺的：离合/液力变矩器、涡轮迟滞。这些没有资产来源，必须自己写。

use super::differential::DiffInput;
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
    pub engine_torque_nm: f32,
    /// 差速器分给各轮（FL, FR, RL, RR）的传动扭矩（N·m），非驱动轮为 0；
    /// 红线切断之前的值。
    pub wheel_torque_nm: [f32; 4],
}

pub struct Drivetrain {
    pub gear: i8,
    pub rpm: f32,
    /// 当前轮上驱动力（N），由 `update` 算好供 `drive_force_n` 读取（旧接口，保留）。
    pub drive_force_n: f32,
    /// 发动机净扭矩（已含油门与发动机制动）。
    pub engine_torque_nm: f32,
    /// 当前总减速比 = 1 / gear_ratio_inverse。
    pub reduction: f32,
    shift_timer: f32,
    /// 最近一次 TC 修正后的油门（诊断用；写回 state.throttle）。
    pub last_throttle: f32,
    /// TC 当前生效比例（快切慢回的内部状态）。
    tc_applied: f32,
    /// 牵引力控制总开关（含前馈限扭与滑移率反馈）。默认开启；
    /// 关闭后发动机扭矩不受电子限扭，用于隔离差速器的机械行为。
    tc_enabled: bool,
    traction_limit_n: f32,
    torque_limit_nm: f32,
    torque_limited: bool,
    last_wheel_torque_nm: [f32; 4],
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
            tc_enabled: true,
            traction_limit_n: 0.0,
            torque_limit_nm: 0.0,
            torque_limited: false,
            last_wheel_torque_nm: [0.0; 4],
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
            wheel_torque_nm: self.last_wheel_torque_nm,
        }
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
    /// 扭矩经 `Differential::split` 分配：四驱先过中央差速器再到前后轴的轮间差速器，
    /// 两驱只过一根轴的轮间差速器。`wheel_omega` 是各轮**上一步**的角速度，
    /// 开放式差速器不按它分扭矩，但它决定差速器壳（也就是发动机）应有的转速。
    pub fn wheel_torques_nm(&mut self, params: &CarParams, wheel_omega: &[f32; 4]) -> [f32; 4] {
        let mut out = [0.0; 4];
        let input = self.axle_input_torque_nm();
        let axle_omega = [
            [wheel_omega[0], wheel_omega[1]],
            [wheel_omega[2], wheel_omega[3]],
        ];
        match params.center_differential {
            // 四驱：中央差速器先分给前后轴，每根轴再由自己的轮间差速器分给左右轮。
            Some(center) => {
                let c = center.split(&DiffInput {
                    input_torque_nm: input,
                    omega: [
                        (axle_omega[0][0] + axle_omega[0][1]) * 0.5,
                        (axle_omega[1][0] + axle_omega[1][1]) * 0.5,
                    ],
                });
                for axle in 0..2 {
                    let a = params.axle_differential.split(&DiffInput {
                        input_torque_nm: c.output_torque_nm[axle],
                        omega: axle_omega[axle],
                    });
                    out[axle * 2..axle * 2 + 2].copy_from_slice(&a.output_torque_nm);
                }
            }
            // 两驱：只有一根轴的轮间差速器；另一根轴是自由的。
            None => {
                let driven = match params.drive {
                    DriveLayout::Front => 0,
                    DriveLayout::Rear => 1,
                    DriveLayout::All => 0,
                };
                let a = params.axle_differential.split(&DiffInput {
                    input_torque_nm: input,
                    omega: axle_omega[driven],
                });
                out[driven * 2..driven * 2 + 2].copy_from_slice(&a.output_torque_nm);
            }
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
        self.shift_timer = (self.shift_timer - dt).max(0.0);

        let near_stop = state.forward_speed_mps.abs() < 1.0;
        if input.shift_up && self.shift_timer <= 0.0 {
            if self.gear < 0 {
                if near_stop {
                    self.gear = 1;
                    self.shift_timer = SHIFT_TIME_S;
                }
            } else if (self.gear as usize) < params.gear_ratios.len() {
                self.gear += 1;
                self.shift_timer = SHIFT_TIME_S;
            }
        }
        if input.shift_down && self.shift_timer <= 0.0 {
            if self.gear > 1 {
                self.gear -= 1;
                self.shift_timer = SHIFT_TIME_S;
            } else if self.gear == 1 && near_stop {
                self.gear = -1;
                self.shift_timer = SHIFT_TIME_S;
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
        // 刚性传动算出的“轮速对应转速”。
        let geared = (shell_omega * reduction).clamp(params.idle_rad_s, params.redline_rad_s);

        // 离合器/变矩器滑移：起步或低速时，发动机可以脱离轮速升到扭矩区。
        // 没有这一项，静止时 rpm 恒为怠速 → 扭矩取曲线最低点 → 车永远不动。
        // 速度越低允许的滑移越大；到 15 m/s 之后基本刚性连接。
        let driveline_speed_mps = shell_omega * params.wheel_radius_avg();
        let slip = 1.0 - (driveline_speed_mps.abs() / 15.0).clamp(0.0, 1.0);
        let free_rev = params.idle_rad_s
            + (params.redline_rad_s * 0.55 - params.idle_rad_s) * input.throttle * slip;
        let target_rpm = if self.shift_timer > 0.0 {
            self.rpm
        } else {
            geared
                .max(free_rev)
                .clamp(params.idle_rad_s, params.redline_rad_s)
        };
        // 一阶跟随，避免转速瞬跳（机械上是离合滑移/惯量的粗糙替代）
        self.rpm += (target_rpm - self.rpm) * (dt * 18.0).min(1.0);

        // 自动换挡（占位：真正的换挡逻辑应看油门与坡度）
        if self.shift_timer <= 0.0 && params.gear_ratios.len() > 1 && self.gear >= 1 {
            if self.rpm > params.redline_rad_s * 0.985
                && (self.gear as usize) < params.gear_ratios.len()
            {
                self.gear += 1;
                self.shift_timer = SHIFT_TIME_S;
            } else if self.rpm < params.idle_rad_s * 1.25
                && self.gear > 1
                && state.forward_speed_mps < 30.0
            {
                self.gear -= 1;
                self.shift_timer = SHIFT_TIME_S;
            }
        }

        let shape = torque_shape_at(
            &params.torque_shape,
            self.rpm,
            params.idle_rad_s,
            params.redline_rad_s,
        );
        // 牵引力控制：前馈限扭 + 滑移率反馈（快切慢回）。
        //
        // 1) 前馈：驱动轮当前载荷下的纵向附着上限（按轮预算后求和，见下），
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
        // 这里是旧标定：把各驱动轮的附着预算 `traction_cap_n` 求和（按轮计算、
        // 再汇总）。开放式差速器下真正不触发空转的**输入**上限其实是
        // n_driven · min(各驱动轮预算)（每轮扭矩相等，最弱一侧先空转），但直接
        // 换用最小值会让单侧载荷转移时的限扭随悬挂振荡把油门砍到 0；45gt 的
        // 极限测试因此提前翻车，doff 0-100 也变慢。按标定计划，把 TC 前馈换成
        // 最弱一侧公式属于下一阶段（2b），需连同 TC 反馈一起重标定。
        let traction_force_n: f32 = driven
            .iter()
            .map(|&i| traction_cap_n[i].max(0.0))
            .sum();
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
        // 发动机制动随车速出现：静止时刹车扭矩会变成“倒车蠕动”，没有意义。
        let speed_factor = (state.forward_speed_mps.abs() / 3.0).min(1.0);
        let engine_brake = 0.06 * (1.0 - throttle) * speed_factor;
        let requested_torque = params.peak_torque_nm * shape * throttle;
        self.traction_limit_n = traction_force_n;
        self.torque_limit_nm = tq_limit;
        self.torque_limited = self.tc_enabled && requested_torque > tq_limit + 1e-4;
        self.engine_torque_nm = requested_torque.min(applied_limit)
            - params.peak_torque_nm * shape * engine_brake;
        self.reduction = reduction;
        let direction = if self.gear < 0 { -1.0 } else { 1.0 };
        self.drive_force_n = direction * self.engine_torque_nm * reduction * DRIVETRAIN_EFFICIENCY
            / params.wheel_radius_avg();

        self.last_throttle = throttle;
        state.gear = self.gear;
        state.rpm = self.rpm;
    }

    fn reduction(&self, params: &CarParams) -> f32 {
        if self.gear < 0 {
            return 1.0 / params.reverse_ratio_inverse.max(1e-6);
        }
        let idx = (self.gear.max(1) as usize) - 1;
        params
            .gear_ratios
            .get(idx)
            .copied()
            .filter(|r| *r > 1e-6)
            .map(|r| 1.0 / r)
            .unwrap_or(1.0)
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
/// 两驱取该轴轮间差速器的输入角速度（左右平均）；四驱取中央差速器的输入
/// 角速度（前后轴平均）。都由 `Differential::split` 返回，和扭矩分配用
/// 同一个模型，不另行推导。
fn driveline_omega(params: &CarParams, wheel_omega: &[f32; 4]) -> f32 {
    let front = (wheel_omega[0] + wheel_omega[1]) * 0.5;
    let rear = (wheel_omega[2] + wheel_omega[3]) * 0.5;
    match params.center_differential {
        Some(center) => center
            .split(&DiffInput {
                input_torque_nm: 0.0,
                omega: [front, rear],
            })
            .input_omega,
        None => {
            let driven = driven_wheels(params.drive);
            params
                .axle_differential
                .split(&DiffInput {
                    input_torque_nm: 0.0,
                    omega: [wheel_omega[driven[0]], wheel_omega[driven[1]]],
                })
                .input_omega
        }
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
