//! 差速器：把一根输入轴的扭矩分给两个输出端，并给出输入轴应有的转速。
//!
//! 两个输出端按用途不同：
//! * **轮间差速器**：两端是同一根轴的左右车轮（半轴比 1:1）；
//! * **中央差速器**（四驱）：两端是前轴和后轴——为了和轮间差速器用同一套
//!   量纲，角速度都折算到**轮侧**（前后主减比相同的时候，这正是输入轴
//!   转速除以当前档位的减速比）。
//!
//! 这是一个纯函数模块：输入状态，输出之后所有计算会用到的数值，自己不保存
//! 状态、不读时钟，和 [`crate::sim::brush`] / [`crate::sim::suspension`] 一样。
//!
//! ## 开放式差速器不是"限扭到低附着侧"
//!
//! 开放式差速器两侧的输出扭矩**恒相等**。低附着侧的轮胎出不了那么多力时，
//! 这一侧会加速空转，多余的动力**不会**转到高附着侧。把两侧都裁到低附着
//! 轮的上限，那是牵引力控制（电子限扭）做的事，不是差速器。
//! 扭矩在这里只做分配；"能用到多少"仍由各轮的轮胎接触决定。
//!
//! ## 限滑差速器（LSD）
//!
//! [`Differential::LimitedSlip`] 在开式差速器的平均分配之上叠加一个
//! **耦合扭矩**：它把扭矩从转得快的一侧挪到转得慢的一侧，大小不超过
//! `preload_nm + lock_ratio·|input_torque|`。两侧输出之和仍等于输入扭矩，
//! 耦合扭矩是**内部**力矩（左轮 +T_c、右轮 −T_c），不凭空增减能量。
//! 当两侧转速相同（差速为 0）时退化为纯平均分配；差速越大，越快收敛。
//!
//! 耦合扭矩的符号只取决于 `omega[0] − omega[1]`，因此左右镜像对称。
//!
//! ## 资产里没有差速器规格
//!
//! `decompiled/data/cars/*.json` 没有锁止系数或预载字段，所以每台车先验
//! [`Differential::Open`]；限滑型号留给有数据来源之后再加。

/// 差速器型号。
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum Differential {
    /// 开放式：两侧输出扭矩恒等于输入的一半，输入轴转速 = 两侧平均。
    Open,
    /// 限滑（LSD）：开式分配 + 有界耦合扭矩 `preload_nm + lock_ratio·|T_in|`。
    ///
    /// * `lock_ratio`：锁止率 0..1。1.0 ≈ 完全锁死（耦合扭矩最多等于输入扭矩），
    ///   0.3 ≈ 典型机械式 LSD（离合片/锥齿轮的 30% 锁止率）。
    /// * `preload_nm`：预载（N·m）。两侧都无驱动扭矩时（滑行/发动机制动）
    ///   仍有的最小耦合，产生差速器特有的拖拽感。
    LimitedSlip { lock_ratio: f32, preload_nm: f32 },
    /// 锁止（spool / 焊死）：以 `lock_ratio = 1` + 大预载的耦合极限**近似**，
    /// 不是严格的速度约束（严格锁止需要在轮积分处做约束求解，见文档）。
    /// 当前没有默认车型使用它。
    Locked,
    /// 固定扭矩分配（中央差速器/分动箱）：`front_bias ∈ [0, 1]`，
    /// `out0 = T·b`、`out1 = T·(1−b)`；功率守恒给出 `input_omega = b·ω0 + (1−b)·ω1`。
    FixedSplit { front_bias: f32 },
}

/// 有状态耦合路径（[`Differential::split_step`]）的显式状态。
///
/// 由调用方（`Drivetrain`）持有并按差速器分别保存；Open/FixedSplit 不读写它。
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct DifferentialState {
    /// 弹性-塑性耦合的等效扭转角（rad），对应耦合离合片的弹性变形。
    pub windup_rad: f32,
    /// 最近一次耦合扭矩（N·m，正 = 从 0 侧挪到 1 侧），诊断/迟滞用。
    pub coupling_torque_nm: f32,
    /// 是否处于静摩擦锁止（`|c| < limit − eps`）。
    pub locked: bool,
}

/// 差速器两个输出端在**上一步**的状态。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DiffInput {
    /// 输入轴扭矩（N·m），已含效率与旋转方向：正 = 驱动车辆前进。
    pub input_torque_nm: f32,
    /// 两个输出端的角速度（rad/s，沿前进方向为正）。
    /// 轮间差速器取左右轮速；中央差速器取前后轴的平均轮速。
    pub omega: [f32; 2],
}

/// 一次分配的全部结果。扭矩与转速分开给出，调用方按需要取用。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DiffOutput {
    /// 两个输出端各拿到的扭矩（N·m）。两者之和恒等于输入扭矩。
    pub output_torque_nm: [f32; 2],
    /// 限滑耦合扭矩（N·m）：从快的一侧挪到慢的一侧的量。开式恒为 0。
    pub coupling_torque_nm: f32,
    /// 差速器壳（输入轴）角速度（rad/s）：两侧角速度的平均。
    /// 发动机转速应当由它乘减速比得到，而不是由车身速度得到。
    pub input_omega: f32,
}

impl Differential {
    /// 纯运动学：输入轴（差速器壳）角速度，与扭矩耦合/状态无关。
    ///
    /// Open/LSD/Locked：两侧平均；FixedSplit：`b·ω0 + (1−b)·ω1`（功率守恒）。
    pub fn input_omega(self, omega: [f32; 2]) -> f32 {
        match self {
            Differential::FixedSplit { front_bias } => {
                let b = front_bias.clamp(0.0, 1.0);
                b * omega[0] + (1.0 - b) * omega[1]
            }
            _ => (omega[0] + omega[1]) * 0.5,
        }
    }

    /// 锁止率（0 = 开式）。只用于诊断/显示。
    pub fn lock_ratio(self) -> f32 {
        match self {
            Differential::Open | Differential::FixedSplit { .. } => 0.0,
            Differential::LimitedSlip { lock_ratio, .. } => lock_ratio.clamp(0.0, 1.0),
            Differential::Locked => LOCKED_LOCK_RATIO,
        }
    }

    /// 最大耦合扭矩（N·m）：`preload + lock_ratio·|input|`。
    pub fn coupling_limit_nm(self, input_torque_nm: f32) -> f32 {
        match self {
            Differential::Open | Differential::FixedSplit { .. } => 0.0,
            Differential::LimitedSlip { lock_ratio, preload_nm } => {
                preload_nm.max(0.0) + lock_ratio.clamp(0.0, 1.0) * input_torque_nm.abs()
            }
            Differential::Locked => {
                LOCKED_BREAKAWAY_NM + LOCKED_LOCK_RATIO * input_torque_nm.abs()
            }
        }
    }

    /// 把输入扭矩分给两个输出端（旧的无状态接口，保持向后兼容）。
    ///
    /// * 开式：`[T/2, T/2]`，耦合 0。
    /// * 限滑：先把 `T/2` 平均分给两侧，再把 `±coupling` 从快的一侧挪到慢的一侧，
    ///   `coupling = clamp(coupling_limit · sat((ω0−ω1)/ω∞), ±coupling_limit)`。
    ///   转速差为 0 时耦合为 0（纯平均）。
    /// * 锁止：`lock_ratio = 1`、大预载的近似耦合（比 LSD 更小的速差饱和尺度）。
    /// * 固定分配：`[T·b, T·(1−b)]`，耦合 0。
    pub fn split(self, input: &DiffInput) -> DiffOutput {
        let input_omega = self.input_omega(input.omega);
        match self {
            Differential::Open => DiffOutput {
                output_torque_nm: [input.input_torque_nm * 0.5; 2],
                coupling_torque_nm: 0.0,
                input_omega,
            },
            Differential::LimitedSlip { lock_ratio, preload_nm } => {
                let half = input.input_torque_nm * 0.5;
                let limit = preload_nm.max(0.0)
                    + lock_ratio.clamp(0.0, 1.0) * input.input_torque_nm.abs();
                // 符号：ω0 > ω1（0 侧更快）→ 把扭矩从 0 侧挪到 1 侧
                // ⇒ output[0] 减 coupling，output[1] 加 coupling。
                let diff = input.omega[0] - input.omega[1];
                // 归一化：差速超过 OMEGA_FULL_SCALE 时耦合饱和。
                let sat = (diff / OMEGA_FULL_SCALE).clamp(-1.0, 1.0);
                let coupling = limit * sat;
                DiffOutput {
                    output_torque_nm: [half - coupling, half + coupling],
                    coupling_torque_nm: coupling,
                    input_omega,
                }
            }
            Differential::Locked => {
                // 近似锁止：按 lock_ratio=1 的耦合极限 + 更小速差尺度给出有界耦合。
                let half = input.input_torque_nm * 0.5;
                let limit = self.coupling_limit_nm(input.input_torque_nm);
                let diff = input.omega[0] - input.omega[1];
                let sat = (diff / LOCKED_OMEGA_FULL_SCALE).clamp(-1.0, 1.0);
                let coupling = limit * sat;
                DiffOutput {
                    output_torque_nm: [half - coupling, half + coupling],
                    coupling_torque_nm: coupling,
                    input_omega,
                }
            }
            Differential::FixedSplit { front_bias } => {
                let b = front_bias.clamp(0.0, 1.0);
                DiffOutput {
                    output_torque_nm: [
                        input.input_torque_nm * b,
                        input.input_torque_nm * (1.0 - b),
                    ],
                    coupling_torque_nm: 0.0,
                    input_omega,
                }
            }
        }
    }

    /// 整车每子步用的有状态接口（弹性-塑性 / 静摩擦耦合）。
    ///
    /// `state` 由调用方（`Drivetrain`）持有；Open/FixedSplit 忽略并**不写** state。
    /// 对 LSD/Locked：
    ///
    /// * `limit = preload + lock_ratio·|T_in|`；
    /// * 相对速差 `dω = ω0 − ω1` 先给耦合离合片充/放弹性扭转角
    ///   `φ = clamp(φ + dω·dt, ±limit/K)`，耦合扭矩 `c = K·φ`；
    /// * 输出 `[T/2 − c, T/2 + c]`（ω0 > ω1 → c > 0 → 快侧少拿、慢侧多拿）；
    /// * `|c| < limit − eps` 记为静摩擦锁止（`state.locked`）。
    ///
    /// 与无状态 `split` 的关键差异：`dω = 0` 时 `φ` 保持不变，因此预载/已充能的
    /// 耦合扭矩可以在两侧等速时继续保持（正是“预载在 ω0 = ω1 也起作用”）。
    pub fn split_step(
        self,
        state: &mut DifferentialState,
        input: &DiffInput,
        dt: f32,
    ) -> DiffOutput {
        match self {
            Differential::Open => DiffOutput {
                output_torque_nm: [input.input_torque_nm * 0.5; 2],
                coupling_torque_nm: 0.0,
                input_omega: self.input_omega(input.omega),
            },
            Differential::FixedSplit { front_bias } => {
                let b = front_bias.clamp(0.0, 1.0);
                DiffOutput {
                    output_torque_nm: [
                        input.input_torque_nm * b,
                        input.input_torque_nm * (1.0 - b),
                    ],
                    coupling_torque_nm: 0.0,
                    input_omega: self.input_omega(input.omega),
                }
            }
            Differential::LimitedSlip { .. } | Differential::Locked => {
                let half = input.input_torque_nm * 0.5;
                let limit = self.coupling_limit_nm(input.input_torque_nm);
                let dw = input.omega[0] - input.omega[1];
                let phi_max = if limit > 0.0 {
                    limit / COUPLING_STIFFNESS_NM_PER_RAD
                } else {
                    0.0
                };
                let phi = (state.windup_rad + dw * dt.max(0.0)).clamp(-phi_max, phi_max);
                let coupling = (COUPLING_STIFFNESS_NM_PER_RAD * phi).clamp(-limit, limit);
                state.windup_rad = phi;
                state.coupling_torque_nm = coupling;
                state.locked = coupling.abs() < limit - LOCK_EPS_NM;
                DiffOutput {
                    output_torque_nm: [half - coupling, half + coupling],
                    coupling_torque_nm: coupling,
                    input_omega: self.input_omega(input.omega),
                }
            }
        }
    }
}

/// 耦合扭矩达到满值的转速差尺度（rad/s）。
///
/// 0.15 rad/s ≈ 两轮 15 cm 半径下 2.7 km/h 的速度差：差速器在明显打滑时
/// 基本立刻达到锁止上限，而不是线性地随速差增长。
const OMEGA_FULL_SCALE: f32 = 0.15;

/// 有状态弹性-塑性耦合的等效扭转刚度（N·m/rad）。
///
/// 先验量级 8000：1 kHz 子步、轮侧折算惯量 ~1 kg·m² 下数值稳定（无振荡），
/// 典型 LSD 在明显速差下约几毫秒达到饱和、小速差 ~0.1 s 量级收敛；
/// 后续由整车标定调整。
const COUPLING_STIFFNESS_NM_PER_RAD: f32 = 8000.0;

/// [`Differential::Locked`] 近似的锁止率（耦合上限 = breakaway + 1·|T_in|）。
const LOCKED_LOCK_RATIO: f32 = 1.0;

/// [`Differential::Locked`] 近似在零输入扭矩下仍能维持的最大内部耦合扭矩（N·m）。
const LOCKED_BREAKAWAY_NM: f32 = 1000.0;

/// [`Differential::Locked`] 无状态 `split` 的速差饱和尺度（rad/s），比 LSD 小得多。
const LOCKED_OMEGA_FULL_SCALE: f32 = 0.02;

/// 判定“静摩擦锁止”的余量（N·m）：`|c| < limit − eps` 才算完全锁上。
const LOCK_EPS_NM: f32 = 1e-3;

#[cfg(test)]
mod tests {
    use super::*;

    const T: f32 = 1200.0;

    #[test]
    fn open_splits_equally_regardless_of_speed() {
        let d = Differential::Open;
        for omega in [[10.0, 10.0], [10.0, 60.0], [-40.0, -41.0], [0.0, 300.0]] {
            let o = d.split(&DiffInput { input_torque_nm: T, omega });
            assert_eq!(o.output_torque_nm, [T * 0.5; 2]);
            assert!((o.output_torque_nm[0] + o.output_torque_nm[1] - T).abs() < 1e-3);
            assert_eq!(o.coupling_torque_nm, 0.0);
        }
    }

    #[test]
    fn input_omega_is_the_mean_of_both_ends() {
        let d = Differential::Open;
        let o = d.split(&DiffInput { input_torque_nm: T, omega: [10.0, 60.0] });
        assert_eq!(o.input_omega, 35.0);
        let o = d.split(&DiffInput { input_torque_nm: 0.0, omega: [-40.0, -42.0] });
        assert_eq!(o.input_omega, -41.0, "倒车时输入轴应随之反转");
    }

    #[test]
    fn zero_and_negative_inputs_pass_through() {
        let d = Differential::Open;
        let o = d.split(&DiffInput { input_torque_nm: 0.0, omega: [5.0, 5.0] });
        assert_eq!(o.output_torque_nm, [0.0; 2]);
        // 滑行时发动机制动给的是负扭矩：两侧同为负，不能被截成 0。
        let o = d.split(&DiffInput { input_torque_nm: -80.0, omega: [5.0, 5.0] });
        assert_eq!(o.output_torque_nm, [-40.0; 2]);
    }

    #[test]
    fn center_then_axle_chain_conserves_torque() {
        // 四驱：中央差速器 → 前后轴各一个轮间差速器。
        let o = Differential::Open.split(&DiffInput { input_torque_nm: T, omega: [20.0, 24.0] });
        let mut total = 0.0;
        for &axle_torque in &o.output_torque_nm {
            let a = Differential::Open.split(&DiffInput {
                input_torque_nm: axle_torque,
                omega: [20.0, 20.0],
            });
            assert_eq!(a.output_torque_nm, [T * 0.25; 2]);
            total += a.output_torque_nm[0] + a.output_torque_nm[1];
        }
        assert!((total - T).abs() < 1e-3, "链路不能凭空增减扭矩：{total}");
    }

    fn lsd(lock_ratio: f32, preload_nm: f32) -> Differential {
        Differential::LimitedSlip { lock_ratio, preload_nm }
    }

    #[test]
    fn lsd_matches_open_when_omega_equal() {
        let open = Differential::Open;
        let lsd = lsd(0.5, 50.0);
        for t in [0.0, 200.0, 1200.0, -300.0] {
            let input = DiffInput { input_torque_nm: t, omega: [30.0, 30.0] };
            let a = open.split(&input);
            let b = lsd.split(&input);
            assert!((a.output_torque_nm[0] - b.output_torque_nm[0]).abs() < 1e-4);
            assert!((a.output_torque_nm[1] - b.output_torque_nm[1]).abs() < 1e-4);
            assert_eq!(b.coupling_torque_nm, 0.0);
            assert_eq!(a.input_omega, b.input_omega);
        }
    }

    #[test]
    fn lsd_moves_torque_from_fast_to_slow_side_and_conserves_sum() {
        let d = lsd(0.4, 20.0);
        // 0 侧更快（ω0 > ω1）→ 0 侧少拿，1 侧多拿
        let o = d.split(&DiffInput { input_torque_nm: 1000.0, omega: [60.0, 20.0] });
        assert!(o.coupling_torque_nm > 0.0);
        assert!(o.output_torque_nm[0] < 500.0);
        assert!(o.output_torque_nm[1] > 500.0);
        assert!((o.output_torque_nm[0] + o.output_torque_nm[1] - 1000.0).abs() < 1e-3);
        // 镜像：1 侧更快 → 耦合反向，扭矩交换
        let o2 = d.split(&DiffInput { input_torque_nm: 1000.0, omega: [20.0, 60.0] });
        assert!((o2.coupling_torque_nm + o.coupling_torque_nm).abs() < 1e-4);
        assert!((o2.output_torque_nm[0] - o.output_torque_nm[1]).abs() < 1e-4);
        assert!((o2.output_torque_nm[1] - o.output_torque_nm[0]).abs() < 1e-4);
    }

    #[test]
    fn lsd_coupling_is_bounded_by_limit() {
        let d = lsd(0.3, 25.0);
        for t in [0.0, 500.0, 1500.0, -800.0] {
            for diff in [0.0, 0.01, 0.5, 5.0, 500.0] {
                let o = d.split(&DiffInput { input_torque_nm: t, omega: [diff, 0.0] });
                let limit = 25.0 + 0.3 * t.abs();
                assert!(
                    o.coupling_torque_nm.abs() <= limit + 1e-3,
                    "|{0}| > {1}",
                    o.coupling_torque_nm,
                    limit
                );
                assert!((o.output_torque_nm[0] + o.output_torque_nm[1] - t).abs() < 1e-3);
            }
        }
        // 大速差下饱和到上限
        let o = d.split(&DiffInput { input_torque_nm: 1000.0, omega: [5.0, -5.0] });
        assert!((o.coupling_torque_nm - (25.0 + 300.0)).abs() < 1e-3);
    }

    #[test]
    fn lsd_clamps_parameters_and_preload_holds_with_zero_torque() {
        let d = lsd(5.0, 40.0);
        let o = d.split(&DiffInput { input_torque_nm: 0.0, omega: [10.0, 0.0] });
        // 锁止率被 clamp 到 1，预载 40 N·m 在无输入扭矩时仍然存在
        assert!((o.coupling_torque_nm - 40.0).abs() < 1e-3);
        assert!((o.output_torque_nm[0] + 40.0).abs() < 1e-3);
        assert!((o.output_torque_nm[1] - 40.0).abs() < 1e-3);
        assert!((o.output_torque_nm[0] + o.output_torque_nm[1]).abs() < 1e-6);
    }

    #[test]
    fn lsd_zero_lock_and_zero_preload_equals_open() {
        let lsd = lsd(0.0, 0.0);
        for omega in [[10.0, 10.0], [10.0, 60.0], [-40.0, -41.0]] {
            let input = DiffInput { input_torque_nm: T, omega };
            let a = Differential::Open.split(&input);
            let b = lsd.split(&input);
            assert_eq!(a, b);
        }
    }

    #[test]
    fn input_omega_is_pure_kinematics_and_matches_split() {
        let omegas = [[10.0, 60.0], [-40.0, -42.0], [30.0, 30.0]];
        for omega in omegas {
            for d in [Differential::Open, lsd(0.4, 25.0), Differential::Locked] {
                let o = d.split(&DiffInput { input_torque_nm: T, omega });
                assert_eq!(d.input_omega(omega), o.input_omega);
                assert_eq!(d.input_omega(omega), (omega[0] + omega[1]) * 0.5);
            }
            let fixed = Differential::FixedSplit { front_bias: 0.4 };
            assert_eq!(fixed.input_omega(omega), 0.4 * omega[0] + 0.6 * omega[1]);
            let o = fixed.split(&DiffInput { input_torque_nm: T, omega });
            assert_eq!(fixed.input_omega(omega), o.input_omega);
        }
    }

    #[test]
    fn fixed_split_allocates_by_bias_and_conserves() {
        let fixed = Differential::FixedSplit { front_bias: 0.4 };
        for t in [0.0, 1000.0, -300.0] {
            let input = DiffInput { input_torque_nm: t, omega: [10.0, 20.0] };
            let o = fixed.split(&input);
            assert!((o.output_torque_nm[0] - t * 0.4).abs() < 1e-4);
            assert!((o.output_torque_nm[1] - t * 0.6).abs() < 1e-4);
            assert!((o.output_torque_nm[0] + o.output_torque_nm[1] - t).abs() < 1e-3);
            assert_eq!(o.coupling_torque_nm, 0.0);
            assert_eq!(fixed.lock_ratio(), 0.0);
            assert_eq!(fixed.coupling_limit_nm(t), 0.0);
            // 有状态接口对 FixedSplit 与纯 split 一致，且不写 state。
            let mut state = DifferentialState::default();
            let s = fixed.split_step(&mut state, &input, 0.001);
            assert_eq!(s, o);
            assert_eq!(state, DifferentialState::default());
        }
        // front_bias 被 clamp 到 0..1（0 → 全部给 1 侧，1 → 全部给 0 侧）。
        let zero = Differential::FixedSplit { front_bias: 0.0 };
        let o = zero.split(&DiffInput { input_torque_nm: 500.0, omega: [0.0, 0.0] });
        assert_eq!(o.output_torque_nm, [0.0, 500.0]);
    }

    #[test]
    fn locked_is_bounded_conserving_and_mirror_symmetric() {
        let d = Differential::Locked;
        assert_eq!(d.lock_ratio(), 1.0);
        for t in [0.0, 300.0, -800.0] {
            let limit = d.coupling_limit_nm(t);
            assert!((limit - (LOCKED_BREAKAWAY_NM + t.abs())).abs() < 1e-3);
            for omega in [[20.0, 20.0], [60.0, 20.0], [20.0, 60.0], [5.0, -5.0]] {
                let o = d.split(&DiffInput { input_torque_nm: t, omega });
                assert!(o.coupling_torque_nm.abs() <= limit + 1e-3);
                assert!((o.output_torque_nm[0] + o.output_torque_nm[1] - t).abs() < 1e-2);
                let mirror = d.split(&DiffInput {
                    input_torque_nm: t,
                    omega: [omega[1], omega[0]],
                });
                assert!((mirror.coupling_torque_nm + o.coupling_torque_nm).abs() < 1e-2);
                assert!((mirror.output_torque_nm[0] - o.output_torque_nm[1]).abs() < 1e-2);
                assert!((mirror.output_torque_nm[1] - o.output_torque_nm[0]).abs() < 1e-2);
            }
        }
    }

    #[test]
    fn locked_split_step_is_bounded_conserving_and_mirror_symmetric() {
        let d = Differential::Locked;
        for t in [400.0, -600.0] {
            let limit = d.coupling_limit_nm(t);
            let mut s0 = DifferentialState::default();
            let mut s1 = DifferentialState::default();
            for _ in 0..10 {
                let o = d.split_step(
                    &mut s0,
                    &DiffInput { input_torque_nm: t, omega: [60.0, 20.0] },
                    0.001,
                );
                let m = d.split_step(
                    &mut s1,
                    &DiffInput { input_torque_nm: t, omega: [20.0, 60.0] },
                    0.001,
                );
                assert!(o.coupling_torque_nm.abs() <= limit + 1e-3);
                assert!(m.coupling_torque_nm.abs() <= limit + 1e-3);
                assert!((o.output_torque_nm[0] + o.output_torque_nm[1] - t).abs() < 1e-2);
                assert!((m.coupling_torque_nm + o.coupling_torque_nm).abs() < 1e-2);
                assert!((m.output_torque_nm[0] - o.output_torque_nm[1]).abs() < 1e-2);
            }
            // 大速差下饱和到 lock_ratio=1 的极限。
            assert!((s0.coupling_torque_nm - limit).abs() < 1e-2);
            assert_eq!(s0.locked, false);
        }
    }

    #[test]
    fn split_step_preload_holds_when_omega_equal() {
        let d = lsd(0.4, 25.0);
        let t: f32 = 1000.0;
        let limit = 25.0 + 0.4 * t.abs();
        let mut state = DifferentialState::default();
        // 先让 0 侧更快，把 windup 充到饱和（limit/K）。
        for _ in 0..5 {
            let _ = d.split_step(
                &mut state,
                &DiffInput { input_torque_nm: t, omega: [60.0, 20.0] },
                0.001,
            );
        }
        assert!((state.coupling_torque_nm - limit).abs() < 1e-2);
        assert_eq!(state.locked, false);
        // 两轮等速：windup 不变，预载耦合继续保持，左右输出不再相等。
        let o = d.split_step(
            &mut state,
            &DiffInput { input_torque_nm: t, omega: [30.0, 30.0] },
            0.001,
        );
        assert!(o.coupling_torque_nm > 0.0);
        assert!((o.coupling_torque_nm - limit).abs() < 1e-2);
        assert_ne!(o.output_torque_nm[0], o.output_torque_nm[1]);
        assert!((o.output_torque_nm[0] + o.output_torque_nm[1] - t).abs() < 1e-2);
        assert!(o.coupling_torque_nm.abs() <= limit + 1e-3);
        assert_eq!(o.input_omega, 30.0);
    }

    #[test]
    fn split_step_zero_diff_zero_windup_is_fifty_fifty() {
        let d = lsd(0.4, 25.0);
        let mut state = DifferentialState::default();
        let t = 600.0;
        let o = d.split_step(
            &mut state,
            &DiffInput { input_torque_nm: t, omega: [10.0, 10.0] },
            0.001,
        );
        assert_eq!(o.output_torque_nm, [t * 0.5, t * 0.5]);
        assert_eq!(o.coupling_torque_nm, 0.0);
        assert_eq!(state.windup_rad, 0.0);
        assert_eq!(state.coupling_torque_nm, 0.0);
        // |c| = 0 < limit - eps：静摩擦带内视为锁止。
        assert!(state.locked);
    }

    #[test]
    fn split_step_mirror_symmetry() {
        let d = lsd(0.4, 25.0);
        let t = 900.0;
        let mut s0 = DifferentialState::default();
        let mut s1 = DifferentialState::default();
        for _ in 0..8 {
            let o = d.split_step(
                &mut s0,
                &DiffInput { input_torque_nm: t, omega: [60.0, 20.0] },
                0.001,
            );
            let m = d.split_step(
                &mut s1,
                &DiffInput { input_torque_nm: t, omega: [20.0, 60.0] },
                0.001,
            );
            assert!((m.coupling_torque_nm + o.coupling_torque_nm).abs() < 1e-2);
            assert!((m.output_torque_nm[0] - o.output_torque_nm[1]).abs() < 1e-2);
            assert!((m.output_torque_nm[1] - o.output_torque_nm[0]).abs() < 1e-2);
            assert_eq!(s0.windup_rad, -s1.windup_rad);
        }
    }

    #[test]
    fn split_step_zero_lock_zero_preload_equals_open() {
        let open = Differential::Open;
        let zero = lsd(0.0, 0.0);
        let mut state = DifferentialState::default();
        for omega in [[10.0, 10.0], [60.0, 10.0], [-40.0, -41.0]] {
            let input = DiffInput { input_torque_nm: T, omega };
            for _ in 0..3 {
                let a = open.split(&input);
                let b = zero.split_step(&mut state, &input, 0.001);
                assert_eq!(b.output_torque_nm, a.output_torque_nm);
                assert_eq!(b.coupling_torque_nm, 0.0);
                assert_eq!(b.input_omega, a.input_omega);
            }
            assert_eq!(state.coupling_torque_nm, 0.0);
        }
    }

    #[test]
    fn split_step_coupling_grows_with_limit_as_torque_rises() {
        let d = lsd(0.4, 20.0);
        let mut prev = -1.0f32;
        for t in [0.0, 300.0, 900.0, 1500.0] {
            let limit = d.coupling_limit_nm(t);
            let mut state = DifferentialState::default();
            for _ in 0..10 {
                let _ = d.split_step(
                    &mut state,
                    &DiffInput { input_torque_nm: t, omega: [100.0, 0.0] },
                    0.001,
                );
            }
            assert!((state.coupling_torque_nm - limit).abs() < 1e-2);
            assert!(state.coupling_torque_nm > prev);
            prev = state.coupling_torque_nm;
        }
        // |T| 对称：负输入扭矩的极限相同。
        assert_eq!(d.coupling_limit_nm(-900.0), d.coupling_limit_nm(900.0));
    }

    #[test]
    fn split_step_dt_zero_is_safe_and_keeps_state() {
        let d = lsd(0.4, 25.0);
        let mut state = DifferentialState::default();
        let _ = d.split_step(
            &mut state,
            &DiffInput { input_torque_nm: 1000.0, omega: [60.0, 20.0] },
            0.001,
        );
        let before = state;
        let o = d.split_step(
            &mut state,
            &DiffInput { input_torque_nm: 1000.0, omega: [60.0, 20.0] },
            0.0,
        );
        assert_eq!(state.windup_rad, before.windup_rad);
        assert_eq!(state.coupling_torque_nm, before.coupling_torque_nm);
        assert!(o.output_torque_nm[0].is_finite());
        assert!(o.output_torque_nm[1].is_finite());
        // 无状态路径对 dt=0 同样安全。
        for diff in [Differential::Open, Differential::Locked, Differential::FixedSplit { front_bias: 0.4 }] {
            let mut s = DifferentialState::default();
            let out = diff.split_step(
                &mut s,
                &DiffInput { input_torque_nm: T, omega: [1.0, 2.0] },
                0.0,
            );
            assert!(out.output_torque_nm[0].is_finite());
        }
    }

    #[test]
    fn open_ignores_state_and_is_safe_for_negative_dt() {
        let d = Differential::Open;
        let mut state = DifferentialState {
            windup_rad: 0.3,
            coupling_torque_nm: 7.0,
            locked: true,
        };
        let before = state;
        let o = d.split_step(
            &mut state,
            &DiffInput { input_torque_nm: T, omega: [10.0, 60.0] },
            -0.001,
        );
        assert_eq!(o.output_torque_nm, [T * 0.5; 2]);
        assert_eq!(o.coupling_torque_nm, 0.0);
        assert_eq!(state, before);
    }
}
