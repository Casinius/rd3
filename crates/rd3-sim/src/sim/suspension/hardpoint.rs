//! 纯几何硬点悬挂求解器（双叉臂 / 麦弗逊）。
//!
//! # 坐标与符号约定（右轮设计位）
//!
//! 所有 [`HardpointSpec`] 点都在**车身局部坐标系**中给出：
//! `+X` 向右（外侧）、`+Y` 向上、`+Z` 向前；原点在车辆中线上、**设计轮心高度**
//! 的轴心截面上。因此右轮设计轮心为 `(half_track, 0, axle_z)`（通常
//! `z = 0`），地面在 `y = wheel_center.y - tire_radius`。左轮由右轮几何关于
//! `x = 0` 镜像得到，保证左右严格对称一致。
//!
//! * 设计位轮轴默认沿 `+X`（即静态外倾/前束均为 0）；所有外倾/前束由硬点
//!   几何求解得到。`Linkage` 的 `camber` / `camber_gain` / `bump_steer` 是
//!   **Linearized 兼容字段**，硬点层不读取它们做姿态/静态高度计算。
//! * `q` 是**相对设计（静态）位置**的轮心跳动，向上为正（与 `Linkage::pose`
//!   一致）。求解器内部采样域是静态相对坐标 `[-droop, +bump]`；车辆状态
//!   `compression_m` 仍是**相对完全伸展/弹簧零位**的坐标，二者关系为
//!   `q_rel_static = compression_m - static_sag_m`。
//! * 外倾角 `camber_rad`：负值表示轮胎顶部向车内倾（标准负外倾）。
//! * 前束 `toe_rad`：绕 `+Y` 的带符号偏航，正值使车轮前进方向偏向车辆 `+X`
//!   （与 `VehicleState.wheels[].steer` 同号）；左右镜像后符号相反。
//! * 轮心偏移 `offset = (side*dx, wheel_y, dz)`，`dx` 为右轮向外位移，`dz` 为
//!   向前位移；`wheel_y` 是**实际解出的**轮心垂向位移（不是简单回显请求 `q`）。
//! * 半轮距变化 `half_track_delta = dx`（向外为正，左右同号）。
//! * 侧倾中心高度 `h_c`：地面以上高度。右轮接地点为 `(wheel_center.x,
//!   wheel_center.y - tire_radius)`，右轮前视瞬心（上下摆臂前视投影线交点，或
//!   麦弗逊下摆臂线与滑柱轴线交点）与接地点的连线交车辆中线 `x=0`，交点离地
//!   高度即 `h_c`。若几何退化（平行线/无交点）或交点超出合理范围返回 0，
//!   不产生 NaN。
//! * 侧视瞬心高度 `side_view_ic_height`（兼容旧名 `pitch_center_height`）：
//!   侧视图几何瞬心（上下连杆在 Y-Z 平面的投影线交点，麦弗逊把滑柱当作固定
//!   连杆）相对地面的高度；它是**侧视两线瞬心高度**，不是整车俯仰中心。
//!   正的侧视瞬心高度不单独决定抗俯冲/抗下蹲，还要看瞬心纵向位置；麦弗逊
//!   假设滑柱为固定连杆（忽略滑柱柔性/转向节变形）。若数据显式覆盖了
//!   `roll_center_m`，见 `HardpointSolver::new` 的 `roll_center_override`。
//!
//! # 求解方法
//!
//! 构造时在配置行程范围 `[-droop, +bump]`（相对静态）内采样固定 65 个点：
//! 每个 `q` 用 Newton 法解刚体姿态与摆臂转角约束（双叉臂：上下摆臂约束 +
//! 转向拉杆定长 + 轮心竖直位移；麦弗逊：下摆臂约束 + 滑柱轴线过顶座 +
//! 转向拉杆定长 + 轮心竖直位移）。采样结果存为固定大小表格，运行时查询只做
//! 查表线性插值，**零分配**且越界自动钳到有效表端点。运动比由减振器长度随
//! `q` 的导数得到（减振器下支点：双叉臂假定固定在下摆臂上并随其转动；
//! 麦弗逊假定随滑柱/转向节运动）。若某个采样点 Newton 失败，求解器记录
//! 失败计数、显式标记 `status() != Ok` 并把有效行程缩到连续成功区间，不会
//! 静默伪造采样点。运动比退化同样显式标记，不回退到猜测的 1.0。

use glam::{Quat, Vec2, Vec3};
use serde::{Deserialize, Serialize};

use super::geometry::WheelPose;

pub const HARDPOINT_SAMPLES: usize = 65;
const SAMPLE_HALF: usize = HARDPOINT_SAMPLES / 2;

/// 坐标合理上限（m）。超出视为配置错误，防止荒谬几何进入求解器。
const MAX_COORD_M: f32 = 5.0;
/// 几何退化阈值（长度/点到轴距离，m）。
const MIN_FEATURE_M: f32 = 1e-4;
/// 前视/侧视线平行的正弦阈值（约 0.057°）；小于此值视为无有限交点。
const PARALLEL_SIN_EPS: f32 = 1e-3;
/// 可接受瞬心坐标上限（m）。超出该范围视为病态几何并返回中性 0。
const MAX_IC_COORD_M: f32 = 25.0;
/// 侧倾中心高度合理区间（m）。
const MAX_ROLL_CENTER_HEIGHT_M: f32 = 3.0;
/// 侧视瞬心高度合理区间（m）。
const MAX_SIDE_VIEW_IC_HEIGHT_M: f32 = 5.0;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HardpointKind {
    DoubleWishbone,
    MacPherson,
}

/// 单轴硬点几何（右轮设计位，局部车身坐标，详见模块注释）。
/// 双叉臂使用 `upper_chassis_*` / `upper_ball_joint`；麦弗逊使用
/// `strut_top` / `strut_knuckle`（`upper_*` 字段被忽略）。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct HardpointSpec {
    pub kind: HardpointKind,
    /// 右轮设计轮心 `(half_track, 0, axle_z)`；地面在 `y - tire_radius`。
    pub wheel_center: Vec3,
    pub tire_radius: f32,
    pub lower_chassis_front: Vec3,
    pub lower_chassis_rear: Vec3,
    pub lower_ball_joint: Vec3,
    pub upper_chassis_front: Vec3,
    pub upper_chassis_rear: Vec3,
    pub upper_ball_joint: Vec3,
    pub tie_rod_inner: Vec3,
    pub tie_rod_outer: Vec3,
    pub strut_top: Vec3,
    pub strut_knuckle: Vec3,
    pub damper_chassis: Vec3,
    pub damper_lower: Vec3,
}

fn in_coord_range(p: Vec3) -> bool {
    p.is_finite()
        && p.x.abs() <= MAX_COORD_M
        && p.y.abs() <= MAX_COORD_M
        && p.z.abs() <= MAX_COORD_M
}

fn point_line_distance(p: Vec3, a: Vec3, b: Vec3) -> f32 {
    let ab = b - a;
    let len = ab.length();
    if !len.is_finite() || len < MIN_FEATURE_M {
        return 0.0;
    }
    ((p - a).cross(ab)).length() / len
}

impl HardpointSpec {
    /// 所有坐标/半径有限且在合理范围内，关键几何不退化（无零长度摆臂轴、
    /// 球头不在摆臂轴上、无零长度拉杆/减振器/滑柱）。
    pub fn is_valid(&self) -> bool {
        let base_points = [
            self.wheel_center,
            self.lower_chassis_front,
            self.lower_chassis_rear,
            self.lower_ball_joint,
            self.tie_rod_inner,
            self.tie_rod_outer,
            self.damper_chassis,
            self.damper_lower,
        ];
        if base_points.iter().any(|p| !in_coord_range(*p))
            || !self.tire_radius.is_finite()
            || !(0.05..=1.5).contains(&self.tire_radius)
            || self.wheel_center.x <= 0.05
        {
            return false;
        }
        if (self.lower_chassis_rear - self.lower_chassis_front).length() < MIN_FEATURE_M {
            return false;
        }
        if point_line_distance(
            self.lower_ball_joint,
            self.lower_chassis_front,
            self.lower_chassis_rear,
        ) < MIN_FEATURE_M
        {
            return false;
        }
        if (self.tie_rod_outer - self.tie_rod_inner).length() < MIN_FEATURE_M {
            return false;
        }
        if (self.damper_chassis - self.damper_lower).length() < MIN_FEATURE_M {
            return false;
        }
        match self.kind {
            HardpointKind::DoubleWishbone => {
                let upper_points = [
                    self.upper_chassis_front,
                    self.upper_chassis_rear,
                    self.upper_ball_joint,
                ];
                upper_points.iter().all(|p| in_coord_range(*p))
                    && (self.upper_chassis_rear - self.upper_chassis_front).length()
                        >= MIN_FEATURE_M
                    && point_line_distance(
                        self.upper_ball_joint,
                        self.upper_chassis_front,
                        self.upper_chassis_rear,
                    ) >= MIN_FEATURE_M
                    && (self.upper_ball_joint - self.lower_ball_joint).length() >= MIN_FEATURE_M
            }
            HardpointKind::MacPherson => {
                in_coord_range(self.strut_top)
                    && in_coord_range(self.strut_knuckle)
                    && (self.strut_top - self.strut_knuckle).length() >= MIN_FEATURE_M
                    && (self.strut_knuckle - self.lower_ball_joint).length() >= MIN_FEATURE_M
            }
        }
    }
}

/// 硬点求解器质量状态。`Ok` 表示全部采样点收敛且运动比有效；
/// `PartialSolve` 表示部分端点失败、有效行程已收缩；其余为不可用/退化。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HardpointStatus {
    Ok,
    InvalidSpec,
    StaticSolveFailed,
    InvalidRange,
    PartialSolve,
    InvalidMotionRatio,
}

impl HardpointStatus {
    pub fn is_ok(self) -> bool {
        self == HardpointStatus::Ok
    }

    pub fn is_degraded(self) -> bool {
        !self.is_ok()
    }
}

#[derive(Debug, Clone, Copy, Default)]
struct Sample {
    /// 表格采样坐标（相对静态的请求轮跳）。
    q: f32,
    /// 实际解出的轮心垂向位移（相对设计）。成功解时≈`q`，失败/钳制时是真实值。
    wheel_y: f32,
    camber: f32,
    toe: f32,
    dx: f32,
    dz: f32,
    spring_len: f32,
    /// 减振器压缩行程 / 轮跳（压缩为正）；退化时为 0 并标记状态。
    motion_ratio: f32,
}

#[derive(Debug, Clone, Copy)]
struct GridOutcome {
    q_min: f32,
    q_max: f32,
    lo_idx: usize,
    hi_idx: usize,
    static_solved: bool,
    failed_samples: u16,
}

#[derive(Debug, Clone)]
pub struct HardpointSolver {
    spec: HardpointSpec,
    samples: [Sample; HARDPOINT_SAMPLES],
    q_min: f32,
    q_max: f32,
    spring_len_static: f32,
    roll_center_height_m: f32,
    side_view_ic_height_m: f32,
    status: HardpointStatus,
    failed_samples: u16,
}

impl HardpointSolver {
    /// 构造求解器并预计算采样表。`q_min..q_max` 为**相对静态位置**的行程范围
    /// （通常 `-droop .. +bump`）。`roll_center_override`：若数据层显式覆盖了
    /// `roll_center_m`，该值优先于硬点推导的 `h_c`；`None` 时使用几何推导。
    ///
    /// 非法/退化输入不会构造虚假几何：返回带 `InvalidSpec` / `StaticSolveFailed`
    /// 状态的有限兜底对象（`status()` 可见），数据层会显式降级。合法输入但部分
    /// 采样点失败时，`PartialSolve` 标记并把有效行程缩到连续成功区间。
    pub fn new(
        spec: HardpointSpec,
        q_min: f32,
        q_max: f32,
        roll_center_override: Option<f32>,
    ) -> Self {
        let design_damper_len = (spec.damper_chassis - spec.damper_lower).length();
        let fallback_samples = {
            let mut samples = [Sample::default(); HARDPOINT_SAMPLES];
            for s in samples.iter_mut() {
                s.spring_len = if design_damper_len.is_finite() {
                    design_damper_len
                } else {
                    0.0
                };
            }
            samples
        };
        if !spec.is_valid() {
            return Self {
                spec,
                samples: fallback_samples,
                q_min: 0.0,
                q_max: 0.0,
                spring_len_static: if design_damper_len.is_finite() {
                    design_damper_len
                } else {
                    0.0
                },
                roll_center_height_m: 0.0,
                side_view_ic_height_m: 0.0,
                status: HardpointStatus::InvalidSpec,
                failed_samples: 0,
            };
        }

        let mut range_status = HardpointStatus::Ok;
        let mut lo = if q_min.is_finite() {
            q_min.clamp(-1.0, 0.0)
        } else {
            0.0
        };
        let mut hi = if q_max.is_finite() {
            q_max.clamp(0.0, 1.0)
        } else {
            0.0
        };
        let invalid_sign = !q_min.is_finite() || q_min > 0.0 || !q_max.is_finite() || q_max < 0.0;
        if q_min < -1.0 || q_max > 1.0 {
            range_status = HardpointStatus::InvalidRange;
        }
        if invalid_sign {
            range_status = HardpointStatus::InvalidRange;
            lo = -0.001;
            hi = 0.001;
        } else if hi - lo < 1e-4 {
            range_status = HardpointStatus::InvalidRange;
            lo = -0.001;
            hi = 0.001;
        }

        let (mut samples, outcome) = match spec.kind {
            HardpointKind::DoubleWishbone => build_grid::<8>(&spec, lo, hi, solve_dw_q, sample_dw),
            HardpointKind::MacPherson => build_grid::<7>(&spec, lo, hi, solve_mp_q, sample_mp),
        };

        if !outcome.static_solved {
            return Self {
                spec,
                samples: fallback_samples,
                q_min: 0.0,
                q_max: 0.0,
                spring_len_static: if design_damper_len.is_finite() {
                    design_damper_len
                } else {
                    0.0
                },
                roll_center_height_m: 0.0,
                side_view_ic_height_m: 0.0,
                status: HardpointStatus::StaticSolveFailed,
                failed_samples: outcome.failed_samples,
            };
        }

        let mr_ok = finalize_motion_ratios(&mut samples, outcome.lo_idx, outcome.hi_idx);
        let spring_len_static = samples[SAMPLE_HALF].spring_len;

        let status = if range_status != HardpointStatus::Ok {
            range_status
        } else if !mr_ok {
            HardpointStatus::InvalidMotionRatio
        } else if outcome.failed_samples > 0 {
            HardpointStatus::PartialSolve
        } else {
            HardpointStatus::Ok
        };

        let derived_rc = compute_roll_center(&spec);
        let roll_center = roll_center_override
            .filter(|v| v.is_finite())
            .unwrap_or(derived_rc);
        let side_view_ic = compute_side_view_ic_height(&spec);
        Self {
            spec,
            samples,
            q_min: outcome.q_min,
            q_max: outcome.q_max,
            spring_len_static,
            roll_center_height_m: if roll_center.is_finite() {
                roll_center
            } else {
                0.0
            },
            side_view_ic_height_m: if side_view_ic.is_finite() {
                side_view_ic
            } else {
                0.0
            },
            status,
            failed_samples: outcome.failed_samples,
        }
    }

    pub fn spec(&self) -> &HardpointSpec {
        &self.spec
    }

    /// 有效表格/物理行程（相对静态）。若求解器部分失败，已收缩到连续成功区间。
    pub fn travel_limits(&self) -> (f32, f32) {
        (self.q_min, self.q_max)
    }

    pub fn status(&self) -> HardpointStatus {
        self.status
    }

    pub fn failed_samples(&self) -> u16 {
        self.failed_samples
    }

    /// 可用于悬挂计算：静态点收敛且静态运动比有效。
    pub fn is_usable(&self) -> bool {
        matches!(
            self.status,
            HardpointStatus::Ok | HardpointStatus::PartialSolve | HardpointStatus::InvalidRange
        ) && self.samples[SAMPLE_HALF].motion_ratio.is_finite()
            && self.samples[SAMPLE_HALF].motion_ratio > 0.0
    }

    pub fn roll_center_height(&self) -> f32 {
        self.roll_center_height_m
    }

    /// 侧视两线瞬心高度（m，相对地面）。不是整车俯仰中心；兼容旧名
    /// [`Self::pitch_center_height`]。
    pub fn side_view_ic_height(&self) -> f32 {
        self.side_view_ic_height_m
    }

    /// 兼容旧名的别名；语义见 [`Self::side_view_ic_height`]。
    #[deprecated(
        note = "renamed to side_view_ic_height; this is a side-view IC, not a pitch center"
    )]
    pub fn pitch_center_height(&self) -> f32 {
        self.side_view_ic_height_m
    }

    /// 静态设计位外倾角（rad，负 = 顶部内倾）。
    pub fn static_camber(&self) -> f32 {
        self.samples[SAMPLE_HALF].camber
    }

    pub fn static_toe(&self) -> f32 {
        self.samples[SAMPLE_HALF].toe
    }

    /// 静态附近外倾增益（rad/m，正号对应压缩增加负外倾的旧约定）。
    pub fn camber_gain(&self, q: f32) -> f32 {
        let h = finite_diff_step(self.q_min, self.q_max, q);
        let plus = self.interpolate(q + h).camber;
        let minus = self.interpolate(q - h).camber;
        finite_or_zero(-(plus - minus) / (2.0 * h))
    }

    /// 静态附近前束增益（rad/m，正号与 `Linkage::bump_steer` 同约定）。
    pub fn toe_gain(&self, q: f32) -> f32 {
        let h = finite_diff_step(self.q_min, self.q_max, q);
        let plus = self.interpolate(q + h).toe;
        let minus = self.interpolate(q - h).toe;
        finite_or_zero(-(plus - minus) / (2.0 * h))
    }

    /// 减振器当前长度（m），用于验证运动比 = 长度导数。
    pub fn damper_length(&self, q: f32) -> f32 {
        self.interpolate(q).spring_len
    }

    /// 相对静态设计位的减振器压缩行程（m，压缩为正 = 长度变短）。
    pub fn damper_deflection(&self, q_rel_static: f32) -> f32 {
        finite_or_zero(self.spring_len_static - self.interpolate(q_rel_static).spring_len)
    }

    fn interpolate(&self, q: f32) -> Sample {
        let q = if q.is_finite() {
            q.clamp(self.q_min, self.q_max)
        } else {
            0.0
        };
        let s = &self.samples;
        if q <= s[0].q {
            return s[0];
        }
        if q >= s[HARDPOINT_SAMPLES - 1].q {
            return s[HARDPOINT_SAMPLES - 1];
        }
        // 线性扫描固定 65 点（无分配、确定性）。
        let mut i = 0;
        for k in 0..HARDPOINT_SAMPLES - 1 {
            if q >= s[k].q && q <= s[k + 1].q {
                i = k;
                break;
            }
        }
        let a = s[i];
        let b = s[i + 1];
        let span = b.q - a.q;
        let t = if span.abs() > 1e-9 {
            ((q - a.q) / span).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let lerp = |x: f32, y: f32| x + (y - x) * t;
        Sample {
            q,
            wheel_y: lerp(a.wheel_y, b.wheel_y),
            camber: lerp(a.camber, b.camber),
            toe: lerp(a.toe, b.toe),
            dx: lerp(a.dx, b.dx),
            dz: lerp(a.dz, b.dz),
            spring_len: lerp(a.spring_len, b.spring_len),
            motion_ratio: lerp(a.motion_ratio, b.motion_ratio),
        }
    }

    /// 轮跳 `q`（相对静态）处的轮姿。`offset.y` 是表格中**实际解出的**轮心
    /// 垂向位移；`opposite` 对独立硬点悬挂无影响，保留接口一致。
    pub fn pose(&self, side: f32, q: f32, _opposite: f32) -> WheelPose {
        let s = self.interpolate(q);
        let side = if side < 0.0 { -1.0 } else { 1.0 };
        WheelPose {
            offset: Vec3::new(side * s.dx, s.wheel_y, s.dz),
            tilt: -side * s.camber,
            toe: side * s.toe,
        }
    }

    /// 当前位置的减振器行程比（压缩/轮跳，正值）。无效运动比返回 0 且
    /// `status()` 会标记 `InvalidMotionRatio`，不再静默回退 1.0。
    pub fn motion_ratio(&self, q: f32) -> f32 {
        let mr = self.interpolate(q).motion_ratio;
        if mr.is_finite() && mr > 0.0 { mr } else { 0.0 }
    }
}

fn finite_or_zero(v: f32) -> f32 {
    if v.is_finite() { v } else { 0.0 }
}

fn finite_diff_step(q_min: f32, q_max: f32, _q: f32) -> f32 {
    let span = (q_max - q_min).abs();
    let h = (span * 0.05).clamp(1e-5, 1e-3);
    if h > 0.0 { h } else { 1e-5 }
}

// ---------------------------------------------------------------------------
// 求解器
// ---------------------------------------------------------------------------

fn quat_from_rotvec(r: Vec3) -> Quat {
    let len = r.length();
    if !len.is_finite() || len < 1e-9 {
        Quat::IDENTITY
    } else {
        Quat::from_axis_angle(r / len, len)
    }
}

fn arm_axis(front: Vec3, rear: Vec3) -> Vec3 {
    let d = rear - front;
    let len = d.length();
    if !len.is_finite() || len < 1e-6 {
        Vec3::Z
    } else {
        d / len
    }
}

fn rotate_about_axis(point: Vec3, pivot: Vec3, axis: Vec3, angle: f32) -> Vec3 {
    if !angle.is_finite() || angle.abs() < 1e-12 {
        return point;
    }
    pivot + Quat::from_axis_angle(axis, angle) * (point - pivot)
}

fn orth_basis(n: Vec3) -> (Vec3, Vec3) {
    let helper = if n.x.abs() < 0.9 { Vec3::X } else { Vec3::Y };
    let b1 = n.cross(helper).normalize_or_zero();
    if b1.length_squared() < 0.5 {
        let b2 = n.cross(Vec3::Z).normalize_or_zero();
        let b3 = n.cross(b2).normalize_or_zero();
        (b2, b3)
    } else {
        (b1, n.cross(b1).normalize_or_zero())
    }
}

fn solve_dw_q(spec: &HardpointSpec, q: f32, guess: [f32; 8]) -> Option<[f32; 8]> {
    let lower_axis = arm_axis(spec.lower_chassis_front, spec.lower_chassis_rear);
    let upper_axis = arm_axis(spec.upper_chassis_front, spec.upper_chassis_rear);
    let tie_ref = (spec.tie_rod_outer - spec.tie_rod_inner).length();
    let wheel_y0 = spec.wheel_center.y;
    let residual = |x: [f32; 8]| -> [f32; 8] {
        let t = Vec3::new(x[0], x[1], x[2]);
        let rot = quat_from_rotvec(Vec3::new(x[3], x[4], x[5]));
        let map = |p: Vec3| t + rot * p;
        let lower_pt = rotate_about_axis(
            spec.lower_ball_joint,
            spec.lower_chassis_front,
            lower_axis,
            x[6],
        );
        let upper_pt = rotate_about_axis(
            spec.upper_ball_joint,
            spec.upper_chassis_front,
            upper_axis,
            x[7],
        );
        let d_lower = lower_pt - map(spec.lower_ball_joint);
        let d_upper = upper_pt - map(spec.upper_ball_joint);
        let tie = map(spec.tie_rod_outer);
        let wheel = map(spec.wheel_center);
        [
            d_lower.x,
            d_lower.y,
            d_lower.z,
            d_upper.x,
            d_upper.y,
            d_upper.z,
            (tie - spec.tie_rod_inner).length() - tie_ref,
            wheel.y - (wheel_y0 + q),
        ]
    };
    newton_solve(guess, residual)
}

fn solve_mp_q(spec: &HardpointSpec, q: f32, guess: [f32; 7]) -> Option<[f32; 7]> {
    let lower_axis = arm_axis(spec.lower_chassis_front, spec.lower_chassis_rear);
    let strut_delta = spec.strut_top - spec.strut_knuckle;
    let strut_len = strut_delta.length();
    let e0 = if strut_len > 1e-6 {
        strut_delta / strut_len
    } else {
        Vec3::Y
    };
    let tie_ref = (spec.tie_rod_outer - spec.tie_rod_inner).length();
    let wheel_y0 = spec.wheel_center.y;
    let residual = |x: [f32; 7]| -> [f32; 7] {
        let t = Vec3::new(x[0], x[1], x[2]);
        let rot = quat_from_rotvec(Vec3::new(x[3], x[4], x[5]));
        let map = |p: Vec3| t + rot * p;
        let lower_pt = rotate_about_axis(
            spec.lower_ball_joint,
            spec.lower_chassis_front,
            lower_axis,
            x[6],
        );
        let d_lower = lower_pt - map(spec.lower_ball_joint);
        let e_new = rot * e0;
        let k_new = map(spec.strut_knuckle);
        let c = (spec.strut_top - k_new).cross(e_new);
        let (b1, b2) = orth_basis(e_new);
        let tie = map(spec.tie_rod_outer);
        let wheel = map(spec.wheel_center);
        [
            d_lower.x,
            d_lower.y,
            d_lower.z,
            c.dot(b1),
            c.dot(b2),
            (tie - spec.tie_rod_inner).length() - tie_ref,
            wheel.y - (wheel_y0 + q),
        ]
    };
    newton_solve(guess, residual)
}

fn newton_solve<const N: usize, F>(mut x: [f32; N], residual: F) -> Option<[f32; N]>
where
    F: Fn([f32; N]) -> [f32; N],
{
    const EPS: f32 = 1e-4;
    let norm = |r: &[f32; N]| -> f32 {
        let mut s = 0.0f32;
        for v in r.iter() {
            if !v.is_finite() {
                return f32::INFINITY;
            }
            s += *v * *v;
        }
        s.sqrt()
    };
    for _ in 0..40 {
        let base = residual(x);
        let err = norm(&base);
        if !err.is_finite() {
            return None;
        }
        if err < 1e-5 {
            return Some(x);
        }
        let mut jac = [[0.0f32; N]; N];
        for col in 0..N {
            let mut xp = x;
            xp[col] += EPS;
            let rp = residual(xp);
            if rp.iter().any(|v| !v.is_finite()) {
                return None;
            }
            for row in 0..N {
                jac[row][col] = (rp[row] - base[row]) / EPS;
            }
        }
        // solve J * dx = -r
        let mut rhs = [0.0f32; N];
        for i in 0..N {
            rhs[i] = -base[i];
        }
        let dx = linear_solve(jac, rhs)?;
        let mut improved = false;
        let mut alpha = 1.0f32;
        for _ in 0..10 {
            let mut xn = [0.0f32; N];
            let mut ok = true;
            for i in 0..N {
                xn[i] = x[i] + alpha * dx[i];
                if !xn[i].is_finite() {
                    ok = false;
                    break;
                }
            }
            if ok {
                let rn = residual(xn);
                if norm(&rn) < err {
                    x = xn;
                    improved = true;
                    break;
                }
            }
            alpha *= 0.5;
        }
        if !improved {
            return None;
        }
    }
    let base = residual(x);
    if norm(&base) < 1e-4 { Some(x) } else { None }
}

fn linear_solve<const N: usize>(mut a: [[f32; N]; N], mut b: [f32; N]) -> Option<[f32; N]> {
    for k in 0..N {
        let mut pivot = k;
        let mut best = a[k][k].abs();
        for r in k + 1..N {
            let v = a[r][k].abs();
            if v > best {
                best = v;
                pivot = r;
            }
        }
        if !best.is_finite() || best < 1e-8 {
            return None;
        }
        if pivot != k {
            a.swap(k, pivot);
            b.swap(k, pivot);
        }
        let p = a[k][k];
        for r in k + 1..N {
            let factor = a[r][k] / p;
            if factor.abs() < 1e-12 {
                continue;
            }
            for c in k..N {
                a[r][c] -= factor * a[k][c];
            }
            b[r] -= factor * b[k];
        }
    }
    let mut x = [0.0f32; N];
    for k in (0..N).rev() {
        let mut sum = b[k];
        for c in k + 1..N {
            sum -= a[k][c] * x[c];
        }
        let diag = a[k][k];
        if !diag.is_finite() || diag.abs() < 1e-12 {
            return None;
        }
        x[k] = sum / diag;
        if !x[k].is_finite() {
            return None;
        }
    }
    Some(x)
}

fn build_grid<const N: usize>(
    spec: &HardpointSpec,
    q_min: f32,
    q_max: f32,
    solve: fn(&HardpointSpec, f32, [f32; N]) -> Option<[f32; N]>,
    make: fn(&HardpointSpec, f32, [f32; N]) -> Sample,
) -> ([Sample; HARDPOINT_SAMPLES], GridOutcome) {
    let q_at = |i: usize| -> f32 {
        if i == SAMPLE_HALF {
            0.0
        } else if i < SAMPLE_HALF {
            q_min * (SAMPLE_HALF - i) as f32 / SAMPLE_HALF as f32
        } else {
            q_max * (i - SAMPLE_HALF) as f32 / SAMPLE_HALF as f32
        }
    };
    let design_len = (spec.damper_chassis - spec.damper_lower).length();
    let design_len = if design_len.is_finite() {
        design_len
    } else {
        0.0
    };
    let fallback_samples = {
        let mut out = [Sample::default(); HARDPOINT_SAMPLES];
        for (i, s) in out.iter_mut().enumerate() {
            s.q = q_at(i);
            s.spring_len = design_len;
        }
        out
    };
    let mut xs = [[0.0f32; N]; HARDPOINT_SAMPLES];
    let mut samples = [Sample::default(); HARDPOINT_SAMPLES];
    let zero = [0.0f32; N];

    // 静态设计点：约束本身在 x=0 处应精确满足；仍跑一次求解以防配置微小偏差。
    let Some(static_x) = solve(spec, 0.0, zero) else {
        return (
            fallback_samples,
            GridOutcome {
                q_min: 0.0,
                q_max: 0.0,
                lo_idx: SAMPLE_HALF,
                hi_idx: SAMPLE_HALF,
                static_solved: false,
                failed_samples: HARDPOINT_SAMPLES as u16,
            },
        );
    };
    xs[SAMPLE_HALF] = static_x;
    samples[SAMPLE_HALF] = make(spec, 0.0, static_x);
    samples[SAMPLE_HALF].q = 0.0;

    let mut failed = 0u16;
    let mut hi_idx = SAMPLE_HALF;
    let mut pos_open = true;
    let mut last_good = SAMPLE_HALF;
    // 正向行程（压缩），用前一点作初值保证连续。
    for i in SAMPLE_HALF + 1..HARDPOINT_SAMPLES {
        let q = q_at(i);
        let guess = xs[last_good];
        let sol = solve(spec, q, guess).or_else(|| solve(spec, q, zero));
        match sol {
            Some(sol) if pos_open => {
                xs[i] = sol;
                let mut s = make(spec, q, sol);
                s.q = q;
                samples[i] = s;
                hi_idx = i;
                last_good = i;
            }
            Some(sol) => {
                xs[i] = sol;
                let mut s = make(spec, q, sol);
                s.q = q;
                samples[i] = s;
            }
            None => {
                failed += 1;
                pos_open = false;
                xs[i] = xs[last_good];
                let mut s = samples[last_good];
                s.q = q;
                samples[i] = s;
            }
        }
    }
    let mut lo_idx = SAMPLE_HALF;
    let mut neg_open = true;
    last_good = SAMPLE_HALF;
    // 负向行程（回弹）。
    for i in (0..SAMPLE_HALF).rev() {
        let q = q_at(i);
        let guess = xs[last_good];
        let sol = solve(spec, q, guess).or_else(|| solve(spec, q, zero));
        match sol {
            Some(sol) if neg_open => {
                xs[i] = sol;
                let mut s = make(spec, q, sol);
                s.q = q;
                samples[i] = s;
                lo_idx = i;
                last_good = i;
            }
            Some(sol) => {
                xs[i] = sol;
                let mut s = make(spec, q, sol);
                s.q = q;
                samples[i] = s;
            }
            None => {
                failed += 1;
                neg_open = false;
                xs[i] = xs[last_good];
                let mut s = samples[last_good];
                s.q = q;
                samples[i] = s;
            }
        }
    }
    // 保证任何字段有限（不改变有效采样点语义）。
    for s in samples.iter_mut() {
        if !s.wheel_y.is_finite() {
            s.wheel_y = 0.0;
        }
        if !s.camber.is_finite() {
            s.camber = 0.0;
        }
        if !s.toe.is_finite() {
            s.toe = 0.0;
        }
        if !s.dx.is_finite() {
            s.dx = 0.0;
        }
        if !s.dz.is_finite() {
            s.dz = 0.0;
        }
        if !s.spring_len.is_finite() {
            s.spring_len = design_len;
        }
        s.motion_ratio = 0.0;
    }
    let outcome = GridOutcome {
        q_min: q_at(lo_idx),
        q_max: q_at(hi_idx),
        lo_idx,
        hi_idx,
        static_solved: true,
        failed_samples: failed,
    };
    (samples, outcome)
}

fn common_from_pose(rot: Quat, wheel: Vec3, wheel0: Vec3, q: f32, spring_len: f32) -> Sample {
    let axis = rot * Vec3::X;
    let camber = -axis.y.clamp(-1.0, 1.0).asin();
    let fwd = rot * Vec3::Z;
    let toe = if fwd.z.abs() + fwd.x.abs() > 1e-9 {
        fwd.x.atan2(fwd.z)
    } else {
        0.0
    };
    Sample {
        q,
        wheel_y: wheel.y - wheel0.y,
        camber,
        toe,
        dx: wheel.x - wheel0.x,
        dz: wheel.z - wheel0.z,
        spring_len,
        motion_ratio: 0.0,
    }
}

fn sample_dw(spec: &HardpointSpec, q: f32, x: [f32; 8]) -> Sample {
    let t = Vec3::new(x[0], x[1], x[2]);
    let rot = quat_from_rotvec(Vec3::new(x[3], x[4], x[5]));
    let wheel = t + rot * spec.wheel_center;
    let lower_axis = arm_axis(spec.lower_chassis_front, spec.lower_chassis_rear);
    let damper_pt = rotate_about_axis(
        spec.damper_lower,
        spec.lower_chassis_front,
        lower_axis,
        x[6],
    );
    let spring_len = (spec.damper_chassis - damper_pt).length();
    common_from_pose(rot, wheel, spec.wheel_center, q, spring_len)
}

fn sample_mp(spec: &HardpointSpec, q: f32, x: [f32; 7]) -> Sample {
    let t = Vec3::new(x[0], x[1], x[2]);
    let rot = quat_from_rotvec(Vec3::new(x[3], x[4], x[5]));
    let wheel = t + rot * spec.wheel_center;
    let damper_pt = t + rot * spec.damper_lower;
    let spring_len = (spec.damper_chassis - damper_pt).length();
    common_from_pose(rot, wheel, spec.wheel_center, q, spring_len)
}

/// 由相邻采样点的减振器长度差计算压缩运动比 `-d(len)/dq`。
/// 不再把退化值静默替换成 1.0：无效点置 0 并返回 false，由调用方标记
/// `InvalidMotionRatio`。
fn finalize_motion_ratios(
    samples: &mut [Sample; HARDPOINT_SAMPLES],
    lo_idx: usize,
    hi_idx: usize,
) -> bool {
    let lo_idx = lo_idx.min(SAMPLE_HALF);
    let hi_idx = hi_idx.max(SAMPLE_HALF);
    let mut all_valid = true;
    let mut mr = [0.0f32; HARDPOINT_SAMPLES];
    for i in 0..HARDPOINT_SAMPLES {
        if i < lo_idx || i > hi_idx {
            mr[i] = 0.0;
            continue;
        }
        let (dlen, dq) = if i == lo_idx {
            (
                samples[i + 1].spring_len - samples[i].spring_len,
                samples[i + 1].q - samples[i].q,
            )
        } else if i == hi_idx {
            (
                samples[i].spring_len - samples[i - 1].spring_len,
                samples[i].q - samples[i - 1].q,
            )
        } else {
            (
                samples[i + 1].spring_len - samples[i - 1].spring_len,
                samples[i + 1].q - samples[i - 1].q,
            )
        };
        let m = if dq.abs() > 1e-9 {
            -dlen / dq
        } else {
            f32::NAN
        };
        if m.is_finite() && m > 1e-3 && m <= 20.0 {
            mr[i] = m;
        } else {
            mr[i] = 0.0;
            all_valid = false;
        }
    }
    for (s, m) in samples.iter_mut().zip(mr.iter()) {
        s.motion_ratio = *m;
    }
    all_valid
}

// ---------------------------------------------------------------------------
// 侧倾中心 / 侧视瞬心（设计位几何）
// ---------------------------------------------------------------------------

fn normalized_dir(d: Vec2) -> Option<Vec2> {
    let len = d.length();
    if !len.is_finite() || len < 1e-6 {
        None
    } else {
        let n = d / len;
        if n.is_finite() { Some(n) } else { None }
    }
}

/// 两条无限直线的交点。方向先归一化，用夹角正弦阈值判断近平行；交点超出
/// 合理坐标范围拒绝。返回 None 时调用方给中性 0，不会产生 NaN 或荒谬值。
fn line_intersect(p1: Vec2, d1: Vec2, p2: Vec2, d2: Vec2) -> Option<Vec2> {
    let n1 = normalized_dir(d1)?;
    let n2 = normalized_dir(d2)?;
    let det = n1.x * n2.y - n1.y * n2.x;
    if !det.is_finite() || det.abs() < PARALLEL_SIN_EPS {
        return None;
    }
    let diff = p2 - p1;
    let t = (diff.x * n2.y - diff.y * n2.x) / det;
    let p = p1 + n1 * t;
    if p.is_finite() && p.x.abs() <= MAX_IC_COORD_M && p.y.abs() <= MAX_IC_COORD_M {
        Some(p)
    } else {
        None
    }
}

fn arm_front_line_xy(spec: &HardpointSpec, upper: bool) -> Option<(Vec2, Vec2)> {
    if upper {
        let axis = arm_axis(spec.upper_chassis_front, spec.upper_chassis_rear);
        let v = axis.cross(spec.upper_ball_joint - spec.upper_chassis_front);
        let dir = Vec2::new(-v.y, v.x);
        if dir.length() < 1e-6 {
            return None;
        }
        Some((
            Vec2::new(spec.upper_ball_joint.x, spec.upper_ball_joint.y),
            dir,
        ))
    } else {
        let axis = arm_axis(spec.lower_chassis_front, spec.lower_chassis_rear);
        let v = axis.cross(spec.lower_ball_joint - spec.lower_chassis_front);
        let dir = Vec2::new(-v.y, v.x);
        if dir.length() < 1e-6 {
            return None;
        }
        Some((
            Vec2::new(spec.lower_ball_joint.x, spec.lower_ball_joint.y),
            dir,
        ))
    }
}

fn upper_front_line_xy(spec: &HardpointSpec) -> Option<(Vec2, Vec2)> {
    match spec.kind {
        HardpointKind::DoubleWishbone => arm_front_line_xy(spec, true),
        HardpointKind::MacPherson => {
            let d = spec.strut_top - spec.strut_knuckle;
            let dir = Vec2::new(d.x, d.y);
            if dir.length() < 1e-6 {
                None
            } else {
                Some((Vec2::new(spec.strut_knuckle.x, spec.strut_knuckle.y), dir))
            }
        }
    }
}

fn compute_roll_center(spec: &HardpointSpec) -> f32 {
    if !spec.is_valid() {
        return 0.0;
    }
    let Some(lower) = arm_front_line_xy(spec, false) else {
        return 0.0;
    };
    let Some(upper) = upper_front_line_xy(spec) else {
        return 0.0;
    };
    let Some(ic) = line_intersect(lower.0, lower.1, upper.0, upper.1) else {
        return 0.0;
    };
    let ground_y = spec.wheel_center.y - spec.tire_radius;
    let contact = Vec2::new(spec.wheel_center.x, ground_y);
    let dx = ic.x - contact.x;
    if !dx.is_finite() || dx.abs() < 1e-6 {
        // 连线垂直，不与中线相交（或接地点就在中线上）→ 退化中性。
        return 0.0;
    }
    let t = (0.0 - contact.x) / dx;
    let y_center = contact.y + t * (ic.y - contact.y);
    let h = y_center - ground_y;
    if h.is_finite() && h.abs() <= MAX_ROLL_CENTER_HEIGHT_M {
        h
    } else {
        0.0
    }
}

fn arm_side_line(spec: &HardpointSpec, upper: bool) -> Option<(Vec2, Vec2)> {
    // 侧视坐标：(z, y)。
    if upper {
        let axis = arm_axis(spec.upper_chassis_front, spec.upper_chassis_rear);
        let v = axis.cross(spec.upper_ball_joint - spec.upper_chassis_front);
        let dir = Vec2::new(-v.y, v.z);
        if dir.length() < 1e-6 {
            return None;
        }
        Some((
            Vec2::new(spec.upper_ball_joint.z, spec.upper_ball_joint.y),
            dir,
        ))
    } else {
        let axis = arm_axis(spec.lower_chassis_front, spec.lower_chassis_rear);
        let v = axis.cross(spec.lower_ball_joint - spec.lower_chassis_front);
        let dir = Vec2::new(-v.y, v.z);
        if dir.length() < 1e-6 {
            return None;
        }
        Some((
            Vec2::new(spec.lower_ball_joint.z, spec.lower_ball_joint.y),
            dir,
        ))
    }
}

fn upper_side_line(spec: &HardpointSpec) -> Option<(Vec2, Vec2)> {
    match spec.kind {
        HardpointKind::DoubleWishbone => arm_side_line(spec, true),
        HardpointKind::MacPherson => {
            let d = spec.strut_top - spec.strut_knuckle;
            let dir = Vec2::new(d.z, d.y);
            if dir.length() < 1e-6 {
                None
            } else {
                Some((Vec2::new(spec.strut_knuckle.z, spec.strut_knuckle.y), dir))
            }
        }
    }
}

fn compute_side_view_ic_height(spec: &HardpointSpec) -> f32 {
    if !spec.is_valid() {
        return 0.0;
    }
    let Some(lower) = arm_side_line(spec, false) else {
        return 0.0;
    };
    let Some(upper) = upper_side_line(spec) else {
        return 0.0;
    };
    let Some(ic) = line_intersect(lower.0, lower.1, upper.0, upper.1) else {
        return 0.0;
    };
    let ground_y = spec.wheel_center.y - spec.tire_radius;
    let h = ic.y - ground_y;
    if h.is_finite() && h.abs() <= MAX_SIDE_VIEW_IC_HEIGHT_M {
        h
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// 简单对称双叉臂：摆臂轴沿 Z（前后轴套同 x/y），便于解析算前视瞬心。
    fn symmetric_double_wishbone() -> HardpointSpec {
        HardpointSpec {
            kind: HardpointKind::DoubleWishbone,
            wheel_center: Vec3::new(0.75, 0.0, 0.0),
            tire_radius: 0.32,
            lower_chassis_front: Vec3::new(0.30, -0.10, 0.15),
            lower_chassis_rear: Vec3::new(0.30, -0.10, -0.15),
            lower_ball_joint: Vec3::new(0.72, -0.12, 0.0),
            upper_chassis_front: Vec3::new(0.42, 0.32, 0.12),
            upper_chassis_rear: Vec3::new(0.42, 0.32, -0.12),
            upper_ball_joint: Vec3::new(0.66, 0.28, 0.0),
            tie_rod_inner: Vec3::new(0.52, 0.02, -0.12),
            tie_rod_outer: Vec3::new(0.70, 0.03, -0.10),
            strut_top: Vec3::ZERO,
            strut_knuckle: Vec3::ZERO,
            damper_chassis: Vec3::new(0.32, 0.40, 0.0),
            damper_lower: Vec3::new(0.52, -0.10, 0.0),
        }
    }

    fn macpherson_spec() -> HardpointSpec {
        HardpointSpec {
            kind: HardpointKind::MacPherson,
            wheel_center: Vec3::new(0.72, 0.0, 0.0),
            tire_radius: 0.31,
            lower_chassis_front: Vec3::new(0.28, -0.12, 0.14),
            lower_chassis_rear: Vec3::new(0.28, -0.12, -0.14),
            lower_ball_joint: Vec3::new(0.70, -0.12, 0.0),
            upper_chassis_front: Vec3::ZERO,
            upper_chassis_rear: Vec3::ZERO,
            upper_ball_joint: Vec3::ZERO,
            tie_rod_inner: Vec3::new(0.50, 0.0, -0.12),
            tie_rod_outer: Vec3::new(0.68, 0.02, -0.10),
            strut_top: Vec3::new(0.55, 0.62, 0.0),
            strut_knuckle: Vec3::new(0.68, -0.05, 0.0),
            damper_chassis: Vec3::new(0.55, 0.62, 0.0),
            damper_lower: Vec3::new(0.68, -0.05, 0.0),
        }
    }

    fn solver_dw() -> HardpointSolver {
        HardpointSolver::new(symmetric_double_wishbone(), -0.08, 0.08, None)
    }

    #[test]
    fn design_pose_matches_configured_geometry() {
        let spec = symmetric_double_wishbone();
        let s = solver_dw();
        assert_eq!(s.status(), HardpointStatus::Ok);
        assert_eq!(s.failed_samples(), 0);
        for side in [-1.0f32, 1.0f32] {
            let p = s.pose(side, 0.0, 0.0);
            assert_eq!(p.offset.x, 0.0);
            assert_eq!(p.offset.y, 0.0);
            assert_eq!(p.offset.z, 0.0);
            assert!(p.tilt.abs() < 1e-5);
            assert!(p.toe.abs() < 1e-5);
        }
        assert_eq!(s.static_camber(), 0.0);
        assert_eq!(s.static_toe(), 0.0);
        assert_eq!(spec.wheel_center, Vec3::new(0.75, 0.0, 0.0));
    }

    #[test]
    fn left_right_mirror_consistency() {
        // 使用非对称纵向硬点，避免只有全对称零值而看不出镜像关系。
        let mut spec = symmetric_double_wishbone();
        spec.lower_chassis_front.z = 0.21;
        spec.lower_chassis_rear.z = -0.09;
        spec.upper_chassis_front.z = 0.17;
        spec.upper_chassis_rear.z = -0.05;
        spec.lower_ball_joint.z = 0.03;
        spec.upper_ball_joint.z = -0.01;
        let s = HardpointSolver::new(spec, -0.08, 0.08, None);
        assert_eq!(s.status(), HardpointStatus::Ok);
        let mut nonzero = false;
        for q in [-0.06f32, -0.02, 0.0, 0.03, 0.07] {
            let l = s.pose(-1.0, q, 0.0);
            let r = s.pose(1.0, q, 0.0);
            assert!((l.offset.x + r.offset.x).abs() < 1e-6);
            assert!((l.offset.y - r.offset.y).abs() < 1e-6);
            assert!((l.offset.z - r.offset.z).abs() < 1e-6);
            assert!((l.tilt + r.tilt).abs() < 1e-6);
            assert!((l.toe + r.toe).abs() < 1e-6);
            if l.offset.x.abs() > 1e-5 || l.tilt.abs() > 1e-5 || l.toe.abs() > 1e-5 {
                nonzero = true;
            }
        }
        assert!(
            nonzero,
            "non-symmetric geometry should produce non-zero motion"
        );
    }

    #[test]
    fn camber_toe_and_wheel_path_are_continuous_and_finite() {
        let s = solver_dw();
        let mut prev = s.pose(1.0, -0.08, 0.0);
        let mut prev_q = -0.08f32;
        for step in 1..=80 {
            let q = -0.08 + 0.16 * step as f32 / 80.0;
            let p = s.pose(1.0, q, 0.0);
            assert!(p.offset.is_finite() && p.tilt.is_finite() && p.toe.is_finite());
            // 现在 offset.y 来自实际解出的轮心 y（约束使它与 q 很接近，但不是回显）。
            assert!(
                (p.offset.y - q).abs() < 1e-5,
                "solved wheel path y should match q"
            );
            assert!(p.tilt.abs() < 0.5 && p.toe.abs() < 0.5);
            let dq = q - prev_q;
            if dq > 0.0 {
                let camber_rate = (p.tilt - prev.tilt) / dq;
                assert!(camber_rate.is_finite());
                let dx_rate = (p.offset.x - prev.offset.x) / dq;
                assert!(dx_rate.is_finite(), "dx path derivative must be finite");
            }
            assert!(
                p.tilt <= prev.tilt + 1e-4,
                "DW camber should vary monotonically over travel: {} -> {}",
                prev.tilt,
                p.tilt
            );
            assert!(
                (p.tilt - prev.tilt).abs() < 0.01,
                "tilt jump {} -> {}",
                prev.tilt,
                p.tilt
            );
            assert!((p.toe - prev.toe).abs() < 0.01, "toe jump");
            assert!((p.offset.x - prev.offset.x).abs() < 0.01, "dx jump");
            assert!((p.offset.z - prev.offset.z).abs() < 0.01, "dz jump");
            prev = p;
            prev_q = q;
        }
        // 越界查询被钳制到有效表端点，不产生 NaN；offset.y 是端点实际值而非请求值。
        for q in [-10.0f32, 10.0, f32::NAN, f32::INFINITY] {
            let p = s.pose(1.0, q, 0.0);
            assert!(p.offset.is_finite() && p.tilt.is_finite() && p.toe.is_finite());
        }
        let (lo, hi) = s.travel_limits();
        assert_eq!(lo, -0.08);
        assert_eq!(hi, 0.08);
        let clamped_y = s.pose(1.0, 10.0, 0.0).offset.y;
        assert!((clamped_y - hi).abs() < 1e-4);
        assert_ne!(clamped_y, 10.0);
    }

    #[test]
    fn motion_ratio_matches_finite_difference_and_varies_with_geometry() {
        let s = solver_dw();
        let mut min_mr = f32::INFINITY;
        let mut max_mr = f32::NEG_INFINITY;
        let h = 1e-3;
        for q in [-0.06f32, -0.03, 0.0, 0.03, 0.06] {
            let mr = s.motion_ratio(q);
            assert!(mr.is_finite() && mr > 0.0, "mr={mr} at q={q}");
            let fd = -(s.damper_length(q + h) - s.damper_length(q - h)) / (2.0 * h);
            assert!(
                (mr - fd).abs() < 0.08 * mr.max(1.0),
                "motion ratio {mr} vs -d(damper_len)/dq {fd} at q={q}"
            );
            min_mr = min_mr.min(mr);
            max_mr = max_mr.max(mr);
        }
        assert!(
            (max_mr - min_mr) > 1e-3,
            "motion ratio must vary over travel, min={min_mr} max={max_mr}"
        );
        // 减振器压缩行程相对静态在 q=0 为 0，并随 q 单调增加。
        assert_eq!(s.damper_deflection(0.0), 0.0);
        assert!(s.damper_deflection(0.04) > 0.0 && s.damper_deflection(-0.04) < 0.0);
        assert_eq!(s.motion_ratio(f32::NAN), s.motion_ratio(0.0));
        assert!(s.motion_ratio(-10.0).is_finite());
        assert!(s.motion_ratio(10.0).is_finite());
        // camber/toe gain accessors finite and geometric.
        assert!(s.camber_gain(0.0).is_finite());
        assert!(s.toe_gain(0.0).is_finite());
    }

    #[test]
    fn instant_center_roll_center_matches_independent_analytic_construction() {
        let spec = symmetric_double_wishbone();
        // 独立解析构造（不调用实现的 line_intersect）：
        // 前视线分别过 lower/upper ball joint，方向为各自叉臂轴投影的法向。
        let l_p = Vec2::new(spec.lower_chassis_front.x, spec.lower_chassis_front.y);
        let l_b = Vec2::new(spec.lower_ball_joint.x, spec.lower_ball_joint.y);
        let u_p = Vec2::new(spec.upper_chassis_front.x, spec.upper_chassis_front.y);
        let u_b = Vec2::new(spec.upper_ball_joint.x, spec.upper_ball_joint.y);
        let d_l = l_b - l_p;
        let d_u = u_b - u_p;
        let det = d_l.x * d_u.y - d_l.y * d_u.x;
        let rhs = u_b - l_b;
        // l_b + t_l d_l = u_b + t_u d_u
        let t_l = (rhs.x * d_u.y - rhs.y * d_u.x) / det;
        let ic = l_b + d_l * t_l;
        let ground_y = spec.wheel_center.y - spec.tire_radius;
        let contact = Vec2::new(spec.wheel_center.x, ground_y);
        let t = (0.0 - contact.x) / (ic.x - contact.x);
        let h_expected = (contact.y + t * (ic.y - contact.y)) - ground_y;
        let s = solver_dw();
        assert!(s.roll_center_height().is_finite());
        assert!(
            (s.roll_center_height() - h_expected).abs() < 1e-4,
            "derived {} vs analytic {}",
            s.roll_center_height(),
            h_expected
        );
    }

    #[test]
    fn roll_center_and_ic_reject_near_parallel_and_extreme_geometry() {
        let mut spec = symmetric_double_wishbone();
        // 让上摆臂前视投影与下摆臂几乎平行（斜率差 ~1e-5）：交点应在无穷远，
        // 必须被近平行阈值拒绝，不能返回巨大有限 IC/h。
        let slope = (spec.lower_ball_joint.y - spec.lower_chassis_front.y)
            / (spec.lower_ball_joint.x - spec.lower_chassis_front.x);
        let dx = spec.upper_ball_joint.x - spec.upper_chassis_front.x;
        let y = spec.upper_ball_joint.y - slope * dx + 1e-5 * dx;
        spec.upper_chassis_front.y = y;
        spec.upper_chassis_rear.y = y;
        let s = HardpointSolver::new(spec, -0.05, 0.05, None);
        assert!(s.roll_center_height().is_finite());
        assert!(s.roll_center_height().abs() <= MAX_ROLL_CENTER_HEIGHT_M);
        assert!(s.side_view_ic_height().is_finite());
        // 近完全平行前视（改到精确平行）。
        let mut exact = symmetric_double_wishbone();
        let slope2 = (exact.lower_ball_joint.y - exact.lower_chassis_front.y)
            / (exact.lower_ball_joint.x - exact.lower_chassis_front.x);
        let dx2 = exact.upper_ball_joint.x - exact.upper_chassis_front.x;
        exact.upper_chassis_front.y = exact.upper_ball_joint.y - slope2 * dx2;
        exact.upper_chassis_rear.y = exact.upper_chassis_front.y;
        let s2 = HardpointSolver::new(exact, -0.05, 0.05, None);
        assert_eq!(s2.roll_center_height(), 0.0);

        // 侧视图近平行：摆臂轴沿 Z 时侧视线水平；给上臂轴加极小 y 倾角。
        let mut side = symmetric_double_wishbone();
        side.upper_chassis_front.y = 0.320001;
        side.upper_chassis_rear.y = 0.32;
        let s3 = HardpointSolver::new(side, -0.04, 0.04, None);
        assert!(s3.side_view_ic_height().is_finite());
        assert!(s3.side_view_ic_height().abs() <= MAX_SIDE_VIEW_IC_HEIGHT_M);

        // 极端/非有限几何：is_valid 拒绝，roll/IC 安全返回 0，不产生 NaN。
        let mut extreme = symmetric_double_wishbone();
        extreme.wheel_center.x = 1e6;
        assert!(!extreme.is_valid());
        let si = HardpointSolver::new(extreme, -0.05, 0.05, None);
        assert_eq!(si.status(), HardpointStatus::InvalidSpec);
        assert_eq!(si.roll_center_height(), 0.0);
        assert_eq!(si.side_view_ic_height(), 0.0);
        let pi = si.pose(1.0, 0.02, 0.0);
        assert!(pi.offset.is_finite());
        // 无效几何不把请求 q 回显成已解出的 offset.y。
        assert_eq!(pi.offset.y, 0.0);
        let mut nan_spec = symmetric_double_wishbone();
        nan_spec.lower_ball_joint.x = f32::NAN;
        assert!(!nan_spec.is_valid());
        let sn = HardpointSolver::new(nan_spec, -0.05, 0.05, None);
        assert_eq!(sn.status(), HardpointStatus::InvalidSpec);
        assert!(sn.roll_center_height().is_finite());
        assert!(sn.pose(-1.0, f32::NAN, 0.0).offset.is_finite());
    }

    #[test]
    fn explicit_roll_center_override_takes_precedence() {
        let spec = symmetric_double_wishbone();
        let derived = HardpointSolver::new(spec, -0.05, 0.05, None).roll_center_height();
        let overridden = HardpointSolver::new(spec, -0.05, 0.05, Some(0.123)).roll_center_height();
        assert_eq!(overridden, 0.123);
        assert_ne!(derived, 0.123);
        // 非有限 override 被忽略，回到几何推导。
        let ignored = HardpointSolver::new(spec, -0.05, 0.05, Some(f32::NAN)).roll_center_height();
        assert_eq!(ignored, derived);
    }

    #[test]
    fn side_view_ic_height_sign_and_meaning() {
        let s = solver_dw();
        // 摆臂轴严格沿 Z：侧视无有限瞬心 → 中性 0。
        assert_eq!(s.side_view_ic_height(), 0.0);
        #[allow(deprecated)]
        {
            assert_eq!(s.pitch_center_height(), 0.0);
        }

        let mut spec = symmetric_double_wishbone();
        spec.lower_chassis_front.y = -0.08;
        spec.lower_chassis_rear.y = -0.12;
        spec.upper_chassis_front.y = 0.36;
        spec.upper_chassis_rear.y = 0.30;
        let s2 = HardpointSolver::new(spec, -0.05, 0.05, None);
        assert!(s2.side_view_ic_height().is_finite());
        assert!(s2.side_view_ic_height().abs() > 1e-4);

        let mp = |lower_y: f32, tire_radius: f32| HardpointSpec {
            kind: HardpointKind::MacPherson,
            wheel_center: Vec3::new(0.72, 0.0, 0.0),
            tire_radius,
            lower_chassis_front: Vec3::new(0.28, lower_y, 0.14),
            lower_chassis_rear: Vec3::new(0.28, lower_y, -0.14),
            lower_ball_joint: Vec3::new(0.70, lower_y, 0.0),
            upper_chassis_front: Vec3::ZERO,
            upper_chassis_rear: Vec3::ZERO,
            upper_ball_joint: Vec3::ZERO,
            tie_rod_inner: Vec3::new(0.50, 0.0, -0.12),
            tie_rod_outer: Vec3::new(0.68, 0.02, -0.10),
            strut_top: Vec3::new(0.55, 0.62, 0.15),
            strut_knuckle: Vec3::new(0.68, -0.05, 0.0),
            damper_chassis: Vec3::new(0.55, 0.62, 0.15),
            damper_lower: Vec3::new(0.68, -0.05, 0.0),
        };
        let above = HardpointSolver::new(mp(-0.12, 0.31), -0.04, 0.04, None);
        let expected_above = -0.12 - (0.0 - 0.31);
        assert!(above.side_view_ic_height() > 0.0);
        assert!((above.side_view_ic_height() - expected_above).abs() < 1e-4);
        let below = HardpointSolver::new(mp(-0.35, 0.31), -0.04, 0.04, None);
        assert!(below.side_view_ic_height() < 0.0);
        assert!(below.side_view_ic_height().is_finite());
    }

    #[test]
    fn macpherson_basic_construction_works_in_bump_and_droop() {
        let spec = macpherson_spec();
        assert!(spec.is_valid());
        let s = HardpointSolver::new(spec, -0.07, 0.07, None);
        assert_eq!(s.status(), HardpointStatus::Ok);
        let p0 = s.pose(1.0, 0.0, 0.0);
        assert!(p0.offset.x.abs() < 1e-5 && p0.offset.y == 0.0 && p0.toe.abs() < 1e-5);
        assert!(p0.tilt.abs() < 1e-5);
        let mut prev = p0;
        let mut prev_q = -0.07f32;
        for step in 0..=80 {
            let q = -0.07 + 0.14 * step as f32 / 80.0;
            let p = s.pose(1.0, q, 0.0);
            assert!(p.offset.is_finite() && p.tilt.is_finite() && p.toe.is_finite());
            assert!((p.offset.y - q).abs() < 1e-3);
            if q > -0.07 {
                let dq = q - prev_q;
                assert!((p.tilt - prev.tilt).abs() / dq < 5.0, "camber jumps");
                assert!((p.toe - prev.toe).abs() / dq < 5.0, "toe jumps");
            }
            prev = p;
            prev_q = q;
        }
        // MP droop path produces negative damper deflection and positive MR.
        assert!(s.damper_deflection(-0.05) < 0.0);
        assert!(s.motion_ratio(-0.05) > 0.0);
        let l = s.pose(-1.0, 0.04, 0.0);
        let r = s.pose(1.0, 0.04, 0.0);
        assert!((l.offset.x + r.offset.x).abs() < 1e-6);
        assert!((l.tilt + r.tilt).abs() < 1e-6);
        assert!(s.motion_ratio(0.0).is_finite() && s.motion_ratio(0.0) > 0.0);
        assert!(s.roll_center_height().is_finite());
        assert!(s.side_view_ic_height().is_finite());
    }

    #[test]
    fn degenerate_specs_and_solver_failures_are_explicit() {
        // 减振器上下端点重合。
        let mut damper_bad = symmetric_double_wishbone();
        damper_bad.damper_lower = damper_bad.damper_chassis;
        assert!(!damper_bad.is_valid());
        let sd = HardpointSolver::new(damper_bad, -0.05, 0.05, None);
        assert_eq!(sd.status(), HardpointStatus::InvalidSpec);

        // 球头落在下摆臂轴上：约束 Jacobian 奇异。
        let mut arm_bad = symmetric_double_wishbone();
        arm_bad.lower_ball_joint = arm_bad.lower_chassis_front;
        assert!(!arm_bad.is_valid());

        // 上摆臂轴退化（前后点重合）。
        let mut upper_axis = symmetric_double_wishbone();
        upper_axis.upper_chassis_rear = upper_axis.upper_chassis_front;
        assert!(!upper_axis.is_valid());

        // 合法几何但请求极端行程：Newton 在端点失败，必须显式标记并收缩有效范围。
        let s = HardpointSolver::new(symmetric_double_wishbone(), -0.08, 0.95, None);
        assert!(
            !s.status().is_ok(),
            "extreme travel solve should be degraded, status={:?}",
            s.status()
        );
        assert!(s.failed_samples() > 0);
        let (lo, hi) = s.travel_limits();
        assert!(lo >= -0.08 && hi <= 0.95);
        assert!(
            hi < 0.95,
            "failed upper samples should shrink effective range"
        );
        let clamped = s.pose(1.0, 1.0, 0.0);
        assert!(clamped.offset.is_finite() && clamped.tilt.is_finite() && clamped.toe.is_finite());
        // 请求越界时 offset.y 是收缩后有效端点的实际解出值，不是请求值 1.0。
        assert!((clamped.offset.y - hi).abs() < 1e-3);
        assert_ne!(clamped.offset.y, 1.0);
        for q in [-1.0, 0.0, 1.0] {
            let p = s.pose(1.0, q, 0.0);
            assert!(p.offset.is_finite() && p.tilt.is_finite() && p.toe.is_finite());
        }
        // 无效区间也不会静默变成看似正常的大范围。
        let bad_range = HardpointSolver::new(symmetric_double_wishbone(), 0.02, 0.05, None);
        assert_eq!(bad_range.status(), HardpointStatus::InvalidRange);
    }
}
