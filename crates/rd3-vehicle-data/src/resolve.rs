//! 数据层解析入口：把资产/配置/车型先验解析成仿真层可直接消费的 [`VehicleSpec`]。

use std::sync::Arc;

use glam::{Quat, Vec3};
use rd3_sim::sim::suspension::{
    Axle, AxleKinematics, Geometry, HardpointSolver, Linkage, Stop, SuspensionTier, Valve,
    spring::{Leaf, Linear, Progressive, Spring, TorsionBar},
};
use rd3_sim::sim::tire::DiscPatch;
use rd3_sim::sim::{
    DEFAULT_TORQUE_SHAPE_SAMPLES, Differential, DriveLayout, EngineSpec, GRAVITY, Vehicle,
    VehicleSpec, synthesize_torque_shape,
};

use crate::assets::{CarData, WheelGeometry};
use crate::tire_profile::TireProfile;
use crate::tuning::{
    AxleTopology, CarClass, CarTuning, SPRUNG_FRACTION, SpringKind, front_fraction,
};

const SUSP_MOUNT_ABOVE_CG: f32 = 0.30;

pub(crate) fn downforce_ref_cap_ratio(class: CarClass) -> f32 {
    use CarClass::*;
    match class {
        Formula => 3.0,
        GT => 1.5,
        Touring => 0.10,
        Heavy => 0.05,
    }
}

/// 已解析的车辆规格（与仿真层 [`VehicleSpec`] 同类型）。
pub type ResolvedVehicleSpec = VehicleSpec;

fn spring_for_kind(kind: SpringKind, rate: f32, preload_n: f32) -> Arc<dyn Spring> {
    match kind {
        SpringKind::TorsionBar => Arc::new(TorsionBar {
            nm_per_rad: rate * 0.15 * 0.15,
            arm_m: 0.15,
        }),
        SpringKind::Linear => Arc::new(Linear { rate }),
        SpringKind::Progressive => Arc::new(Progressive {
            rate,
            quadratic: rate * 2.5,
        }),
        SpringKind::Leaf => Arc::new(Leaf {
            rate,
            friction_n: preload_n * 0.04,
        }),
    }
}

fn solve_spring_deflection(
    kind: SpringKind,
    rate: f32,
    preload_n: f32,
    wheel_target_n: f32,
    mr_static: f32,
) -> Option<f32> {
    if !(mr_static > 0.0) || !wheel_target_n.is_finite() || wheel_target_n <= 0.0 {
        return None;
    }
    let target = wheel_target_n / mr_static;
    let spring = spring_for_kind(kind, rate, preload_n);
    let force = |x: f32| spring.force_n(x, 0.0);
    if !force(0.0).is_finite() || force(0.0) >= target {
        return if force(0.0) == target {
            Some(0.0)
        } else {
            None
        };
    }
    let mut lo = 0.0f32;
    let mut hi = 1e-3f32;
    let mut found = false;
    for _ in 0..16 {
        let fh = force(hi);
        if !fh.is_finite() {
            return None;
        }
        if fh >= target {
            found = true;
            break;
        }
        hi *= 2.0;
        if hi > 4.0 {
            break;
        }
    }
    if !found {
        return None;
    }
    for _ in 0..60 {
        let mid = 0.5 * (lo + hi);
        if force(mid) < target {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let x = 0.5 * (lo + hi);
    (x.is_finite() && x > 0.0).then_some(x)
}

/// 以硬点实际运动学标定弹簧：静态轮端力 = `target_wheel_n`，且静态附近的
/// **轮端**力斜率（包含运动比随行程变化项）等于 tuning 的轮心刚度 `wheel_rate`。
fn calibrate_hardpoint_spring(
    kind: SpringKind,
    preload_n: f32,
    target_wheel_n: f32,
    wheel_rate: f32,
    mr_static: f32,
    solver: &HardpointSolver,
) -> Option<(Arc<dyn Spring>, f32, f32)> {
    if !(mr_static > 0.0) || !(wheel_rate > 0.0) || !wheel_rate.is_finite() {
        return None;
    }
    let mut rate = (wheel_rate / (mr_static * mr_static)).max(1.0);
    let (qlo, qhi) = solver.travel_limits();
    let span = (qhi - qlo).abs();
    let h = (span * 0.05).clamp(1e-5, 1e-3);
    let mut spring = spring_for_kind(kind, rate, preload_n);
    let mut x_static = 0.0f32;
    for _ in 0..40 {
        spring = spring_for_kind(kind, rate, preload_n);
        x_static = solve_spring_deflection(kind, rate, preload_n, target_wheel_n, mr_static)?;
        let force_at = |q: f32| -> f32 {
            let m = solver.motion_ratio(q);
            if !(m > 0.0) {
                return f32::NAN;
            }
            let def = solver.damper_deflection(q);
            m * spring.force_n(x_static + def, 0.0)
        };
        let fp = force_at(h);
        let fm = force_at(-h);
        if !fp.is_finite() || !fm.is_finite() {
            return None;
        }
        let wheel_rate_now = (fp - fm) / (2.0 * h);
        if !wheel_rate_now.is_finite() || wheel_rate_now <= 1e-3 {
            return None;
        }
        let new_rate = rate * (wheel_rate / wheel_rate_now);
        if !new_rate.is_finite() || new_rate <= 0.0 {
            return None;
        }
        let converged = (new_rate / rate - 1.0).abs() < 1e-4;
        rate = new_rate;
        if converged {
            spring = spring_for_kind(kind, rate, preload_n);
            x_static = solve_spring_deflection(kind, rate, preload_n, target_wheel_n, mr_static)?;
            break;
        }
    }
    Some((spring, x_static, rate))
}

/// 求从弹簧零位到静态平衡的轮跳（sag）：用硬点表积分/减振器长度差；当根
/// 超出表格/下止点（`sag > droop`）时用端点切向斜率线性外推（完全伸展零点
/// 位于下止点之外，物理不可达），并始终保证 `static_sag_m >= 0`。
fn solve_hardpoint_sag(solver: &HardpointSolver, x_static: f32, mr_static: f32) -> f32 {
    if !x_static.is_finite() || x_static <= 0.0 {
        return 0.0;
    }
    let (qlo, _) = solver.travel_limits();
    let s_max = (-qlo).max(0.0);
    let g = |s: f32| -> f32 {
        let d = solver.damper_deflection(-s);
        if d.is_finite() { -d } else { f32::NAN }
    };
    if s_max > 1e-7 {
        let gmax = g(s_max);
        if gmax.is_finite() && gmax >= x_static {
            let mut lo = 0.0f32;
            let mut hi = s_max;
            for _ in 0..60 {
                let mid = 0.5 * (lo + hi);
                if g(mid) < x_static {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            let s = 0.5 * (lo + hi);
            if s.is_finite() && s >= 0.0 {
                return s;
            }
        } else if gmax.is_finite() {
            let mr_edge = solver.motion_ratio(qlo);
            if mr_edge.is_finite() && mr_edge > 1e-4 {
                let s = s_max + (x_static - gmax) / mr_edge;
                if s.is_finite() && s >= 0.0 {
                    return s;
                }
            }
        }
    }
    let s = x_static / mr_static;
    if s.is_finite() && s >= 0.0 { s } else { 0.0 }
}

struct StopValves {
    spring: Arc<dyn Spring>,
    sag: f32,
    static_damper: f32,
    compression: Valve,
    rebound: Valve,
    bump: Stop,
    droop: Stop,
}

fn legacy_parts(
    a: &crate::tuning::AxleTuning,
    preload_n: f32,
    k: f32,
    tuning_mr: f32,
    c_wheel: f32,
    is_rigid: bool,
    bump_travel: f32,
    droop_travel: f32,
) -> StopValves {
    // 保留旧线性化标定：rate 用 tuning motion_ratio 换算，sag 用二分求解。
    let rate = k / (tuning_mr * tuning_mr);
    let spring = spring_for_kind(a.spring_kind, rate, preload_n);
    let sag = if is_rigid {
        0.0
    } else {
        let target = preload_n;
        let (mut lo, mut hi) = (0.0f32, 0.4f32);
        for _ in 0..24 {
            let mid = 0.5 * (lo + hi);
            let f = tuning_mr * spring.force_n(mid * tuning_mr, 0.0);
            if f < target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    };
    let stop_end = preload_n * 3.0;
    // 限位相对静态坐标存储；cushion 沿用旧标定的全坐标派生长度以保持
    // Linearized 数值完全一致（`droop` 的旧 `.max(0.02)` 只影响阈值 bug，
    // 这里修正阈值但保留旧 cushion 数值）。
    let old_bump_limit = bump_travel + sag;
    let old_droop_limit = (droop_travel - sag).max(0.02);
    let bump = Stop {
        limit_m: bump_travel,
        cushion_m: (old_bump_limit * 0.28).max(0.001),
        end_force_n: stop_end,
        damping: c_wheel,
    };
    let droop = Stop {
        limit_m: droop_travel,
        cushion_m: (old_droop_limit * 0.28).max(0.001),
        end_force_n: stop_end,
        damping: c_wheel,
    };
    StopValves {
        spring,
        sag,
        static_damper: sag * tuning_mr,
        compression: Valve {
            low: c_wheel * 1.125,
            high: c_wheel * 0.85,
            knee_mps: 0.20,
        },
        rebound: Valve {
            low: c_wheel * 1.375,
            high: c_wheel * 1.03,
            knee_mps: 0.25,
        },
        bump,
        droop,
    }
}

/// 由 [`CarTuning`] 构造单轴悬挂几何与弹性/阻尼元件。
///
/// 逐车/逐轴先验与覆盖已在 `tuning::derive_with_body` 合并；这里包含
/// Formula 第三弹簧、硬点 solver 构造、弹簧/阻尼/静态下沉标定等全部构造期
/// 求解，属于数据层解析。
fn derive_axle(t: &CarTuning, front: bool, camber: f32) -> Axle {
    // 静载荷配比必须与质心纵向位置一致：CG 在 cg_z_m 时，
    // 前轴静载 = m·g·(cg_z - rear_z)/(front_z - rear_z)。
    let bias = match (t.axle_front_z_m, t.axle_rear_z_m) {
        (Some(f), Some(r)) if f > r => ((t.cg_z_m - r) / (f - r)).clamp(0.2, 0.8),
        _ => front_fraction(t.axle_front_z_m.zip(t.axle_rear_z_m)),
    };
    let mass = t.mass_kg * 0.5 * if front { bias } else { 1.0 - bias };
    let unsprung_kg = mass * (1.0 - SPRUNG_FRACTION);
    let preload_n = mass * SPRUNG_FRACTION * GRAVITY;
    let a = if front { &t.front } else { &t.rear };
    let k = a.spring_n_per_m;
    let c_wheel = 2.0 * a.damper_critical_ratio * (mass * SPRUNG_FRACTION * k).sqrt();
    let bump = a.bump_travel_m;
    let droop = a.droop_travel_m;
    let tuning_mr = a.motion_ratio;
    let deflection = a.tire_deflection_m;
    // 拓扑、弹性元件等全部来自 `CarTuning`（`tuning::derive_with_body`
    // 已合并类别先验和 `vehicles.toml` 的逐车覆盖）。
    let kind = match a.topology {
        AxleTopology::MacPherson => Geometry::MacPherson,
        AxleTopology::DoubleWishbone => Geometry::DoubleWishbone,
        AxleTopology::MultiLink => Geometry::MultiLink,
        AxleTopology::SolidAxle => Geometry::SolidAxle,
        AxleTopology::TorsionBeam => Geometry::TorsionBeam,
        AxleTopology::Rigid => Geometry::Rigid,
    };
    let half_track = if front {
        t.half_track_front_m
    } else {
        t.half_track_rear_m
    };
    let wheel_radius = if front {
        t.wheel_radius_front_m
    } else {
        t.wheel_radius_rear_m
    };
    let linkage = Linkage {
        kind,
        half_track,
        camber: if matches!(kind, Geometry::SolidAxle | Geometry::Rigid) {
            0.0
        } else {
            // 静态外倾角：资产值是游戏占位值，钳到物理区间 ±3°。
            camber.clamp(-0.052, 0.017)
        },
        camber_gain: a.camber_gain_per_m,
        bump_steer: a.bump_steer_per_m,
    };

    let mut degraded_reason: Option<&'static str> = None;
    let mut solver: Option<HardpointSolver> = None;
    let mut tier = a.suspension_tier;

    if tier == SuspensionTier::Hardpoint {
        let mut reason: Option<&'static str> = None;
        match a.hardpoint {
            None => reason = Some("hardpoint tier missing geometry; fallback Linearized"),
            Some(spec) => {
                if !spec.is_valid() {
                    reason = Some("hardpoint spec invalid; fallback Linearized");
                } else {
                    match (a.topology, spec.kind) {
                        (
                            AxleTopology::DoubleWishbone,
                            rd3_sim::sim::suspension::HardpointKind::DoubleWishbone,
                        )
                        | (
                            AxleTopology::MacPherson,
                            rd3_sim::sim::suspension::HardpointKind::MacPherson,
                        ) => {}
                        _ => {
                            reason = Some("hardpoint topology/kind mismatch; fallback Linearized");
                        }
                    }
                }
                if reason.is_none()
                    && crate::tuning::validate_hardpoint_against_vehicle(
                        &spec,
                        Some(half_track),
                        Some(wheel_radius),
                    )
                    .is_err()
                {
                    reason = Some(
                        "hardpoint geometry inconsistent with half_track/tire radius; fallback Linearized",
                    );
                }
                if reason.is_none() {
                    let rc_override = if a.roll_center_explicit {
                        Some(a.roll_center_m)
                    } else {
                        None
                    };
                    let s = HardpointSolver::new(spec, -droop, bump, rc_override);
                    if !s.is_usable() {
                        reason.clone_from(&Some(
                            "hardpoint solver failed at design pose; fallback Linearized",
                        ));
                    } else {
                        if s.status().is_degraded() {
                            degraded_reason = Some("hardpoint solver degraded");
                        }
                        solver = Some(s);
                    }
                }
            }
        }
        if let Some(r) = reason {
            tier = SuspensionTier::Linearized;
            degraded_reason = Some(r);
            solver = None;
        }
    }

    let is_rigid_tier = tier == SuspensionTier::Rigid
        || (tier == SuspensionTier::Linearized && kind == Geometry::Rigid);
    let has_third = t.class == CarClass::Formula && !is_rigid_tier;

    let mut parts: Option<StopValves> = None;
    if tier == SuspensionTier::Hardpoint {
        if let Some(solver_ref) = solver.as_ref() {
            let mr_static = solver_ref.motion_ratio(0.0);
            let third_rate = if has_third { 0.4 * k } else { 0.0 };
            let mut sag_guess = if k > 0.0 { preload_n / k } else { 0.0 };
            let mut calibrated: Option<(Arc<dyn Spring>, f32, f32)> = None;
            for _ in 0..30 {
                let third_support = 0.5 * third_rate * sag_guess;
                let target = preload_n - third_support;
                if target <= 1e-3 {
                    calibrated = None;
                    break;
                }
                match calibrate_hardpoint_spring(
                    a.spring_kind,
                    preload_n,
                    target,
                    k,
                    mr_static,
                    solver_ref,
                ) {
                    Some((spr, x_static, rate)) => {
                        let new_sag = solve_hardpoint_sag(solver_ref, x_static, mr_static);
                        calibrated = Some((spr, x_static, rate));
                        if (new_sag - sag_guess).abs() < 1e-8 {
                            sag_guess = new_sag;
                            break;
                        }
                        sag_guess = new_sag;
                    }
                    None => {
                        calibrated = None;
                        break;
                    }
                }
            }
            if let Some((spr, x_static, _rate)) = calibrated {
                if sag_guess.is_finite() && sag_guess >= 0.0 && mr_static > 0.0 {
                    let mr2 = mr_static * mr_static;
                    let c_d = c_wheel / mr2;
                    let stop_end = preload_n * 3.0;
                    parts = Some(StopValves {
                        spring: spr,
                        sag: sag_guess,
                        static_damper: x_static,
                        compression: Valve {
                            low: c_d * 1.125,
                            high: c_d * 0.85,
                            knee_mps: mr_static * 0.20,
                        },
                        rebound: Valve {
                            low: c_d * 1.375,
                            high: c_d * 1.03,
                            knee_mps: mr_static * 0.25,
                        },
                        bump: Stop {
                            limit_m: bump,
                            cushion_m: (bump * 0.28).max(0.001),
                            end_force_n: stop_end,
                            damping: c_wheel,
                        },
                        droop: Stop {
                            limit_m: droop,
                            cushion_m: (droop * 0.28).max(0.001),
                            end_force_n: stop_end,
                            damping: c_wheel,
                        },
                    });
                }
            }
        }
    }
    if parts.is_none() {
        if tier == SuspensionTier::Hardpoint {
            tier = SuspensionTier::Linearized;
            degraded_reason = Some("hardpoint spring/sag calibration failed; fallback Linearized");
            solver = None;
        }
        let is_rigid = tier == SuspensionTier::Rigid
            || (tier == SuspensionTier::Linearized && kind == Geometry::Rigid);
        parts = Some(legacy_parts(
            a, preload_n, k, tuning_mr, c_wheel, is_rigid, bump, droop,
        ));
    }
    let p = parts.expect("parts always constructed");
    let kinematics = match tier {
        SuspensionTier::Linearized => {
            AxleKinematics::linearized(linkage, tuning_mr, a.roll_center_m, 0.0)
        }
        SuspensionTier::Rigid => AxleKinematics::rigid(linkage.camber),
        SuspensionTier::Hardpoint => {
            AxleKinematics::Hardpoint(solver.expect("hardpoint solver checked above"))
        }
    };
    let is_rigid = kinematics.is_rigid();
    let motion_ratio_field = if tier == SuspensionTier::Hardpoint {
        kinematics.motion_ratio(0.0)
    } else {
        tuning_mr
    };
    Axle {
        linkage,
        kinematics,
        spring: p.spring,
        third: if t.class == CarClass::Formula && !is_rigid {
            Some(Arc::new(Linear { rate: 0.4 * k }))
        } else {
            None
        },
        motion_ratio: motion_ratio_field,
        preload_n,
        static_sag_m: p.sag,
        static_damper_deflection_m: p.static_damper,
        compression: p.compression,
        rebound: p.rebound,
        bump: p.bump,
        droop: p.droop,
        unsprung_kg,
        tire_rate: mass * GRAVITY / deflection,
        tire_damping: 0.20 * (unsprung_kg * (mass * GRAVITY / deflection)).sqrt(),
        degraded_reason,
    }
}

/// 车辆规格装配所需的、与资产来源无关的显式输入。
///
/// 物理推导量（质量分配、轮胎静挠度反解、轮位、惯量、底盘盒、悬挂层等）全部由
/// [`CarTuning`] + 本结构算出；[`assemble_vehicle_spec`] 是唯一的装配实现。
/// 旧 RD3 解析器（[`resolve_vehicle_spec_and_profile`]）与中性资产包
/// （[`crate::pack`]）都走这里。
#[derive(Debug, Clone)]
pub struct SpecInputs {
    pub drive: DriveLayout,
    pub max_steer_rad: f32,
    pub front_camber_rad: f32,
    pub rear_camber_rad: f32,
    /// 内部反向速比列表（与 `VehicleSpec::gear_ratios` 同一语义）。
    pub gear_ratios: Vec<f32>,
    pub reverse_ratio_inverse: f32,
    pub auto_shift: bool,
    pub traction_control: bool,
    pub idle_rad_s: f32,
    pub redline_rad_s: f32,
    pub peak_torque_nm: f32,
    pub torque_shape: Vec<f32>,
    pub drag_area_m2: f32,
    pub downforce_front_n: f32,
    pub downforce_rear_n: f32,
    pub downforce_max_n: f32,
    pub ackermann_factor: f32,
    pub axle_differential: Differential,
    pub front_differential: Option<Differential>,
    pub center_differential: Option<Differential>,
    /// 车身包围盒 `(半宽, 长, 高)`（米）。`None` 时用轴距/轮距估算。
    pub body_dims_m: Option<(f32, f32, f32)>,
    pub profile: TireProfile,
    pub tire_shoulder_radius_front_m: f32,
    pub tire_shoulder_radius_rear_m: f32,
}

/// 从标准化的 [`CarTuning`] 与显式输入装配 [`VehicleSpec`]（并回传轮胎档案）。
pub fn assemble_vehicle_spec(t: &CarTuning, inputs: SpecInputs) -> (VehicleSpec, TireProfile) {
    let SpecInputs {
        auto_shift,
        drive,
        max_steer_rad,
        front_camber_rad,
        rear_camber_rad,
        gear_ratios,
        reverse_ratio_inverse,
        traction_control,
        idle_rad_s,
        redline_rad_s,
        peak_torque_nm,
        torque_shape,
        drag_area_m2,
        downforce_front_n,
        downforce_rear_n,
        downforce_max_n,
        ackermann_factor,
        axle_differential,
        front_differential,
        center_differential,
        body_dims_m,
        profile,
        tire_shoulder_radius_front_m,
        tire_shoulder_radius_rear_m,
    } = inputs;

    let mass_kg = t.mass_kg;
    let wheelbase_m = t.wheelbase_m;
    let half_track_front_m = t.half_track_front_m;
    let half_track_rear_m = t.half_track_rear_m;

    // 长方体近似：宽 = 整轮距（2×半轮距），长 = 轴距，高 = 2 × 质心高。
    let w = (2.0 * half_track_front_m).max(1.2);
    let l = wheelbase_m.max(1.8);
    let h = (t.cog_height_m * 1.8).max(0.4);
    let sprung_kg = mass_kg * SPRUNG_FRACTION;
    let inertia = Vec3::new(
        sprung_kg * (h * h + l * l),
        mass_kg * (w * w + l * l),
        sprung_kg * (w * w + h * h),
    ) / 12.0;

    // 支点在质心上方 `SUSP_MOUNT_ABOVE_CG`。这是设计选择，不是数据。
    let mount_height = SUSP_MOUNT_ABOVE_CG;
    let (front_z, rear_z) = match t.axle_front_z_m {
        Some(fz) => (fz, t.axle_rear_z_m.unwrap_or(-fz)),
        None => (wheelbase_m * 0.5, -wheelbase_m * 0.5),
    };
    let shoes = [
        Vec3::new(-half_track_front_m, mount_height, front_z),
        Vec3::new(half_track_front_m, mount_height, front_z),
        Vec3::new(-half_track_rear_m, mount_height, rear_z),
        Vec3::new(half_track_rear_m, mount_height, rear_z),
    ];

    let axles = [
        derive_axle(t, true, front_camber_rad),
        derive_axle(t, false, rear_camber_rad),
    ];
    let rest_of = |axle: &Axle, r: f32, width: f32| {
        // Match flat-ground load even when camber lifts the outside slices.
        let mut lo = 0.0;
        let mut hi = r + width * 0.5;
        let axis = Quat::from_rotation_z(axle.static_camber()) * Vec3::X;
        for _ in 0..24 {
            let height = 0.5 * (lo + hi);
            let mut patch = DiscPatch::new(Vec3::Y * height, axis, r, width);
            patch.ground(0.0, 0);
            let load = patch.hits().map(|h| h.depth).sum::<f32>() * axle.tire_rate
                / patch.sample_count() as f32;
            if load > axle.preload_n + axle.unsprung_kg * GRAVITY {
                lo = height;
            } else {
                hi = height;
            }
        }
        t.cog_height_m + mount_height - 0.5 * (lo + hi)
    };
    // `rest_of` 反解出来的是**满载**（静态平衡）时的长度；悬挂的"零行程"
    // 位置是**完全伸展**，两者差一个静态下沉量。
    let f =
        rest_of(&axles[0], t.wheel_radius_front_m, t.wheel_width_front_m) + axles[0].static_sag_m;
    let r = rest_of(&axles[1], t.wheel_radius_rear_m, t.wheel_width_rear_m) + axles[1].static_sag_m;
    let susp_rest_len = [f, f, r, r];

    let fallback_width = half_track_front_m.max(half_track_rear_m)
        + 0.5 * t.wheel_width_front_m.max(t.wheel_width_rear_m);
    let fallback_length = wheelbase_m + t.wheel_radius_front_m + t.wheel_radius_rear_m;
    let (half_width, length, height) = body_dims_m
        .filter(|&(w, l, h)| [w, l, h].iter().all(|v| v.is_finite() && *v > 0.05))
        .unwrap_or((
            fallback_width,
            fallback_length,
            (2.0 * t.cog_height_m).max(0.4),
        ));
    let chassis_half_extents = Vec3::new(half_width, height * 0.5, length * 0.5);
    let chassis_center_local = Vec3::new(
        0.0,
        t.body_origin_height_m + height * 0.5 - t.cog_height_m,
        0.0,
    );

    let roll_center_front = match &axles[0].kinematics {
        AxleKinematics::Linearized(_) => t.front.roll_center_m,
        _ => axles[0].kinematics.roll_center_height(),
    };
    let roll_center_rear = match &axles[1].kinematics {
        AxleKinematics::Linearized(_) => t.rear.roll_center_m,
        _ => axles[1].kinematics.roll_center_height(),
    };
    let bump_steer_per_m = match &axles[0].kinematics {
        AxleKinematics::Linearized(_) => t.front.bump_steer_per_m,
        other => other.toe_gain(0.0),
    };

    let spec = VehicleSpec {
        mass_kg,
        sprung_kg,
        wheelbase_m,
        half_track_front_m,
        half_track_rear_m,
        cg_height_m: t.cog_height_m,
        cg_z_m: t.cg_z_m,
        body_origin_height_m: t.body_origin_height_m,
        wheel_radius_front_m: t.wheel_radius_front_m,
        wheel_radius_rear_m: t.wheel_radius_rear_m,
        spring_front_n_per_m: t.front.spring_n_per_m,
        spring_rear_n_per_m: t.rear.spring_n_per_m,
        arb_front_n_per_m: t.front.arb_n_per_m,
        arb_rear_n_per_m: t.rear.arb_n_per_m,
        camber_front_rad: axles[0].static_camber(),
        camber_rear_rad: axles[1].static_camber(),
        axles,
        drag_area_m2,
        downforce_front_n,
        downforce_rear_n,
        downforce_max_n,
        max_steer_rad,
        ackermann_factor,
        drive,
        gear_ratios,
        auto_shift,
        traction_control,
        reverse_ratio_inverse,
        idle_rad_s,
        redline_rad_s,
        torque_shape,
        peak_torque_nm,
        wheel_positions: shoes,
        wheel_mount_height_m: mount_height,
        axle_differential,
        front_differential,
        center_differential,
        susp_rest_len,
        inertia,
        chassis_half_extents,
        chassis_center_local,
        damper_front: t.front.damper_critical_ratio,
        damper_rear: t.rear.damper_critical_ratio,
        roll_center_front,
        roll_center_rear,
        bump_steer_per_m,
        wheel_width_front_m: t.wheel_width_front_m,
        wheel_width_rear_m: t.wheel_width_rear_m,
        tire_shoulder_radius_front_m,
        tire_shoulder_radius_rear_m,
    };
    (spec, profile)
}

/// 带轮胎几何 + 车身半宽 + 轴位 z 的完整解析（同时返回解析后的轮胎档案）。
pub fn resolve_vehicle_spec_and_profile(
    car: &CarData,
    wheel: Option<WheelGeometry>,
    body_half_width_m: Option<f32>,
    axle_z: Option<(f32, f32)>,
    body_dims_m: Option<(f32, f32, f32)>,
) -> (VehicleSpec, TireProfile) {
    let m = car.active_mech();
    let t = crate::tuning::derive_with_body(car, wheel, body_half_width_m, axle_z, body_dims_m);
    let mass_kg = t.mass_kg;

    let drive = match m.drive_layout.as_deref().unwrap_or("Rear") {
        "Front" => DriveLayout::Front,
        "Four" | "All" | "AWD" => DriveLayout::All,
        _ => DriveLayout::Rear,
    };

    // 前轮锁角上限 30°（见原注释：资产锁角常偏大）。
    let max_steer_rad = m
        .steering_angle_sin
        .and_then(|s| {
            if (0.0..=1.0).contains(&s) {
                Some(s.asin())
            } else {
                None
            }
        })
        .unwrap_or(30f32.to_radians())
        .min(30f32.to_radians());

    // 车身尺寸兜底：估算 drag area 时用的 width/height 必须与装配时一致。
    let fallback_width = t.half_track_front_m.max(t.half_track_rear_m)
        + 0.5 * t.wheel_width_front_m.max(t.wheel_width_rear_m);
    let fallback_length = t.wheelbase_m + t.wheel_radius_front_m + t.wheel_radius_rear_m;
    let (half_width, _length, height) = body_dims_m
        .filter(|&(w, l, h)| [w, l, h].iter().all(|v| v.is_finite() && *v > 0.05))
        .unwrap_or((
            fallback_width,
            fallback_length,
            (2.0 * t.cog_height_m).max(0.4),
        ));

    let prototype = crate::assets::prototype_lookup(car.car_id.as_str());
    let gear_ratios = prototype
        .and_then(|p| p.gear_ratios.as_ref())
        .filter(|g| g.len() >= 2 && g.iter().all(|r| r.is_finite() && *r > 0.5 && *r < 30.0))
        .map(|g| g.iter().map(|r| 1.0 / r).collect::<Vec<_>>())
        .unwrap_or_else(|| {
            let g = m.gear_ratios();
            if g.is_empty() {
                vec![0.09, 0.13, 0.16, 0.19, 0.22]
            } else {
                g
            }
        });
    let reverse_ratio_inverse = prototype
        .and_then(|p| p.reverse_ratio)
        .map(f32::recip)
        .or_else(|| gear_ratios.first().copied())
        .unwrap_or(0.09);

    let drag_area_m2 = prototype
        .and_then(|p| p.drag_area_m2)
        .filter(|v| v.is_finite() && *v > 0.05)
        .unwrap_or_else(|| (0.30 * 0.85 * (2.0 * half_width) * height).clamp(0.30, 1.2));

    let (downforce_front_n, downforce_rear_n, downforce_max_n) = {
        let f = m.front_downforce_n.unwrap_or(0.0).max(0.0);
        let r = m.rear_downforce_n.unwrap_or(0.0).max(0.0);
        let cap = downforce_ref_cap_ratio(t.class) * mass_kg * GRAVITY;
        let total = f + r;
        let scale = if total > cap && total > 0.0 {
            cap / total
        } else {
            1.0
        };
        (f * scale, r * scale, cap)
    };

    let idle_rad_s = prototype
        .and_then(|p| p.idle_rpm)
        .filter(|v| *v > 100.0 && *v < 3000.0)
        .map(|rpm| rpm * std::f32::consts::TAU / 60.0)
        .unwrap_or_else(|| m.engine_idle_speed_rad_s.unwrap_or(100.0));
    let redline_rad_s = prototype
        .and_then(|p| p.redline_rpm)
        .filter(|v| *v > 1500.0 && *v < 12000.0)
        .map(|rpm| rpm * std::f32::consts::TAU / 60.0)
        .unwrap_or_else(|| m.engine_max_speed_rad_s.unwrap_or(700.0));
    let peak_torque_nm = prototype
        .and_then(|p| p.peak_torque_nm)
        .filter(|t| t.is_finite() && *t > 0.0)
        .or_else(|| m.engine_torque_nm.filter(|t| t.is_finite() && *t > 0.0))
        .unwrap_or(320.0);
    let torque_shape = prototype
        .and_then(|p| p.torque_shape.as_ref())
        .filter(|v| !v.is_empty())
        .cloned()
        .or_else(|| {
            car.curve
                .as_ref()
                .map(|c| c.normalized())
                .filter(|v| !v.is_empty())
        })
        .unwrap_or_else(|| {
            let spec = EngineSpec {
                cylinders: prototype.and_then(|p| p.engine_cylinders).unwrap_or(4),
                engine_type: prototype.and_then(|p| p.engine_type).unwrap_or_default(),
                displacement_l: prototype.and_then(|p| p.engine_displacement_l),
                idle_rpm: idle_rad_s * 60.0 / std::f32::consts::TAU,
                redline_rpm: redline_rad_s * 60.0 / std::f32::consts::TAU,
                peak_torque_rpm: prototype.and_then(|p| p.peak_torque_rpm),
                peak_torque_nm: Some(peak_torque_nm),
            };
            synthesize_torque_shape(&spec, DEFAULT_TORQUE_SHAPE_SAMPLES)
        });

    let traction_control = prototype.and_then(|p| p.traction_control).unwrap_or(false);

    let mut profile = crate::tire_profile::build_profile(
        car.car_id.as_str(),
        wheel.map(|w| (w.front.radius_m, w.front.width_m)),
    );
    if car.curve.is_some() {
        crate::assets::prototype::apply_tire(&mut profile, car.car_id.as_str());
    }

    let ackermann_factor = match t.class {
        CarClass::Formula => 0.85,
        CarClass::GT => 0.55,
        CarClass::Touring => 0.6,
        CarClass::Heavy => 0.5,
    };
    let axle_differential = prototype
        .and_then(|p| p.differential)
        .unwrap_or(match t.class {
            CarClass::Formula | CarClass::GT => Differential::LimitedSlip {
                lock_ratio: 0.4,
                preload_nm: 25.0,
            },
            CarClass::Touring | CarClass::Heavy => Differential::Open,
        });
    let (front_differential, center_differential) = if drive == DriveLayout::All {
        (
            prototype.and_then(|p| p.front_differential),
            Some(
                prototype
                    .and_then(|p| p.center_differential)
                    .unwrap_or(Differential::Open),
            ),
        )
    } else {
        (None, None)
    };

    let inputs = SpecInputs {
        drive,
        max_steer_rad,
        front_camber_rad: m.front_static_camber_rad.unwrap_or(0.0),
        rear_camber_rad: m.rear_static_camber_rad.unwrap_or(0.0),
        auto_shift: prototype.and_then(|p| p.auto_shift).unwrap_or(false),
        gear_ratios,
        reverse_ratio_inverse,
        traction_control,
        idle_rad_s,
        redline_rad_s,
        peak_torque_nm,
        torque_shape,
        drag_area_m2,
        downforce_front_n,
        downforce_rear_n,
        downforce_max_n,
        ackermann_factor,
        axle_differential,
        front_differential,
        center_differential,
        body_dims_m,
        profile,
        tire_shoulder_radius_front_m: 0.0,
        tire_shoulder_radius_rear_m: 0.0,
    };
    assemble_vehicle_spec(&t, inputs)
}

/// 带轮胎几何 + 车身半宽 + 轴位 z 的完整解析。
pub fn resolve_vehicle_spec(
    car: &CarData,
    wheel: Option<WheelGeometry>,
    body_half_width_m: Option<f32>,
    axle_z: Option<(f32, f32)>,
    body_dims_m: Option<(f32, f32, f32)>,
) -> VehicleSpec {
    resolve_vehicle_spec_and_profile(car, wheel, body_half_width_m, axle_z, body_dims_m).0
}

/// 等价于旧 `CarParams::from_car` 的便捷入口。
pub fn params_from_car(car: &CarData) -> VehicleSpec {
    resolve_vehicle_spec(car, None, None, None, None)
}

/// 等价于旧 `CarParams::from_car_with_wheel` 的便捷入口。
pub fn params_from_car_with_wheel(car: &CarData, wheel: Option<WheelGeometry>) -> VehicleSpec {
    resolve_vehicle_spec(car, wheel, None, None, None)
}

/// 等价于旧 `CarParams::from_car_full` 的兼容别名。
pub fn params_from_car_full(
    car: &CarData,
    wheel: Option<WheelGeometry>,
    body_half_width_m: Option<f32>,
    axle_z: Option<(f32, f32)>,
    body_dims_m: Option<(f32, f32, f32)>,
) -> VehicleSpec {
    resolve_vehicle_spec(car, wheel, body_half_width_m, axle_z, body_dims_m)
}

/// 用完整解析链构造车辆（旧 `Vehicle::with_wheel_and_body` / `with_wheel` / `new`）。
pub fn vehicle_from_car(
    car: &CarData,
    wheel: Option<WheelGeometry>,
    body_half_width_m: Option<f32>,
    axle_z: Option<(f32, f32)>,
    body_dims_m: Option<(f32, f32, f32)>,
) -> Vehicle {
    let (spec, profile) =
        resolve_vehicle_spec_and_profile(car, wheel, body_half_width_m, axle_z, body_dims_m);
    Vehicle::new(spec, profile)
}

/// 旧 `Vehicle::with_wheel_and_body` 调用名的兼容别名。
pub fn vehicle_with_wheel_and_body(
    car: &CarData,
    wheel: Option<WheelGeometry>,
    body_half_width_m: Option<f32>,
    axle_z: Option<(f32, f32)>,
    body_dims_m: Option<(f32, f32, f32)>,
) -> Vehicle {
    vehicle_from_car(car, wheel, body_half_width_m, axle_z, body_dims_m)
}

/// 仅用资产数据构造车辆。
pub fn vehicle(car: &CarData) -> Vehicle {
    vehicle_from_car(car, None, None, None, None)
}

/// 用 GLB 量到的轮子几何构造车辆。
pub fn vehicle_with_wheel(car: &CarData, wheel: Option<WheelGeometry>) -> Vehicle {
    vehicle_from_car(car, wheel, None, None, None)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::assets::{Mech, MechFile};

    fn synthetic_car(id: &str) -> CarData {
        CarData {
            car_id: id.to_string(),
            mech: MechFile {
                named: Mech {
                    mass_kg: Some(1200.0),
                    drive_layout: Some("Rear".into()),
                    ..Default::default()
                },
            },
            sim_mech: None,
            curve: None,
        }
    }

    #[test]
    fn missing_curve_falls_back_to_synthesized_torque_shape() {
        let car = synthetic_car("unit_test_no_curve_car");
        let p = params_from_car(&car);
        assert_eq!(p.torque_shape.len(), DEFAULT_TORQUE_SHAPE_SAMPLES);
        assert!(
            p.torque_shape
                .iter()
                .all(|v| v.is_finite() && *v >= 0.0 && *v <= 1.0)
        );
        let max = p.torque_shape.iter().copied().fold(0.0f32, f32::max);
        assert!((max - 1.0).abs() < 1e-5, "max={max}");
        assert!(p.peak_torque_nm > 0.0);
        assert!(!p.traction_control, "默认应关闭 TC");
        assert!(!p.auto_shift, "默认应手动换挡");
    }

    #[test]
    fn synthetic_test_car_matches_legacy_resolver_semantics() {
        use crate::tire_profile::{TireClass, build_profile};
        let car = synthetic_car("test");
        let p = params_from_car(&car);
        assert_eq!(p.half_track_front_m, 0.8);
        assert_eq!(p.wheel_radius_front_m, 0.34);
        assert_eq!(p.ackermann_factor, 0.55);
        assert_eq!(
            p.axle_differential,
            Differential::LimitedSlip {
                lock_ratio: 0.4,
                preload_nm: 25.0,
            }
        );
        let profile = build_profile("test", None);
        assert_eq!(profile.class, TireClass::SemiSlick);
        assert!((profile.radius_m - 0.386625).abs() < 1e-6);
        assert_eq!(profile.width_m, 0.245);
        assert_eq!(profile.aspect_ratio, 0.645);
        let v = vehicle(&car);
        assert_eq!(v.brush().profile, profile);
    }

    #[test]
    fn compat_params_wrappers_delegate_to_resolver() {
        let car = synthetic_car("test");
        let wheel = Some(WheelGeometry::uniform(0.33, 0.21));
        let from_wrapper = params_from_car_with_wheel(&car, wheel);
        let from_resolve = resolve_vehicle_spec(&car, wheel, None, None, None);
        assert_eq!(
            from_wrapper.wheel_radius_front_m,
            from_resolve.wheel_radius_front_m
        );
        assert_eq!(from_wrapper.ackermann_factor, from_resolve.ackermann_factor);
        let wheel2 = WheelGeometry::uniform(0.33, 0.21);
        assert_eq!(
            params_from_car_full(
                &car,
                Some(wheel2),
                Some(0.9),
                Some((1.2, -1.2)),
                Some((1.8, 4.0, 1.2))
            )
            .chassis_half_extents,
            resolve_vehicle_spec(
                &car,
                Some(wheel2),
                Some(0.9),
                Some((1.2, -1.2)),
                Some((1.8, 4.0, 1.2))
            )
            .chassis_half_extents,
        );
    }

    #[test]
    fn explicit_config_torque_shape_wins_without_asset_curve() {
        // `doff` 在 vehicles.toml 里有显式 torque_shape 与 peak_torque_nm。
        let car = synthetic_car("doff");
        let p = params_from_car(&car);
        let cfg = crate::vehicle_config::lookup("doff").expect("doff config");
        assert_eq!(
            Some(&p.torque_shape),
            cfg.torque_shape.as_ref(),
            "显式配置的 torque_shape 应优先于合成回退"
        );
        assert_eq!(Some(p.peak_torque_nm), cfg.peak_torque_nm);
    }

    fn dw_hardpoint_spec() -> rd3_sim::sim::suspension::HardpointSpec {
        use rd3_sim::sim::suspension::{HardpointKind, HardpointSpec};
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

    #[test]
    fn derive_axle_selects_kinematics_tier_and_keeps_linearized_parity() {
        use crate::tuning::AxleTopology;
        use rd3_sim::sim::suspension::SuspensionTier;
        let car = synthetic_car("unit_test_tiers");
        let mut t = crate::tuning::derive(&car, None);
        t.front.droop_travel_m = 0.06;
        t.front.bump_travel_m = 0.08;

        // 默认 Linearized：运动比/姿态保持原有数值。
        let linear = derive_axle(&t, true, 0.0);
        assert_eq!(linear.tier(), SuspensionTier::Linearized);
        assert_eq!(linear.kinematics.tier(), SuspensionTier::Linearized);
        assert_eq!(linear.motion_ratio, t.front.motion_ratio);
        assert_eq!(linear.kinematics.motion_ratio(0.03), t.front.motion_ratio);
        let lp = linear.kinematics.pose(1.0, 0.03, 0.0);
        assert_eq!(lp.offset, linear.linkage.pose(1.0, 0.03, 0.0).offset);
        assert_eq!(lp.tilt, linear.linkage.pose(1.0, 0.03, 0.0).tilt);
        assert_eq!(lp.toe, linear.linkage.pose(1.0, 0.03, 0.0).toe);

        // Hardpoint：使用显式几何求解器；几何/轮距/轮半径与解析结果一致。
        t.front.topology = AxleTopology::DoubleWishbone;
        t.half_track_front_m = 0.75;
        t.wheel_radius_front_m = 0.32;
        t.front.suspension_tier = SuspensionTier::Hardpoint;
        t.front.hardpoint = Some(dw_hardpoint_spec());
        let hp = derive_axle(&t, true, 0.0);
        assert_eq!(hp.tier(), SuspensionTier::Hardpoint);
        assert_eq!(hp.kinematics.tier(), SuspensionTier::Hardpoint);
        assert_eq!(hp.degraded_reason, None);
        let p = hp.kinematics.pose(1.0, 0.0, 0.0);
        assert!(p.offset.x.abs() < 1e-4 && p.offset.z.abs() < 1e-4);
        assert!(p.tilt.abs() < 1e-4 && p.toe.abs() < 1e-4);
        assert!(hp.kinematics.motion_ratio(0.0).is_finite());
        assert!(hp.kinematics.motion_ratio(0.0) > 0.0);
        assert!(hp.kinematics.roll_center_height().is_finite());
        assert!(hp.kinematics.side_view_ic_height().is_finite());
        assert!(hp.kinematics.camber_gain(0.0).is_finite());
        assert!(hp.kinematics.toe_gain(0.0).is_finite());
        // 硬点静态 camber/toe 由几何决定（设计位≈0），不读 legacy linkage.camber。
        let hp_cam = derive_axle(&t, true, -0.05);
        assert!(hp_cam.static_camber().abs() < 1e-5);
        assert!((hp_cam.linkage.camber + 0.05).abs() < 1e-5);
        assert!(hp_cam.kinematics.static_toe().abs() < 1e-5);
        let lim = hp.limits();
        assert!(lim.0 < hp.static_sag_m && lim.1 > hp.static_sag_m);
        assert!((lim.1 - lim.0 - 0.14).abs() < 1e-5);

        // 显式 roll_center 覆盖：仅显式标志才压过几何推导。
        t.front.roll_center_m = 0.12;
        t.front.roll_center_explicit = false;
        let derived_rc = derive_axle(&t, true, 0.0).kinematics.roll_center_height();
        t.front.roll_center_explicit = true;
        let overridden = derive_axle(&t, true, 0.0).kinematics.roll_center_height();
        assert_eq!(overridden, 0.12);
        assert!((derived_rc - 0.12).abs() > 1e-4);

        // Rigid：无行程/无弹簧力/运动比严格 0（不回退兼容字段）。
        t.front.suspension_tier = SuspensionTier::Rigid;
        let rigid = derive_axle(&t, true, 0.0);
        assert_eq!(rigid.tier(), SuspensionTier::Rigid);
        assert!(rigid.kinematics.is_rigid());
        assert_eq!(rigid.static_sag_m, 0.0);
        assert_eq!(rigid.static_damper_deflection_m, 0.0);
        assert_eq!(rigid.limits(), (0.0, 0.0));
        assert_eq!(rigid.motion_ratio_at(0.03), 0.0);
        assert_eq!(rigid.forces([0.05, -0.04], [0.2, -0.1], 5000.0), [0.0; 2]);
        assert_eq!(rigid.kinematics.roll_center_height(), 0.0);
        // Geometry::Rigid + Linearized 保留旧 B 层侧倾中心字段（兼容语义）。
        t.front.suspension_tier = SuspensionTier::Linearized;
        t.front.topology = AxleTopology::Rigid;
        let legacy_rigid = derive_axle(&t, true, 0.0);
        assert_eq!(
            legacy_rigid.kinematics.roll_center_height(),
            t.front.roll_center_m
        );
        assert!(legacy_rigid.kinematics.is_rigid());
        let a = rigid.kinematics.pose(1.0, 0.05, 0.0);
        let b = rigid.kinematics.pose(1.0, -0.05, 0.0);
        assert_eq!(a.offset, Vec3::ZERO);
        assert_eq!(b.offset, Vec3::ZERO);
        assert_eq!(a.tilt, b.tilt);
    }

    #[test]
    fn hardpoint_static_equilibrium_and_wheel_rate_match_tuning() {
        use crate::tuning::{AxleTopology, SpringKind};
        use rd3_sim::sim::suspension::SuspensionTier;
        let car = synthetic_car("unit_test_hp_rate");
        let mut t = crate::tuning::derive(&car, None);
        t.front.topology = AxleTopology::DoubleWishbone;
        t.half_track_front_m = 0.75;
        t.wheel_radius_front_m = 0.32;
        t.front.spring_kind = SpringKind::Linear;
        t.front.suspension_tier = SuspensionTier::Hardpoint;
        t.front.hardpoint = Some(dw_hardpoint_spec());
        t.front.droop_travel_m = 0.06;
        t.front.bump_travel_m = 0.08;
        let hp = derive_axle(&t, true, 0.0);
        assert_eq!(hp.tier(), SuspensionTier::Hardpoint);
        assert_eq!(hp.degraded_reason, None);
        let sag = hp.static_sag_m;
        assert!(sag > 0.0 && sag.is_finite());
        let static_force = hp.forces([sag, sag], [0.0, 0.0], 0.0);
        assert!(
            (static_force[0] - hp.preload_n).abs() < 1e-2,
            "static force {} vs preload {}",
            static_force[0],
            hp.preload_n
        );
        assert!((static_force[1] - hp.preload_n).abs() < 1e-2);
        // 解析轮心刚度：静态附近 d(wheel force)/dq 应等于 tuning k。
        let eps = 1e-4f32;
        let f_plus = hp.forces([sag + eps, sag + eps], [0.0, 0.0], 0.0)[0];
        let f_minus = hp.forces([sag - eps, sag - eps], [0.0, 0.0], 0.0)[0];
        let wheel_rate = (f_plus - f_minus) / (2.0 * eps);
        let k = t.front.spring_n_per_m;
        assert!(
            (wheel_rate / k - 1.0).abs() < 0.02,
            "hardpoint wheel rate {wheel_rate} vs tuning k {k}"
        );
        // K ~ k / mr_static^2 的等价校验：mr² * dF_spring/dx ≈ k；
        // 由于运动比随 q 变化，用实际静态有效轮心刚度校验即可。
        let mr = hp.kinematics.motion_ratio(0.0);
        assert!(mr > 0.0 && mr.is_finite());
    }

    #[test]
    fn hardpoint_sag_greater_than_droop_keeps_limits_inside_solver_table() {
        use crate::tuning::{AxleTopology, SpringKind};
        use rd3_sim::sim::suspension::SuspensionTier;
        let car = synthetic_car("unit_test_hp_sag");
        let mut t = crate::tuning::derive(&car, None);
        t.front.topology = AxleTopology::DoubleWishbone;
        t.half_track_front_m = 0.75;
        t.wheel_radius_front_m = 0.32;
        t.front.spring_kind = SpringKind::Linear;
        t.front.suspension_tier = SuspensionTier::Hardpoint;
        t.front.hardpoint = Some(dw_hardpoint_spec());
        t.front.droop_travel_m = 0.02;
        t.front.bump_travel_m = 0.08;
        let hp = derive_axle(&t, true, 0.0);
        assert_eq!(hp.tier(), SuspensionTier::Hardpoint);
        assert!(
            hp.static_sag_m > 0.02,
            "test setup expects sag > droop, sag={}",
            hp.static_sag_m
        );
        let (lo, hi) = hp.limits();
        let (rlo, rhi) = hp.travel_limits_rel_static();
        assert!((rlo + 0.02).abs() < 1e-5 && (rhi - 0.08).abs() < 1e-5);
        assert!((lo - (hp.static_sag_m - 0.02)).abs() < 1e-4);
        assert!((hi - (hp.static_sag_m + 0.08)).abs() < 1e-4);
        assert!(lo > 0.0, "sag > droop gives positive full-droop lower stop");
        // 运动学/力都按相对静态 [ -droop, +bump ] 查询，不越表；钳制一致。
        for q in [lo - 0.5, lo, hp.static_sag_m, hi, hi + 0.5] {
            let f = hp.forces([q, q], [0.0, 0.0], 0.0);
            assert!(f[0].is_finite() && f[1].is_finite());
            let q_rel = (q.clamp(lo, hi)) - hp.static_sag_m;
            assert!(q_rel >= rlo - 1e-4 && q_rel <= rhi + 1e-4);
        }
        let pose_lo = hp.kinematics.pose(1.0, rlo, rlo);
        let pose_hi = hp.kinematics.pose(1.0, rhi, rhi);
        assert!(pose_lo.offset.is_finite() && pose_hi.offset.is_finite());
        assert!((pose_lo.offset.y - rlo).abs() < 1e-3);
        assert!((pose_hi.offset.y - rhi).abs() < 1e-3);
    }

    #[test]
    fn topology_tier_matrix_rejects_or_degrades_explicitly() {
        use crate::tuning::{AxleTopology, SpringKind};
        use rd3_sim::sim::suspension::SuspensionTier;
        let car = synthetic_car("unit_test_hp_matrix");
        let mut t = crate::tuning::derive(&car, None);
        t.half_track_front_m = 0.75;
        t.wheel_radius_front_m = 0.32;
        t.front.hardpoint = Some(dw_hardpoint_spec());
        t.front.suspension_tier = SuspensionTier::Hardpoint;
        t.front.topology = AxleTopology::DoubleWishbone;
        assert_eq!(derive_axle(&t, true, 0.0).tier(), SuspensionTier::Hardpoint);

        // SolidAxle / Rigid / MultiLink / TorsionBeam + Hardpoint 显式降级。
        for topology in [
            AxleTopology::SolidAxle,
            AxleTopology::Rigid,
            AxleTopology::MultiLink,
            AxleTopology::TorsionBeam,
            AxleTopology::MacPherson,
        ] {
            t.front.topology = topology;
            let axle = derive_axle(&t, true, 0.0);
            assert_eq!(
                axle.tier(),
                SuspensionTier::Linearized,
                "topology {:?} + Hardpoint must degrade",
                topology
            );
            assert!(axle.degraded_reason.is_some());
            assert!(axle.kinematics.motion_ratio(0.0).is_finite());
        }
        // 缺 geometry 也显式降级，不再静默 Linearized 无标记。
        t.front.topology = AxleTopology::DoubleWishbone;
        t.front.hardpoint = None;
        let missing = derive_axle(&t, true, 0.0);
        assert_eq!(missing.tier(), SuspensionTier::Linearized);
        assert!(missing.degraded_reason.is_some());

        // 硬点坐标与解析轮距/半径不一致 -> 显式降级。
        let mut mismatch = dw_hardpoint_spec();
        mismatch.wheel_center.x = 0.60;
        t.front.hardpoint = Some(mismatch);
        let bad = derive_axle(&t, true, 0.0);
        assert_eq!(bad.tier(), SuspensionTier::Linearized);
        assert!(bad.degraded_reason.is_some());

        // Explicit Rigid tier overrides topology, no third spring even Formula.
        t.front.topology = AxleTopology::DoubleWishbone;
        t.front.hardpoint = None;
        t.front.suspension_tier = SuspensionTier::Rigid;
        t.front.spring_kind = SpringKind::Linear;
        let rigid = derive_axle(&t, true, 0.0);
        assert_eq!(rigid.tier(), SuspensionTier::Rigid);
        assert!(rigid.is_rigid());
        assert!(rigid.third.is_none());
    }

    #[test]
    fn hardpoint_solver_partial_failure_is_visible_and_limits_shrunk() {
        use crate::tuning::{AxleTopology, SpringKind};
        use rd3_sim::sim::suspension::SuspensionTier;
        let car = synthetic_car("unit_test_hp_partial");
        let mut t = crate::tuning::derive(&car, None);
        t.front.topology = AxleTopology::DoubleWishbone;
        t.half_track_front_m = 0.75;
        t.wheel_radius_front_m = 0.32;
        t.front.spring_kind = SpringKind::Linear;
        t.front.suspension_tier = SuspensionTier::Hardpoint;
        t.front.hardpoint = Some(dw_hardpoint_spec());
        t.front.droop_travel_m = 0.05;
        t.front.bump_travel_m = 0.95;
        let axle = derive_axle(&t, true, 0.0);
        assert_eq!(axle.tier(), SuspensionTier::Hardpoint);
        assert!(axle.degraded_reason.is_some());
        let (rlo, rhi) = axle.travel_limits_rel_static();
        assert!(rlo >= -0.05 && rhi <= 0.95);
        assert!(rhi < 0.95, "solver failures should shrink supported travel");
        let (lo, hi) = axle.limits();
        let sag = axle.static_sag_m;
        assert!(lo >= sag - 0.05 && hi <= sag + 0.95);
        assert!(axle.forces([sag, sag], [0.0, 0.0], 0.0)[0].is_finite());
    }
    #[test]
    fn hardpoint_formula_third_spring_is_included_in_static_equilibrium() {
        use crate::assets::{CarData, Mech, MechFile};
        use crate::tuning::{AxleTopology, SpringKind};
        use rd3_sim::sim::suspension::SuspensionTier;
        let car = CarData {
            car_id: "unit_test_hp_formula".into(),
            mech: MechFile {
                named: Mech {
                    mass_kg: Some(500.0),
                    ..Default::default()
                },
            },
            sim_mech: None,
            curve: None,
        };
        let mut t = crate::tuning::derive(&car, None);
        assert_eq!(t.class, CarClass::Formula);
        t.front.topology = AxleTopology::DoubleWishbone;
        t.half_track_front_m = 0.75;
        t.wheel_radius_front_m = 0.32;
        t.front.spring_kind = SpringKind::Linear;
        t.front.suspension_tier = SuspensionTier::Hardpoint;
        t.front.hardpoint = Some(dw_hardpoint_spec());
        t.front.droop_travel_m = 0.05;
        t.front.bump_travel_m = 0.06;
        let hp = derive_axle(&t, true, 0.0);
        assert_eq!(hp.tier(), SuspensionTier::Hardpoint);
        assert!(hp.third.is_some());
        let sag = hp.static_sag_m;
        let f = hp.forces([sag, sag], [0.0, 0.0], 0.0);
        assert!(
            (f[0] - hp.preload_n).abs() < 0.05,
            "main+third static force {} vs preload {}",
            f[0],
            hp.preload_n
        );
    }
}
