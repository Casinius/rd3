//! 仿真层：定步长（1000 Hz）车辆动力学。**与 Bevy 无关**，可在无窗口环境下跑测试与回放。
//!
//! # 契约（改动公开签名前先问决策者）
//!
//! * `Vehicle::new(spec, profile)`：接收已解析的 [`VehicleSpec`] 与独立轮胎档案
//!   [`TireProfile`](crate::tire_profile::TireProfile)（资产/配置推导在数据层完成）。
//! * `Vehicle::step(&dyn SurfaceProbe, &VehicleInput, dt)`：默认 `dt = 1.0 / SUBSTEP_HZ`
//!   （1000 Hz），也支持 600–1000 Hz 定步长；由外部累加器按固定步长调用；
//!   内部**不得**读取墙钟时间，否则回放不可复现。
//! * `Vehicle::state()`：渲染侧唯一读取入口，含 4 个车轮的接触/滑移/载荷，供 HUD 与遥测使用。
//! * 车轮顺序恒为 `[FL, FR, RL, RR]`。
//!
//! 6DOF rigid body, multi-disc tire contact, brush tires and drivetrain are integrated
//! here. Parry supplies chassis contact geometry; this core solves its own impulses.

mod chassis;
pub mod clutch;
mod differential;
pub mod drivetrain;
pub mod engine;
pub mod suspension;
pub mod thermal;
pub mod tire;
mod vehicle;

pub use chassis::{ChassisBox, ChassisContact, reduce_chassis_contacts};
pub use clutch::{
    Clutch, ClutchInput, ClutchOutput, ClutchSpec, ClutchState, engagement_command,
    engagement_command_for_engine, engine_brake_torque, idle_governor_torque,
    redline_torque_factor,
};
pub use differential::{DiffOutput, Differential, DifferentialState};
pub use drivetrain::{Drivetrain, DrivetrainDiagnostics};
pub use engine::{
    DEFAULT_TORQUE_SHAPE_SAMPLES, EngineSpec, EngineType, synthesize_torque_curve,
    synthesize_torque_shape,
};
pub use thermal::ThermalState;
pub use tire::{
    BrushTire, ContactFeature, DiscHit, DiscPatch, FOOTPRINT_NX, FootprintInput,
    FootprintSliceState, TireEnvelopeProfile, TireForce, TireInput, TirePatchState, TireResponse,
    nominal_load_n,
};
pub use vehicle::{
    DriveLayout, GRAVITY, SUBSTEP_HZ, SliceContact, Vehicle, VehicleInput, VehicleSpec,
    VehicleState, WheelState,
};

use glam::Vec3;

/// 一次路面射线命中（仿真层自有类型，不依赖资产几何层）。
#[derive(Debug, Clone, Copy)]
pub struct SurfaceHit {
    /// 沿单位方向的距离。
    pub t: f32,
    pub point: Vec3,
    /// 已按射线来向翻转（保证 `normal.dot(dir) < 0`），便于直接当接触法线。
    pub normal: Vec3,
    /// 命中的三角形索引，用于查 `tri_surface[tri]`。
    pub tri: u32,
    /// 路面索引，由调用方填充。
    pub surface: u8,
}

/// 一条路面的物理属性。内核只关心这 5 个量，其余（粒子、音效、颠簸工具）留在资产层。
#[derive(Debug, Clone, Copy)]
pub struct SurfaceProps {
    /// 原始 `grip`。注意各路面量纲不一致（GRAVEL=1.5、ICE=0.56、CONCRETE=0.0），
    /// 只能当“形状提示”，标定后要转成自己的 μ。
    pub grip: f32,
    pub friction_multiple: f32,
    /// 松软路面的滚动阻力诱导（草地/泥地会明显掉速）。
    pub roll_inducement: f32,
    pub on_road: bool,
    pub rough: bool,
}

impl Default for SurfaceProps {
    fn default() -> Self {
        Self {
            grip: 1.0,
            friction_multiple: 0.6,
            roll_inducement: 0.0,
            on_road: true,
            rough: false,
        }
    }
}

/// 世界只通过这一个接口暴露给车辆，因此测试可以用一块平板代替整条赛道。
pub trait SurfaceProbe {
    /// `dir` 必须是单位向量。返回最近命中。
    fn ray(&self, origin: Vec3, dir: Vec3, max_dist: f32) -> Option<SurfaceHit>;

    /// One query per wheel. Reuse the caller's scratch space for BVH leaves.
    fn wheel_contact(&self, patch: &mut DiscPatch, _scratch: &mut Vec<u32>) {
        patch.rays(self);
    }

    /// Append wall/guardrail contacts. Floor support remains exclusively in suspension.
    /// FlatGround and ray-only test worlds need no chassis implementation.
    fn chassis_contacts(&self, _chassis: &ChassisBox, _out: &mut Vec<ChassisContact>) {}

    /// 路面属性。默认返回中性柏油，测试用的平板不必实现。
    fn surface(&self, _index: u8) -> SurfaceProps {
        SurfaceProps::default()
    }
}

impl SurfaceProps {
    /// 路面相对附着系数（干沥青 TARMAC = 1.0）。
    ///
    /// `surface-map.json` 的 `grip` / `frictionMultiple` 不是实测 μ：
    /// `frictionHint = 0.9 × frictionMultiple / 0.6 × grip` 只是派生形状，
    /// 且松散路面 `grip` 会被高估（GRAVEL 的 1.5 比 TARMAC 的 1.0 还高，
    /// 直接线性相乘会得到比柏油高 30% 的抓地，物理上方向错了）。
    ///
    /// 映射规则：
    /// * 先把 `grip` 钳到 ≤ 1.0（不允许任何路面的形状提示超过干沥青）；
    /// * 基础比例 `grip * friction_multiple / 0.6`，粗糙路面再× 0.85；
    /// * 铺装路面（`on_road`）是基准，上限钳到 1.0；
    /// * 非铺装/松散路面（砾石、草地、泥地…）经过饱和映射
    ///   `0.70·x/(x+0.20)`：典型泥土/草地 x≈0.5 得 ~0.50，砾石 x≈1.13 得
    ///   ~0.60，上限渐近 0.70——明显低于干沥青，又不会因一刀切 clamp 把
    ///   不同松散路面的层次抹平。零抓地表面（墙/混凝土）保留极小值。
    pub fn grip_scale(self) -> f32 {
        if !self.grip.is_finite() || !self.friction_multiple.is_finite() {
            return 0.0;
        }
        if self.grip <= 0.0 || self.friction_multiple <= 0.0 {
            return 0.05;
        }
        let grip = self.grip.min(1.0);
        let base = grip * self.friction_multiple / 0.6;
        let shaped = if self.rough { base * 0.85 } else { base };
        let mapped = if self.on_road {
            shaped
        } else {
            // 饱和映射：松散路面显著低于沥青，且对 `grip` 的高估不再线性放大。
            0.70 * shaped / (shaped + 0.20)
        };
        mapped.clamp(0.05, 1.0)
    }
}

/// 平坦无限地面，用于单元测试：`y = 0`，路面索引 `surface`。
pub struct FlatGround {
    pub height: f32,
    pub surface: u8,
}

impl SurfaceProbe for FlatGround {
    fn wheel_contact(&self, patch: &mut DiscPatch, _scratch: &mut Vec<u32>) {
        patch.ground(self.height, self.surface);
    }
    fn ray(&self, origin: Vec3, dir: Vec3, _max_dist: f32) -> Option<SurfaceHit> {
        if dir.y >= -1e-6 {
            return None;
        }
        let t = (origin.y - self.height) / -dir.y;
        if t < 0.0 {
            return None;
        }
        Some(SurfaceHit {
            t,
            point: origin + dir * t,
            normal: Vec3::Y,
            tri: 0,
            surface: self.surface,
        })
    }
}

#[cfg(test)]
pub(crate) fn synthetic_tire_profile(
    class: crate::tire_profile::TireClass,
    radius_m: f32,
    width_m: f32,
    aspect_ratio: f32,
    provenance: crate::tire_profile::TireProvenance,
    spec_note: &'static str,
) -> crate::tire_profile::TireProfile {
    use crate::tire_profile::TireClass::*;
    let (mu_peak, brush_stiffness_long, brush_stiffness_lat, _) = match class {
        Slick => (1.85, 12.0, 11.0, 0.12),
        SemiSlick => (1.45, 10.5, 9.5, 0.18),
        PerformanceStreet => (1.15, 9.0, 8.0, 0.28),
        Street => (1.00, 8.0, 7.0, 0.35),
        Rally => (0.75, 6.5, 5.5, 0.50),
        OffRoad => (0.85, 5.5, 5.0, 0.60),
        Small => (1.35, 9.5, 8.5, 0.10),
    };
    let (relaxation_length_long_m, relaxation_length_lat_m) = match class {
        Slick => (0.08, 0.12),
        SemiSlick => (0.12, 0.18),
        PerformanceStreet => (0.18, 0.28),
        Street => (0.22, 0.35),
        Rally => (0.32, 0.50),
        OffRoad => (0.40, 0.60),
        Small => (0.07, 0.10),
    };
    let load_sensitivity = match class {
        Slick => 0.20,
        SemiSlick => 0.18,
        PerformanceStreet => 0.16,
        Street => 0.14,
        Rally => 0.18,
        OffRoad => 0.22,
        Small => 0.10,
    };
    let lat_mu_scale = match class {
        Slick => 0.94,
        SemiSlick => 0.92,
        PerformanceStreet => 0.90,
        Street => 0.90,
        Rally => 0.87,
        OffRoad => 0.83,
        Small => 0.95,
    };
    let camber_gain = match class {
        Slick => 1.0,
        SemiSlick => 0.85,
        PerformanceStreet => 0.7,
        Street => 0.6,
        Rally => 0.5,
        OffRoad => 0.35,
        Small => 0.45,
    };
    let camber_thrust_coeff = match class {
        Slick => 0.50,
        SemiSlick => 0.45,
        PerformanceStreet => 0.40,
        Street => 0.30,
        Rally => 0.20,
        OffRoad => 0.15,
        Small => 0.30,
    };
    crate::tire_profile::TireProfile {
        radius_m,
        width_m,
        aspect_ratio,
        class,
        mu_peak,
        brush_stiffness_long,
        brush_stiffness_lat,
        relaxation_length_long_m,
        relaxation_length_lat_m,
        lat_mu_scale,
        load_sensitivity,
        camber_thrust_coeff,
        camber_gain,
        provenance,
        spec_note,
    }
}

#[cfg(test)]
pub(crate) fn minimal_test_spec(drive: DriveLayout) -> VehicleSpec {
    use crate::sim::differential::Differential;
    use crate::sim::engine::{DEFAULT_TORQUE_SHAPE_SAMPLES, EngineSpec, synthesize_torque_shape};
    use crate::sim::suspension::{
        Axle, AxleKinematics, Geometry, Linkage, Stop, Valve, spring::Linear,
    };
    use std::sync::Arc;

    fn test_axle(front: bool) -> Axle {
        let linkage = Linkage {
            kind: Geometry::DoubleWishbone,
            half_track: if front { 0.8 } else { 0.772 },
            camber: 0.0,
            camber_gain: if front { 0.8 } else { 0.72 },
            bump_steer: if front { 0.02 } else { 0.0 },
        };
        let motion_ratio = 0.85;
        let spring_rate = if front { 40165.539 } else { 42636.695 };
        let (preload_n, static_sag_m) = if front {
            (2648.7002, 0.0912728)
        } else {
            (2648.7002, 0.08598277)
        };
        let (compression_low, compression_high, rebound_low, rebound_high, damping) = if front {
            (2645.2053, 1998.5997, 3233.0288, 2421.8325, 2351.2937)
        } else {
            (2861.631, 2162.1213, 3497.549, 2619.9822, 2543.672)
        };
        let (bump_limit_m, droop_limit_m) = if front {
            (0.078, 0.060)
        } else {
            (0.078, 0.060)
        };
        let static_damper_deflection_m = static_sag_m * motion_ratio;
        Axle {
            linkage,
            kinematics: AxleKinematics::linearized(
                linkage,
                motion_ratio,
                if front { 0.05 } else { 0.07 },
                0.0,
            ),
            spring: Arc::new(Linear { rate: spring_rate }),
            third: None,
            motion_ratio,
            preload_n,
            static_sag_m,
            static_damper_deflection_m,
            compression: Valve {
                low: compression_low,
                high: compression_high,
                knee_mps: 0.2,
            },
            rebound: Valve {
                low: rebound_low,
                high: rebound_high,
                knee_mps: 0.25,
            },
            bump: Stop {
                limit_m: bump_limit_m,
                cushion_m: if front { 0.047396388 } else { 0.04591518 },
                end_force_n: 7946.1006,
                damping,
            },
            droop: Stop {
                limit_m: droop_limit_m,
                cushion_m: 0.0056,
                end_force_n: 7946.1006,
                damping,
            },
            unsprung_kg: 30.000008,
            tire_rate: 226384.63,
            tire_damping: 521.2117,
            degraded_reason: None,
        }
    }

    let idle_rad_s = 100.0f32;
    let redline_rad_s = 700.0f32;
    let peak_torque_nm = 320.0f32;
    let torque_shape = synthesize_torque_shape(
        &EngineSpec {
            idle_rpm: idle_rad_s * 60.0 / std::f32::consts::TAU,
            redline_rpm: redline_rad_s * 60.0 / std::f32::consts::TAU,
            peak_torque_nm: Some(peak_torque_nm),
            ..Default::default()
        },
        DEFAULT_TORQUE_SHAPE_SAMPLES,
    );
    VehicleSpec {
        mass_kg: 1200.0,
        sprung_kg: 1080.0,
        axles: [test_axle(true), test_axle(false)],
        wheelbase_m: 2.5,
        half_track_front_m: 0.8,
        half_track_rear_m: 0.772,
        cg_height_m: 0.45000002,
        cg_z_m: 0.0,
        body_origin_height_m: 0.15,
        wheel_radius_front_m: 0.34,
        wheel_radius_rear_m: 0.34,
        spring_front_n_per_m: 29019.602,
        spring_rear_n_per_m: 30805.012,
        arb_front_n_per_m: 0.0,
        arb_rear_n_per_m: 0.0,
        camber_front_rad: 0.0,
        camber_rear_rad: 0.0,
        drag_area_m2: 0.41557866,
        downforce_front_n: 0.0,
        downforce_rear_n: 0.0,
        downforce_max_n: 17658.0,
        max_steer_rad: 30f32.to_radians(),
        ackermann_factor: 0.55,
        drive,
        axle_differential: Differential::LimitedSlip {
            lock_ratio: 0.4,
            preload_nm: 25.0,
        },
        front_differential: None,
        center_differential: if drive == DriveLayout::All {
            Some(Differential::Open)
        } else {
            None
        },
        gear_ratios: vec![0.09, 0.13, 0.16, 0.19, 0.22],
        traction_control: false,
        reverse_ratio_inverse: 0.09,
        idle_rad_s,
        redline_rad_s,
        torque_shape,
        peak_torque_nm,
        wheel_positions: [
            Vec3::new(-0.8, 0.3, 1.25),
            Vec3::new(0.8, 0.3, 1.25),
            Vec3::new(-0.772, 0.3, -1.25),
            Vec3::new(0.772, 0.3, -1.25),
        ],
        wheel_mount_height_m: 0.3,
        susp_rest_len: [0.5142728, 0.5142728, 0.5089828, 0.5089828],
        inertia: Vec3::new(621.549, 881.00006, 289.449),
        chassis_half_extents: Vec3::new(0.90540004, 0.45000002, 1.5899999),
        chassis_center_local: Vec3::new(0.0, 0.15, 0.0),
        damper_front: 0.42,
        damper_rear: 0.44099995,
        roll_center_front: 0.05,
        roll_center_rear: 0.07,
        bump_steer_per_m: 0.02,
        wheel_width_front_m: 0.2108,
        wheel_width_rear_m: 0.2108,
        tire_shoulder_radius_front_m: 0.0,
        tire_shoulder_radius_rear_m: 0.0,
    }
}

#[cfg(test)]
pub(crate) fn minimal_test_tire_profile() -> crate::tire_profile::TireProfile {
    use crate::tire_profile::{TireClass, TireProvenance, TireSource};
    synthetic_tire_profile(
        TireClass::SemiSlick,
        0.386625,
        0.245,
        0.645,
        TireProvenance {
            geometry: TireSource::Spec,
            class: TireSource::Spec,
            shape: TireSource::Class,
        },
        "DTM 245/645R18",
    )
}

#[cfg(test)]
pub(crate) fn minimal_test_spec_from_layout(layout: &str) -> VehicleSpec {
    let drive = match layout {
        "Front" => DriveLayout::Front,
        "Four" | "All" | "AWD" => DriveLayout::All,
        _ => DriveLayout::Rear,
    };
    minimal_test_spec(drive)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn vehicle_uses_supplied_tire_profile_as_single_source() {
        let spec = minimal_test_spec(DriveLayout::Rear);
        let profile = minimal_test_tire_profile();
        let mut v = Vehicle::new(spec, profile);
        assert_eq!(v.brush().profile, profile);
        v.params_mut().ackermann_factor = 0.2;
        assert_eq!(v.brush().profile, profile);
    }
}
