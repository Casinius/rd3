//! 仿真层：定步长（1000 Hz）车辆动力学。**与 Bevy 无关**，可在无窗口环境下跑测试与回放。
//!
//! # 契约（改动公开签名前先问决策者）
//!
//! * `Vehicle::new(&CarData)`：从资产数据推导参数，缺的用显式默认值。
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
pub mod tire;
pub mod thermal;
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
    BrushTire, ContactFeature, DiscHit, DiscPatch, FOOTPRINT_NX, FootprintInput, FootprintSliceState,
    TireEnvelopeProfile, TireForce, TireInput, TirePatchState, TireResponse, nominal_load_n,
};
pub use vehicle::{
    CarParams, DriveLayout, SUBSTEP_HZ, SliceContact, Vehicle, VehicleInput, VehicleState,
    WheelState,
};

use glam::Vec3;

use crate::geom::Hit;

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
    fn ray(&self, origin: Vec3, dir: Vec3, max_dist: f32) -> Option<Hit>;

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
    fn ray(&self, origin: Vec3, dir: Vec3, _max_dist: f32) -> Option<Hit> {
        if dir.y >= -1e-6 {
            return None;
        }
        let t = (origin.y - self.height) / -dir.y;
        if t < 0.0 {
            return None;
        }
        Some(Hit {
            t,
            point: origin + dir * t,
            normal: Vec3::Y,
            tri: 0,
            surface: self.surface,
        })
    }
}
