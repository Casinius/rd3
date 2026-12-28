//! 可降解悬挂层级与统一运动学接口。
//!
//! `SuspensionTier` 允许每根轴在三种精度之间切换：
//!
//! * [`SuspensionTier::Linearized`]（默认）：当前参数化轮跳路径，数值与原
//!   `Linkage::pose` / `Axle::limits` / `Axle::forces` 完全一致。
//! * [`SuspensionTier::Hardpoint`]：由显式硬点几何求解（见 `hardpoint.rs`）。
//! * [`SuspensionTier::Rigid`]：车轮刚性地固定在车身上，没有悬挂行程和弹簧力，
//!   垂向柔度完全来自轮胎；语义与旧 `Geometry::Rigid` 一致。
//!
//! 三个层级都通过 [`AxleKinematics`] 暴露同一组无分配、确定性查询。`q` 的
//! 定义与 `Linkage::pose` 一致：相对**静态设计位置**的轮跳（向上为正）。
//! `side = -1` 为左轮，`+1` 为右轮。
//!
//! # 层级 / 拓扑允许矩阵
//!
//! | tier \ topology | MacPherson | DoubleWishbone | MultiLink | SolidAxle | TorsionBeam | Rigid |
//! |---|---|---|---|---|---|---|
//! | `Linearized` | 允许 | 允许 | 允许 | 允许 | 允许 | 允许（旧刚性语义） |
//! | `Hardpoint` | 仅匹配 MacPherson 硬点 | 仅匹配 DoubleWishbone 硬点 | 拒绝 | 拒绝 | 拒绝 | 拒绝 |
//! | `Rigid` | 允许（层覆盖拓扑） | 允许 | 允许 | 允许 | 允许 | 允许 |
//!
//! `Hardpoint` 必须提供合法硬点几何且 `topology` 与 `HardpointSpec::kind`
//! 一致；不匹配的配置在数据层校验时报错，程序化构造则显式降级并记录原因。
//! `is_rigid()` 与第三弹簧是否存在等决策统一从已选中的 `AxleKinematics`
//! 得到，不再另存一份可分歧的 tier。

use serde::{Deserialize, Serialize};

use super::geometry::{Geometry, Linkage, WheelPose};
use super::hardpoint::HardpointSolver;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SuspensionTier {
    /// 参数化线性化路径（默认，保持现有全部车辆数值不变）。
    #[serde(alias = "parametric")]
    Linearized,
    /// 显式硬点几何求解。
    Hardpoint,
    /// 刚性连接（无悬挂行程/弹簧力，轮胎提供垂向柔度）。
    #[serde(alias = "off")]
    Rigid,
}

impl Default for SuspensionTier {
    fn default() -> Self {
        Self::Linearized
    }
}

/// 线性化运动学：包装现有 [`Linkage`] 数学，不改任何公式。
#[derive(Debug, Clone, Copy)]
pub struct LinearizedKinematics {
    pub linkage: Linkage,
    pub motion_ratio: f32,
    pub roll_center_height_m: f32,
    /// 侧视两线瞬心高度（m，相对地面）。字段名保留旧 `pitch_center`
    /// 兼容；语义不是整车俯仰中心，见 [`AxleKinematics::side_view_ic_height`]。
    pub pitch_center_height_m: f32,
}

/// 刚性运动学：轮心相对车身固定，姿态固定。
#[derive(Debug, Clone, Copy)]
pub struct RigidKinematics {
    pub camber: f32,
}

/// 统一悬挂运动学接口。每个查询都是确定性的、每步无堆分配。
#[derive(Debug, Clone)]
pub enum AxleKinematics {
    Linearized(LinearizedKinematics),
    Hardpoint(HardpointSolver),
    Rigid(RigidKinematics),
}

impl AxleKinematics {
    pub fn linearized(
        linkage: Linkage,
        motion_ratio: f32,
        roll_center_height_m: f32,
        pitch_center_height_m: f32,
    ) -> Self {
        Self::Linearized(LinearizedKinematics {
            linkage,
            motion_ratio,
            roll_center_height_m,
            pitch_center_height_m,
        })
    }

    pub fn rigid(camber: f32) -> Self {
        Self::Rigid(RigidKinematics { camber })
    }

    pub fn tier(&self) -> SuspensionTier {
        match self {
            Self::Linearized(_) => SuspensionTier::Linearized,
            Self::Hardpoint(_) => SuspensionTier::Hardpoint,
            Self::Rigid(_) => SuspensionTier::Rigid,
        }
    }

    /// 是否没有悬挂行程/弹簧力（显式 Rigid 或旧的 `Geometry::Rigid` 线性化路径）。
    pub fn is_rigid(&self) -> bool {
        match self {
            Self::Rigid(_) => true,
            Self::Linearized(k) => k.linkage.kind == Geometry::Rigid,
            Self::Hardpoint(_) => false,
        }
    }

    /// 线性化路径下的扭力梁耦合（只对旧的 `TorsionBeam` 拓扑成立）。
    pub fn uses_torsion_beam(&self) -> bool {
        match self {
            Self::Linearized(k) => k.linkage.kind == Geometry::TorsionBeam,
            _ => false,
        }
    }

    /// 轮跳 `q` 处的轮姿（相对静态设计位置）。`opposite` 是另侧轮跳，
    /// 仅 SolidAxle / TorsionBeam 等耦合拓扑使用。
    #[inline]
    pub fn pose(&self, side: f32, q: f32, opposite: f32) -> WheelPose {
        match self {
            Self::Linearized(k) => k.linkage.pose(side, q, opposite),
            Self::Hardpoint(h) => h.pose(side, q, opposite),
            Self::Rigid(r) => WheelPose {
                tilt: -side * r.camber,
                ..Default::default()
            },
        }
    }

    /// 车轮外倾角（rad）。符号与车辆轮胎模型一致：负 = 轮胎顶部向车内倾。
    #[inline]
    pub fn camber(&self, side: f32, q: f32, opposite: f32) -> f32 {
        -side * self.pose(side, q, opposite).tilt
    }

    /// 车轮前束角（rad），与 `WheelPose::toe` / `VehicleState.wheels[].steer` 同号。
    #[inline]
    pub fn toe(&self, side: f32, q: f32, opposite: f32) -> f32 {
        self.pose(side, q, opposite).toe
    }

    /// 轮心相对设计位置的偏移 (dx, q, dz)，dx 为带侧别符号的横向位移。
    #[inline]
    pub fn wheel_offset(&self, side: f32, q: f32, opposite: f32) -> glam::Vec3 {
        self.pose(side, q, opposite).offset
    }

    /// 半轮距变化（向外为正，左右同号）。
    #[inline]
    pub fn half_track_delta(&self, side: f32, q: f32, opposite: f32) -> f32 {
        side * self.pose(side, q, opposite).offset.x
    }

    /// 轮心跳动 / 弹簧（减振器）行程比，按轮跳 `q` 可变化。刚体严格为 0。
    #[inline]
    pub fn motion_ratio(&self, q: f32) -> f32 {
        match self {
            Self::Linearized(k) => k.motion_ratio,
            Self::Hardpoint(h) => h.motion_ratio(q),
            Self::Rigid(_) => 0.0,
        }
    }

    /// 相对静态设计位的弹簧/减振器压缩行程（m，压缩为正）。
    /// 线性化层为 `q * motion_ratio`；硬点层用积分后的减振器长度差；刚体为 0。
    #[inline]
    pub fn damper_deflection(&self, q_rel_static: f32) -> f32 {
        match self {
            Self::Linearized(k) => q_rel_static * k.motion_ratio,
            Self::Hardpoint(h) => h.damper_deflection(q_rel_static),
            Self::Rigid(_) => 0.0,
        }
    }

    /// 外倾增益（rad/m）。线性化层保留 legacy `linkage.camber_gain`；硬点层
    /// 由几何表差分得到；刚体为 0。
    #[inline]
    pub fn camber_gain(&self, q_rel_static: f32) -> f32 {
        match self {
            Self::Linearized(k) => k.linkage.camber_gain,
            Self::Hardpoint(h) => h.camber_gain(q_rel_static),
            Self::Rigid(_) => 0.0,
        }
    }

    /// 前束增益（rad/m，与 legacy `bump_steer` 同约定）。硬点层由几何表
    /// 差分得到；线性化层保留 legacy 标量；刚体为 0。
    #[inline]
    pub fn toe_gain(&self, q_rel_static: f32) -> f32 {
        match self {
            Self::Linearized(k) => k.linkage.bump_steer,
            Self::Hardpoint(h) => h.toe_gain(q_rel_static),
            Self::Rigid(_) => 0.0,
        }
    }

    /// 右轮设计位静态外倾（rad，负 = 顶部内倾）。
    #[inline]
    pub fn static_camber(&self) -> f32 {
        self.camber(1.0, 0.0, 0.0)
    }

    /// 右轮设计位静态前束（rad）。
    #[inline]
    pub fn static_toe(&self) -> f32 {
        self.toe(1.0, 0.0, 0.0)
    }

    /// 侧倾中心高度（m，相对地面）。
    #[inline]
    pub fn roll_center_height(&self) -> f32 {
        match self {
            Self::Linearized(k) => k.roll_center_height_m,
            Self::Hardpoint(h) => h.roll_center_height(),
            Self::Rigid(_) => 0.0,
        }
    }

    /// 侧视两线瞬心高度（m，相对地面）。不是整车俯仰中心；线性化/刚性路径
    /// 为 0（未建模）。硬点层把麦弗逊滑柱当作固定连杆。
    #[inline]
    pub fn side_view_ic_height(&self) -> f32 {
        match self {
            Self::Linearized(k) => k.pitch_center_height_m,
            Self::Hardpoint(h) => h.side_view_ic_height(),
            Self::Rigid(_) => 0.0,
        }
    }

    /// 兼容旧名的别名；实际语义是侧视两线瞬心高度。
    #[deprecated(
        note = "renamed to side_view_ic_height; this is a side-view IC, not a pitch center"
    )]
    #[inline]
    pub fn pitch_center_height(&self) -> f32 {
        self.side_view_ic_height()
    }

    /// 运动学查询支持的有效 `q` 区间（相对静态）。线性化路径不受表格限制。
    #[inline]
    pub fn travel_limits(&self) -> (f32, f32) {
        match self {
            Self::Linearized(_) => (f32::MIN, f32::MAX),
            Self::Hardpoint(h) => h.travel_limits(),
            Self::Rigid(_) => (0.0, 0.0),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_linkage(kind: Geometry) -> Linkage {
        Linkage {
            kind,
            half_track: 0.78,
            camber: -0.02,
            camber_gain: 0.7,
            bump_steer: 0.03,
        }
    }

    #[test]
    fn linearized_wrapper_reproduces_linkage_exactly() {
        for kind in [
            Geometry::MacPherson,
            Geometry::DoubleWishbone,
            Geometry::MultiLink,
            Geometry::TrailingArm,
            Geometry::SemiTrailingArm,
            Geometry::TorsionBeam,
            Geometry::SolidAxle,
            Geometry::Rigid,
        ] {
            let link = sample_linkage(kind);
            let k = AxleKinematics::linearized(link, 0.85, 0.05, 0.0);
            for side in [-1.0f32, 1.0f32] {
                for (q, opp) in [(-0.08, 0.02), (0.0, 0.0), (0.04, -0.03)] {
                    let old = link.pose(side, q, opp);
                    let new = k.pose(side, q, opp);
                    assert_eq!(old.offset, new.offset);
                    assert_eq!(old.tilt, new.tilt);
                    assert_eq!(old.toe, new.toe);
                    assert_eq!(k.motion_ratio(q), 0.85);
                    assert_eq!(k.roll_center_height(), 0.05);
                    assert_eq!(k.half_track_delta(side, q, opp), side * old.offset.x);
                }
            }
        }
    }

    #[test]
    fn rigid_wrapper_has_fixed_pose() {
        let k = AxleKinematics::rigid(-0.03);
        let a = k.pose(1.0, 0.05, 0.0);
        let b = k.pose(1.0, -0.05, 0.0);
        assert_eq!(a.offset, glam::Vec3::ZERO);
        assert_eq!(b.offset, glam::Vec3::ZERO);
        assert_eq!(a.tilt, 0.03);
        assert_eq!(a.toe, 0.0);
        assert!(k.is_rigid());
        assert_eq!(k.travel_limits(), (0.0, 0.0));
        assert_eq!(k.motion_ratio(0.0), 0.0);
        assert_eq!(k.damper_deflection(0.03), 0.0);
        assert_eq!(k.camber_gain(0.0), 0.0);
    }
}
