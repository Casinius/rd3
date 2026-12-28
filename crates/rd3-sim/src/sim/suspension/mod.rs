//! Two masses per corner. Only the axial wheel motion has independent inertia.
//! 所有标定/配置解析都在数据层完成，仿真层只持有已构造的 [`Axle`]。
//!
//! # 行程坐标约定（重要）
//!
//! * 运动学 [`AxleKinematics`] 的 `q` 是**相对静态设计位置**的轮跳
//!   （向上为正）。硬点表采样域也是相对静态的 `[-droop, +bump]`。
//! * 车辆状态 `WheelState::compression_m` / [`Axle::forces`] 的 `q` 是**相对
//!   完全伸展（弹簧零位参考）**的坐标：静平衡落在 `q = static_sag_m`。
//!   二者关系恒为 `q_rel_static = compression_m - static_sag_m`。
//! * 物理限位在相对静态坐标下就是配置的 `[-droop_travel, +bump_travel]`；
//!   因此 [`Axle::limits`] 返回全伸展坐标
//!   `(static_sag_m - droop, static_sag_m + bump)`。当 `sag > droop` 时
//!   下界为正，代表弹簧在完全伸展止点前已被压缩；不会再出现位于行程表
//!   之外的负限位或 `.max(0.02)` 魔法地板。
//! * `static_sag_m` 是该轴在静态平衡处的实际压缩量；`forces(sag,sag)` 的
//!   主弹簧/第三弹簧合力等于静态角载荷 `preload_n`（硬点层包含第三弹簧，
//!   线性化层保持旧标定行为）。
mod geometry;
mod hardpoint;
mod kinematics;
pub mod spring;
pub use geometry::{Geometry, Linkage, WheelPose};
pub use hardpoint::{
    HARDPOINT_SAMPLES, HardpointKind, HardpointSolver, HardpointSpec, HardpointStatus,
};
pub use kinematics::{AxleKinematics, LinearizedKinematics, RigidKinematics, SuspensionTier};
use spring::*;
use std::sync::Arc;

#[derive(Debug, Clone, Copy)]
pub struct Valve {
    pub low: f32,
    pub high: f32,
    pub knee_mps: f32,
}
impl Valve {
    fn force(self, v: f32) -> f32 {
        self.low * v.min(self.knee_mps) + self.high * (v - self.knee_mps).max(0.0)
    }
}

/// 限位缓冲。`limit_m`、`cushion_m` 都在调用坐标中（[`Axle::forces`] 传入
/// 相对静态的轮跳；压缩/回弹各用带符号的正值），`force` 在 `x = limit_m`
/// 达到满 `end_force_n`，在 `limit_m - cushion_m` 开始介入。
#[derive(Debug, Clone, Copy)]
pub struct Stop {
    pub limit_m: f32,
    pub cushion_m: f32,
    pub end_force_n: f32,
    pub damping: f32,
}
impl Stop {
    fn force(self, x: f32, v: f32) -> f32 {
        let fraction = ((x - self.limit_m + self.cushion_m) / self.cushion_m).clamp(0.0, 1.0);
        fraction * fraction * (self.end_force_n + self.damping * v.max(0.0))
    }
}

#[derive(Debug, Clone)]
pub struct Axle {
    /// 线性化兼容字段：`camber` / `camber_gain` / 拓扑等 legacy 参数只在
    /// `Linearized` 层级（或未建模查询的兼容路径）读取；非线性的姿态、增益、
    /// 侧倾中心应由 [`Axle::kinematics`] 提供。
    pub linkage: Linkage,
    /// 唯一权威运动学（包含层级信息；不再另存可分歧的 `tier` 字段）。
    pub kinematics: AxleKinematics,
    pub spring: Arc<dyn Spring>,
    /// Axle heave spring. Both wheels share its reaction equally.
    pub third: Option<Arc<dyn Spring>>,
    /// 线性化层的兼容运动比标量；`Linearized` 下保持旧标定的可变更语义。
    /// 硬点/刚性层应使用 [`Axle::kinematics`] 查询。
    pub motion_ratio: f32,
    pub preload_n: f32,
    /// 静态平衡处相对完全伸展坐标的压缩量（m）。
    pub static_sag_m: f32,
    /// 静态平衡处弹簧/减振器坐标中的总压缩行程（m，压缩为正）。
    /// 线性化层 = `static_sag_m * motion_ratio`；硬点层由硬点几何 + 弹簧
    /// 力曲线标定得到，使静态力精确等于 `preload_n`。
    pub static_damper_deflection_m: f32,
    /// 压缩/回弹阀。线性化层沿用旧"轮速阈值"标定；硬点层系数换算到减振器
    /// 坐标（`c_d = c_wheel / mr_static²`, `knee_d = mr_static * knee_wheel`），
    /// 运行时再按运动比换算回轮端力。
    pub compression: Valve,
    pub rebound: Valve,
    /// 压缩/回弹限位，阈值为**相对静态位置**的行程（m）。
    pub bump: Stop,
    pub droop: Stop,
    pub unsprung_kg: f32,
    pub tire_rate: f32,
    pub tire_damping: f32,
    /// 显式降级/回退原因（非法硬点配置、求解器退化等）；正常为 `None`。
    pub degraded_reason: Option<&'static str>,
}

impl Axle {
    /// 唯一权威层级。
    #[inline]
    pub fn tier(&self) -> SuspensionTier {
        self.kinematics.tier()
    }

    #[inline]
    pub fn is_rigid(&self) -> bool {
        self.kinematics.is_rigid()
    }

    /// 相对静态的有效行程 `(q_rel_min, q_rel_max)`：限位与运动学表格有效域取交。
    pub fn travel_limits_rel_static(&self) -> (f32, f32) {
        if self.kinematics.is_rigid() {
            return (0.0, 0.0);
        }
        let (klo, khi) = self.kinematics.travel_limits();
        let lo = (-self.droop.limit_m).max(klo);
        let hi = self.bump.limit_m.min(khi);
        if lo <= hi { (lo, hi) } else { (0.0, 0.0) }
    }

    /// 全伸展参考坐标下的有效行程 `(lo, hi)`（`compression_m` 的钳制范围）。
    /// 与 [`Self::travel_limits_rel_static`] 通过 `static_sag_m` 精确平移。
    pub fn limits(&self) -> (f32, f32) {
        if self.kinematics.is_rigid() {
            return (0.0, 0.0);
        }
        let (lo, hi) = self.travel_limits_rel_static();
        if lo == 0.0 && hi == 0.0 && (self.bump.limit_m - self.droop.limit_m).abs() > 0.0 {
            // 极端配置（两方向都无可用行程）保持安全退化。
            return (self.static_sag_m, self.static_sag_m);
        }
        (self.static_sag_m + lo, self.static_sag_m + hi)
    }

    /// 当前位置的有效运动比。线性化层严格保留 `/Axle::motion_ratio` 字段
    /// （保持旧标定/测试的直接修改语义）；硬点层用几何表；刚体严格为 0
    /// （不再回退到兼容字段）。
    #[inline]
    pub fn motion_ratio_at(&self, q_rel_static: f32) -> f32 {
        match &self.kinematics {
            AxleKinematics::Linearized(_) => {
                if self.motion_ratio.is_finite() && self.motion_ratio > 0.0 {
                    self.motion_ratio
                } else {
                    0.0
                }
            }
            AxleKinematics::Hardpoint(h) => h.motion_ratio(q_rel_static),
            AxleKinematics::Rigid(_) => 0.0,
        }
    }

    pub fn static_camber(&self) -> f32 {
        match &self.kinematics {
            AxleKinematics::Linearized(k) => k.linkage.camber,
            _ => self.kinematics.static_camber(),
        }
    }

    pub fn static_toe(&self) -> f32 {
        self.kinematics.static_toe()
    }

    /// 正力把簧上质量向上推、把车轮向下推。`q` 是全伸展参考坐标（m），
    /// 内部按 [`Self::limits`] 钳制后再换算到相对静态的 `q_rel`。
    pub fn forces(&self, q: [f32; 2], v: [f32; 2], arb_rate: f32) -> [f32; 2] {
        if self.kinematics.is_rigid() {
            return [0.0; 2];
        }
        let (lo, hi) = self.limits();
        let q = [q[0].clamp(lo, hi), q[1].clamp(lo, hi)];
        let sag = self.static_sag_m;
        let q_rel = [q[0] - sag, q[1] - sag];
        // 第三弹簧沿用旧的全伸展坐标 q；硬点层 sag 已包含其静态分担。
        let heave = self.third.as_ref().map_or(0.0, |s| {
            0.5 * s.force_n((q[0] + q[1]) * 0.5, (v[0] + v[1]) * 0.5)
        });
        let beam = if self.kinematics.uses_torsion_beam() {
            self.preload_n * 4.0
        } else {
            0.0
        };
        let arb = (arb_rate + beam) * (q[0] - q[1]);
        std::array::from_fn(|i| {
            let qi = q_rel[i];
            let mr = self.motion_ratio_at(qi);
            let (main, damping) = match &self.kinematics {
                AxleKinematics::Linearized(_) => {
                    // 保留旧线性化数值：弹簧坐标 = q_full * motion_ratio，
                    // 减振器阀仍按轮速计算（legacy 标定语义）。
                    let x = q[i] * self.motion_ratio;
                    let main = mr * self.spring.force_n(x, v[i] * mr);
                    let damping = if v[i] >= 0.0 {
                        self.compression.force(v[i])
                    } else {
                        -self.rebound.force(-v[i])
                    };
                    (main, damping)
                }
                AxleKinematics::Hardpoint(_) => {
                    // 硬点：使用积分后的减振器行程 x_static + ∫mr dq，
                    // 速度与力都经运动比在轮端/减振器端一致换算。
                    let x = self.static_damper_deflection_m + self.kinematics.damper_deflection(qi);
                    let speed = mr * v[i];
                    let main = if mr > 0.0 {
                        mr * self.spring.force_n(x, speed)
                    } else {
                        0.0
                    };
                    let lev = mr;
                    let damping = if v[i] >= 0.0 {
                        lev * self.compression.force(lev * v[i])
                    } else {
                        -lev * self.rebound.force(-lev * v[i])
                    };
                    (main, damping)
                }
                AxleKinematics::Rigid(_) => (0.0, 0.0),
            };
            main.max(0.0) + damping + self.bump.force(qi, v[i]) - self.droop.force(-qi, -v[i])
                + heave
                + if i == 0 { arb } else { -arb }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stop_static_relative_force_shape() {
        let s = Stop {
            limit_m: 0.08,
            cushion_m: 0.02,
            end_force_n: 1000.0,
            damping: 0.0,
        };
        assert_eq!(s.force(0.05, 0.0), 0.0);
        assert!((s.force(0.08, 0.0) - 1000.0).abs() < 1e-3);
        assert!(s.force(0.07, 0.0) > 0.0 && s.force(0.07, 0.0) < 1000.0);
    }
}
