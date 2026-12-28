//! 胎体柔度维度中的**法向/垂向结构柔度**（carcass structural compliance）。
//!
//! # 接口契约
//! [`CarcassVertical`] 把悬挂侧传入的垂向刚度/阻尼/预载/簧下质量封装为
//! 一个无状态的法向接触力本构：
//! * 输入单个接触切片的穿透深度 `depth_m`（m）、接触点法向速度
//!   `normal_speed_mps`（m/s，沿接触法向、正值为压缩方向）、该采样 lane 的
//!   显式宽度权重 `weight`（各 lane 权重和为 1）；
//! * 返回 [`CarcassSliceLoad`]：该切片承担的垂向载荷 `load_n`（N，已按权重
//!   分配并截断非负）、贡献给轮胎总下沉量的 `deflection_share_m`（m），以及
//!   用于非线性阻尼放大的 `crush_ratio`。
//!
//! 5 个等宽 lane（权重各 0.2）时与旧 `1/sample_count` 均分行为逐位一致；
//! 保留 `slice_load` 旧签名供兼容调用，等价于权重 `1/sample_count`。
//!
//! 本层不做路面查询、接触点合并、切向刷毛/摩擦/松弛。

use crate::sim::suspension::Axle;
use crate::sim::vehicle::GRAVITY;

/// 法向接触的垂向胎体柔度参数（每轴一份）。
#[derive(Clone, Copy, Debug)]
pub struct CarcassVertical {
    pub tire_rate_n_per_m: f32,
    pub tire_damping_n_s_per_m: f32,
    pub preload_n: f32,
    pub unsprung_kg: f32,
}

/// 单个接触切片的本构输出。
#[derive(Clone, Copy, Debug, Default)]
pub struct CarcassSliceLoad {
    /// 单个接触切片的载荷（N，施加在接触点，非负）。
    pub load_n: f32,
    /// 该切片贡献的胎体下沉份额 `depth · weight`（m）。
    pub deflection_share_m: f32,
    /// 深度压缩比（0..=4），放大高速压缩阻尼以耗散撞击能量。
    pub crush_ratio: f32,
}

impl CarcassVertical {
    /// 从悬挂轴参数构造。`Axle` 是悬挂/轮胎刚度先验的来源。
    pub fn from_axle(axle: &Axle) -> Self {
        Self {
            tire_rate_n_per_m: axle.tire_rate,
            tire_damping_n_s_per_m: axle.tire_damping,
            preload_n: axle.preload_n,
            unsprung_kg: axle.unsprung_kg,
        }
    }

    /// 计算单个接触切片按显式 lane 权重分配的法向力。
    ///
    /// 契约：
    /// `crush = clamp(depth·k / (preload + m_unsprung·g) - 1.5, 0, 4)`；
    /// `load = max(k·depth - c·(1+crush²)·v_n, 0) · weight`；
    /// `deflection_share_m = depth · weight`。
    /// 非有限/负权重按 0 处理；`deflection_share_m` 无论载荷是否为 0 都计算。
    pub fn slice_load_weighted(
        &self,
        depth_m: f32,
        normal_speed_mps: f32,
        weight: f32,
    ) -> CarcassSliceLoad {
        let weight = if weight.is_finite() {
            weight.max(0.0)
        } else {
            0.0
        };
        let crush = (depth_m * self.tire_rate_n_per_m
            / (self.preload_n + self.unsprung_kg * GRAVITY)
            - 1.5)
            .clamp(0.0, 4.0);
        let load_n = (self.tire_rate_n_per_m * depth_m
            - self.tire_damping_n_s_per_m * (1.0 + crush * crush) * normal_speed_mps)
            .max(0.0)
            * weight;
        CarcassSliceLoad {
            load_n,
            deflection_share_m: depth_m * weight,
            crush_ratio: crush,
        }
    }

    /// 兼容旧签名：按 `1 / sample_count` 均分。
    pub fn slice_load(
        &self,
        depth_m: f32,
        normal_speed_mps: f32,
        sample_count: usize,
    ) -> CarcassSliceLoad {
        let weight = 1.0 / sample_count.max(1) as f32;
        self.slice_load_weighted(depth_m, normal_speed_mps, weight)
    }
}
