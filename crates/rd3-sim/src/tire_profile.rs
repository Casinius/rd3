//! 刷子轮胎的纯物理档案类型：`TireProfile` / `TireClass` / `TireSource`。
//!
//! 本模块只持有仿真直接消费的数据结构与反序列化默认值。
//! 逐车轮胎规格表、类别典型值表与解析逻辑属于数据层
//! （`rd3-vehicle-data::tire_profile`），不进入叶子仿真库。

use serde::{Deserialize, Serialize};

/// 参数可信度。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum TireSource {
    /// 从 GLB 几何量出
    Measured,
    /// 按真实车型的轮胎规格
    Spec,
    /// 只有类别，用该类典型值
    Class,
    /// 完全缺失，用的常量兜底
    #[default]
    Missing,
}

/// 轮胎的物理类别。决定刷子模型的形状参数与 μ 量级。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum TireClass {
    /// 光头胎、高下压力（F1 / F3 / IRL / Formula 系列）
    Slick,
    /// 半热熔 / 赛道日（GT、Atom、Caterham R500 等）
    SemiSlick,
    /// 高性能街胎（Impreza、Evo、350Z、NSX）
    PerformanceStreet,
    /// 普通街胎（Clio、Civic、MG）
    Street,
    /// 拉力 / 越野（块状花纹，松软路面）
    Rally,
    /// 越野大胎（Baja、Monster Truck、Truck）
    OffRoad,
    /// 卡丁 / 割草机 / ATV 等小型机械
    Small,
}

/// 一台车的轮胎档案。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TireProfile {
    /// 滚动半径（m）
    pub radius_m: f32,
    /// 胎面宽度（m）
    pub width_m: f32,
    /// 扁平比（胎侧高 / 胎宽）。影响垂直刚度与松弛长度。
    pub aspect_ratio: f32,
    pub class: TireClass,
    /// 纵向峰值附着系数（干沥青）；侧向峰值再乘 `lat_mu_scale`。
    pub mu_peak: f32,
    /// 纵向刷子刚度系数（乘以 μ·Fz 得 N/单位无量纲滑移）
    pub brush_stiffness_long: f32,
    /// 侧向刷子刚度系数
    pub brush_stiffness_lat: f32,
    /// 纵向松弛长度（m）。一阶切向变形 `du/dt=v_slip-(v_x/L)·u` 用。
    pub relaxation_length_long_m: f32,
    /// 侧向松弛长度（m）。与纵向分开，侧向通常更长。
    pub relaxation_length_lat_m: f32,
    /// 侧向峰值相对纵向峰值的比例（<1）。
    ///
    /// 首版没有侧向台架数据，取 0.95：侧向极限略低于纵向，但不动制动。
    /// 后续应按胎种/实测标定。
    #[serde(default = "default_lat_mu_scale")]
    pub lat_mu_scale: f32,
    /// 载荷敏感指数
    pub load_sensitivity: f32,
    /// camber thrust 系数（每 rad camber 产生的 Fy/Fz，见 TireClass）
    #[serde(default = "default_camber_thrust")]
    pub camber_thrust_coeff: f32,
    /// camber 对侧向峰值附着的增益（每 rad 相对增量）。
    #[serde(default = "default_camber_gain")]
    pub camber_gain: f32,
    /// 各参数来源
    pub provenance: TireProvenance,
    /// 人读的规格说明，例如 `"205/50R16"`、`"F1 光头胎"`。
    pub spec_note: &'static str,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct TireProvenance {
    pub geometry: TireSource,
    pub class: TireSource,
    pub shape: TireSource,
}

fn default_lat_mu_scale() -> f32 {
    // 反序列化 TireProfile 时的兜底值（普通街胎）。运行时由数据层解析出的
    // 类别默认值给出实际值。
    0.90
}

fn default_camber_thrust() -> f32 {
    0.30
}

fn default_camber_gain() -> f32 {
    0.6
}
