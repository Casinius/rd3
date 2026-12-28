//! B 层参数：每轴 6 个可覆盖的标量 + 悬挂组件结构（拓扑/弹性元件/运动比/行程/轮胎挠度）+ 推导器。
//!
//! # 逐车覆盖入口
//!
//! 逐车/逐轴的组件与标量覆盖写在唯一数据文件 `crates/rd3-vehicle-data/data/vehicles.toml`
//! （由 `crate::vehicle_config` 内嵌解析）。本文件只负责“没有覆盖时”的
//! 车型类别先验和推导；`vehicles.toml` 条目优先于这里的先验。
//!
//! # 为什么先只有这些
//!
//! 数据核实结论（见 `docs/PLAN.md` §6 与对话记录）：原游戏有**悬挂参数**，没有**悬挂结构**。
//! 66 台车的 CSV 里没有摆臂长度、摇臂比、侧倾中心高度；`Mech.csv` 与 `SimMech.csv`
//! 只差标量；105/106 两条“参考点”列在 66 台车上精确等于 ±(101/104 ∓ 0.2 m)，
//! 且跨车大量重复（−2.39 出现 6 次、−2.19 出现 5 次），说明是**共用模板**而不是逐车几何。
//!
//! 所以标量层先暴露每轴 6 个数（结构字段见下方补充，全部可由
//! `vehicles.toml` 逐车覆盖）：
//!
//! | 字段 | 含义 | 来源优先级 |
//! | --- | --- | --- |
//! | `spring_n_per_m` | 轮心等效垂直刚度 | CSV `spring_rate`（N/mm → N/m） |
//! | `damper_critical_ratio` | 阻尼比（相对临界阻尼） | **推导**：GT 0.45、F1 0.6、卡车 0.35 |
//! | `arb_n_per_m` | 轮心等效防倾杆刚度 | CSV `arb_stiffness × 500`（原始单位未定） |
//! | `camber_gain_per_m` | 每 1 m 行程带来的外倾变化（rad） | **先验**：双叉臂 0.80、多连杆 0.70、麦弗逊 0.55、整体桥/扭力梁/刚性 0.0（后轴 ×0.9） |
//! | `roll_center_m` | 侧倾中心高度 | **先验**：GT 0.05、F1 0.0、卡车 0.35 |
//! | `bump_steer_per_m` | 每 1 m 压缩带来的前轮转角（rad） | **先验**：量产车 0.06 |
//!
//! “推导”= 用 ride frequency 与阻尼比反解刚度/阻尼，而不是照抄 CSV 里那个没有上下文的
//! `1050 N/mm`；但 CSV 值仍保留为 `source` 字段，便于对照与回归。
//!
//! 除这 6 个标量外，每轴还可覆盖：`topology`（连杆拓扑）、`spring_kind`
//! （弹性元件类型）、`motion_ratio`、`bump_travel_m` / `droop_travel_m`、
//! `tire_deflection_m`；这些字段在 `derive_with_body` 里先填入类别先验，
//! 再被 `vehicles.toml` 覆盖。
//!
//! 两个真值来自几何，不是推测：`wheel_radius_{front,rear}_m`（轮子包围盒量出来）与
//! `track_*`（CSV 轮距）。97/97 个车 GLB 都能量到轮径，范围 0.27 m（卡丁）到 1.72 m（怪物卡车）。

use glam::Vec3;
use rd3_sim::sim::suspension::{HardpointKind, HardpointSpec, SuspensionTier};
use serde::{Deserialize, Serialize};

use crate::assets::{CarData, Mech, WheelGeometry, WheelSplit};

/// CSV 里的 `spring_rate` 单位是 N/mm，但**不能**直接当轮心刚度。
///
/// 实测 66 台车：直接换算得到隐含轮频率 5.6–17.9 Hz（中位 10.3 Hz），而真实乘用车是
/// 1.2–2.5 Hz、F1 是 4–5 Hz。也就是说 CSV 值整体偏硬一个数量级（约 15–20 倍）。
/// 两个可能：①两者不是同一个量（CSV 可能是台架簧刚度或含传动比）；
/// ②单位标定与真实车不同。
///
/// 无论哪种，**直接拿 CSV 值当轮心刚度会让车硬得像石头**。
/// 因此先按 `CSV / CSV_TO_WHEEL` 缩放到合理区间，再用 ride frequency 做**钳制**：
/// 数据给的是“相对软硬”，真实量级由物理决定。
const CSV_TO_WHEEL: f32 = 15.0;

/// 一个轴（前或后）的完整 B 层参数：6 个标量 + 悬挂组件字段。
/// 任意字段都可以在 `data/vehicles.toml` 里按轴手写覆盖。
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct AxleTuning {
    pub spring_n_per_m: f32,
    pub damper_critical_ratio: f32,
    pub arb_n_per_m: f32,
    pub camber_gain_per_m: f32,
    pub roll_center_m: f32,
    pub bump_steer_per_m: f32,
    /// 连杆拓扑（决定几何运动学与默认外倾增益）。
    pub topology: AxleTopology,
    /// 弹性元件类型（线性/渐进/扭杆/钢板）。
    pub spring_kind: SpringKind,
    /// 轮心位移 / 弹簧位移。
    pub motion_ratio: f32,
    /// 静平衡起的压缩行程（m）。
    pub bump_travel_m: f32,
    /// 静平衡起的回弹行程（m）。
    pub droop_travel_m: f32,
    /// 静载下轮胎垂直挠度（m），决定 `tire_rate = m·g / deflection`。
    pub tire_deflection_m: f32,
    /// 悬挂精度层级（默认 `Linearized`；可由配置覆盖）。
    #[serde(default)]
    pub suspension_tier: SuspensionTier,
    /// 显式硬点几何（仅 `suspension_tier = Hardpoint` 时需要/使用）。
    /// 可 serde 往返（不再 `#[serde(skip)]` 丢数据）。
    #[serde(default)]
    pub hardpoint: Option<HardpointSpec>,
    /// `roll_center_m` 是否来自显式配置（而非类别先验）。硬点层只有在显式
    /// 覆盖时才用 `roll_center_m` 压过几何推导的 `h_c`。可 serde 往返。
    #[serde(default)]
    pub roll_center_explicit: bool,
}

impl AxleTuning {
    /// 由 ride frequency（Hz）与簧上质量（kg）反解轮心刚度。
    ///
    /// `k = (2π f)² · m_axle`，其中 `m_axle` 是该轴承担的簧上质量（按前后配重拆分）。
    pub fn from_ride_frequency(hz: f32, corner_mass_kg: f32, ratio: f32, arb: f32) -> Self {
        let omega = std::f32::consts::TAU * hz;
        Self {
            spring_n_per_m: omega * omega * corner_mass_kg.max(1.0),
            damper_critical_ratio: ratio,
            arb_n_per_m: arb,
            ..Self::PRIOR
        }
    }

    /// 只有先验值时用的默认。
    pub const PRIOR: Self = Self {
        spring_n_per_m: 40_000.0,
        damper_critical_ratio: 0.45,
        arb_n_per_m: 5_000.0,
        camber_gain_per_m: 0.70,
        roll_center_m: 0.05,
        bump_steer_per_m: 0.0,
        topology: AxleTopology::DoubleWishbone,
        spring_kind: SpringKind::Linear,
        motion_ratio: 1.0,
        bump_travel_m: 0.10,
        droop_travel_m: 0.085,
        tire_deflection_m: 0.013,
        suspension_tier: SuspensionTier::Linearized,
        hardpoint: None,
        roll_center_explicit: false,
    };
}

/// 车辆类别，只用于挑“先验 ride frequency”。判定依据是质量与轴距，不猜车型名字。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum CarClass {
    /// 卡丁、方程式：轻、非常硬
    Formula,
    /// GT / 跑车
    GT,
    /// 房车 / 拉力
    Touring,
    /// 卡车 / 怪物卡车：重、软、高侧倾中心
    Heavy,
}

impl CarClass {
    /// `(前轮 ride freq Hz, 后轮 ride freq Hz, 阻尼比, 侧倾中心 m, 外倾增益 /m, 束角变化 /m)`
    ///
    /// 外倾增益是**拓扑先验**的类平均，实际每轴字段由 `derive_with_body`
    /// 按 `axle_topology` 拆开填（双叉臂 0.80、多连杆 0.70、麦弗逊 0.55、
    /// 整体桥/扭力梁/刚性 0.0；后轴保留 ×0.9）。这里保留每轴字段供覆盖/读取。
    pub fn priors(self) -> (f32, f32, f32, f32, f32, f32) {
        match self {
            // F1/方程式：轮频率约 4–5 Hz，阻尼比高，侧倾中心接近 0 甚至负
            CarClass::Formula => (4.2, 4.6, 0.60, 0.00, 0.80, 0.0),
            // GT：1.6–1.8 Hz，阻尼比 0.4–0.5。
            //
            // 频率是从**侧倾梯度**反推的，不是拍的：侧倾刚度 ∝ 弹簧刚度 ∝ f²，
            // 而梯度 ∝ 1/f²。原来 2.0/2.1 Hz 给出 2.2 °/g，比真实运动型街车的
            // 3-5 °/g 硬一倍，弯里车身几乎不动（实测侧倾 1.5°、行程 27 mm）。
            // 降到 1.65 Hz 后梯度约 3.3 °/g。
            // 接入侧倾中心模型后，几何载荷转移不再经过弹簧，车身侧倾按
            // (h_cg - h_rc)/h_cg 减小（GT h_rc=0.05 约减 10%）；这是物理正确的，
            // 不为保住旧 3.3 °/g 而回退先验。
            CarClass::GT => (1.65, 1.7, 0.42, 0.05, 0.80, 0.02),
            // 房车/拉力：略软，行程更大
            CarClass::Touring => (1.5, 1.55, 0.40, 0.08, 0.55, 0.03),
            // 卡车：1.2 Hz 左右，侧倾中心高（整体桥），外倾几乎不变
            CarClass::Heavy => (1.25, 1.35, 0.35, 0.35, 0.00, 0.0),
        }
    }

    /// 类别先验的悬挂动态常量：
    /// `(压缩行程 m, 回弹行程 m, 运动比, 轮胎静挠度 m)`。
    /// 原先散落在 `sim/suspension/mod.rs::Axle::derive`，现集中到这里，
    /// 以便 `vehicles.toml` 按轴覆盖并让 `CarTuning` 成为唯一参数来源。
    pub fn dynamics(self) -> (f32, f32, f32, f32) {
        match self {
            CarClass::Formula => (0.046, 0.035, 0.75, 0.009),
            CarClass::GT => (0.078, 0.060, 0.85, 0.013),
            CarClass::Touring => (0.10, 0.085, 0.95, 0.014),
            CarClass::Heavy => (0.14, 0.11, 1.0, 0.020),
        }
    }

    /// 类别先验的弹性元件类型。
    pub fn spring_kind(self) -> SpringKind {
        match self {
            CarClass::Formula => SpringKind::TorsionBar,
            CarClass::GT => SpringKind::Linear,
            CarClass::Touring => SpringKind::Progressive,
            CarClass::Heavy => SpringKind::Leaf,
        }
    }

    pub fn classify(mass_kg: f32, _wheelbase_m: f32, body_len_m: f32, body_height_m: f32) -> Self {
        // 车型分类：质量分档为主，车长/车高比识别方程式。
        // 轴距不再参与——轮拱几何量出的轴距和 wheelbase_mm 列一样,
        // 一条硬边界就会把 45gt 从 Formula 划到 GT（弹簧频率 4.2→2.0Hz）。
        // 方程式（F1/印地/卡丁）特征：低矮且修长（长/高 > 2.6），且质量不大。
        let is_open = body_height_m > 0.1 && body_len_m / body_height_m > 2.6;
        if mass_kg < 700.0 {
            CarClass::Formula
        } else if mass_kg > 1800.0 {
            CarClass::Heavy
        } else if is_open && mass_kg < 1100.0 {
            CarClass::Formula
        } else if mass_kg < 1250.0 {
            CarClass::GT
        } else {
            CarClass::Touring
        }
    }
}

/// 悬架连杆拓扑（决定 `sim::suspension::Geometry` 与默认外倾增益）。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AxleTopology {
    #[serde(rename = "macpherson")]
    MacPherson,
    DoubleWishbone,
    MultiLink,
    SolidAxle,
    TorsionBeam,
    Rigid,
}

/// 弹性元件类型。与 `sim::suspension::spring` 的具体弹簧结构一一对应。
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum SpringKind {
    Linear,
    Progressive,
    TorsionBar,
    Leaf,
}

/// 按车型类别先验 + `data/vehicles.toml` 逐车覆盖，返回该轴连杆拓扑。
///
/// 已知车型覆盖已从代码迁移到 `data/vehicles.toml`（依据见
/// `docs/vehicle-audit/README.md`）：`goka` 刚性轴、`hs2k`/`hnsx` 前后双叉臂、
/// `hc06` 前麦弗逊后双叉臂、`doff` 前双叉臂后多连杆、`jtra`/`msv3` 前后多连杆。
/// 没有条目的车（含测试里的合成车）走类别先验。
pub fn axle_topology(class: CarClass, car_id: &str, front: bool) -> AxleTopology {
    if let Some(ov) = crate::vehicle_config::suspension_overrides(car_id) {
        let configured = if front {
            ov.front.topology
        } else {
            ov.rear.topology
        };
        if let Some(topology) = configured {
            return topology;
        }
    }
    base_topology(class, front)
}

/// 类别先验拓扑（不含逐车覆盖）。
pub fn base_topology(class: CarClass, front: bool) -> AxleTopology {
    use AxleTopology::*;
    match class {
        CarClass::Formula | CarClass::GT => DoubleWishbone,
        CarClass::Touring => {
            if front {
                MacPherson
            } else {
                MultiLink
            }
        }
        CarClass::Heavy => SolidAxle,
    }
}

/// 外倾增益拓扑先验（rad/m）：双叉臂 0.80、多连杆 0.70、麦弗逊 0.55，
/// 整体桥/扭力梁/刚性 0.0。真实双叉臂/多连杆赛道车约 0.6–1.5 rad/m。
pub fn camber_gain_prior(topology: AxleTopology) -> f32 {
    match topology {
        AxleTopology::DoubleWishbone => 0.80,
        AxleTopology::MultiLink => 0.70,
        AxleTopology::MacPherson => 0.55,
        AxleTopology::SolidAxle | AxleTopology::TorsionBeam | AxleTopology::Rigid => 0.0,
    }
}

/// `Mech` 里前/后下压力的**基准速度未知**（文档：五种单位假设全被证伪）。
/// 这里只用它们的比值决定气动平衡，绝对值由 `Vehicle` 里的基准速度换算。
pub fn aero_balance(mech: &Mech) -> f32 {
    let f = mech.front_downforce_n.unwrap_or(0.0).max(0.0);
    let r = mech.rear_downforce_n.unwrap_or(0.0).max(0.0);
    if f + r <= 0.0 { 0.5 } else { f / (f + r) }
}

pub(crate) const SPRUNG_FRACTION: f32 = 0.9;

pub(crate) fn front_fraction(axles: Option<(f32, f32)>) -> f32 {
    match axles {
        Some((f, r)) if f > 0.0 && r < 0.0 => -r / (f - r),
        _ => 0.5,
    }
}

/// 允许的 tier / topology 组合说明（与仿真层 `AxleKinematics` 文档一致）：
/// * `Linearized` 允许全部拓扑（legacy 参数化路径；`Geometry::Rigid` 仍按旧刚性语义）。
/// * `Rigid` 允许覆盖任意拓扑（刚性轮，无悬挂行程/弹簧力/第三弹簧）。
/// * `Hardpoint` 仅允许 `DoubleWishbone` / `MacPherson`，且 `hardpoint.kind`
///   必须与 topology 一致；`MultiLink` / `SolidAxle` / `TorsionBeam` / `Rigid`
///   与 `Hardpoint` 组合一律拒绝（程序化构造时显式降级并记录原因）。

/// 校验硬点几何与已解析轮距/轮半径的一致性（容差 2cm 或 3%）。
pub fn validate_hardpoint_against_vehicle(
    spec: &HardpointSpec,
    half_track: Option<f32>,
    wheel_radius: Option<f32>,
) -> Result<(), String> {
    if !spec.is_valid() {
        return Err("hardpoint geometry is invalid/degenerate or out of coordinate range".into());
    }
    if let Some(ht) = half_track.filter(|v| v.is_finite() && *v > 0.0) {
        let tol = 0.02f32.max(0.03 * ht);
        let wc_x = spec.wheel_center.x.abs();
        if (wc_x - ht).abs() > tol {
            return Err(format!(
                "hardpoint.wheel_center.x={wc_x} inconsistent with resolved half_track={ht} (tol {tol})"
            ));
        }
    }
    if let Some(rad) = wheel_radius.filter(|v| v.is_finite() && *v > 0.0) {
        let tol = 0.02f32.max(0.03 * rad);
        if (spec.tire_radius - rad).abs() > tol {
            return Err(format!(
                "hardpoint.tire_radius={} inconsistent with resolved wheel_radius={rad} (tol {tol})",
                spec.tire_radius
            ));
        }
    }
    Ok(())
}

/// 校验单轴 tier / topology / hardpoint 组合与几何一致性。
pub fn validate_axle_tuning(
    axle: &AxleTuning,
    half_track: Option<f32>,
    wheel_radius: Option<f32>,
) -> Result<(), String> {
    if axle.hardpoint.is_some() && axle.suspension_tier != SuspensionTier::Hardpoint {
        return Err(format!(
            "hardpoint geometry provided but suspension_tier={:?}; set suspension_tier = hardpoint or remove geometry",
            axle.suspension_tier
        ));
    }
    if axle.suspension_tier != SuspensionTier::Hardpoint {
        return Ok(());
    }
    let Some(spec) = axle.hardpoint else {
        return Err("suspension_tier = hardpoint requires explicit hardpoint geometry".into());
    };
    match (axle.topology, spec.kind) {
        (AxleTopology::DoubleWishbone, HardpointKind::DoubleWishbone) => {}
        (AxleTopology::MacPherson, HardpointKind::MacPherson) => {}
        (AxleTopology::DoubleWishbone, HardpointKind::MacPherson) => {
            return Err("topology=double_wishbone requires hardpoint.kind=double_wishbone".into());
        }
        (AxleTopology::MacPherson, HardpointKind::DoubleWishbone) => {
            return Err("topology=macpherson requires hardpoint.kind=macpherson".into());
        }
        (other, _) => {
            return Err(format!(
                "suspension_tier=hardpoint only supports double_wishbone/macpherson matching hardpoint.kind; got topology={other:?}"
            ));
        }
    }
    validate_hardpoint_against_vehicle(&spec, half_track, wheel_radius)
}

/// 一台车的完整 B 层参数：每轴 6 个数 + 两个几何真值。
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct CarTuning {
    pub car_id: String,
    /// 车型分类（只用于挑先验，不参与物理）。
    pub class: CarClass,
    pub mass_kg: f32,
    pub wheelbase_m: f32,
    /// 前轴 z 位置（车身局部，+Z 车头）。轮拱几何量出；几何缺失时为 None。
    pub axle_front_z_m: Option<f32>,
    /// 后轴 z 位置（车身局部，+Z 车头）。轮拱几何量出；几何缺失时为 None。
    pub axle_rear_z_m: Option<f32>,
    /// 前轴**半轮距**（米）：轮心到中线的 |x|，不是整距。
    /// 语义与 `VehicleSpec::half_track_front_m` 一致——物理轮位与视觉轮心共用。
    pub half_track_front_m: f32,
    /// 后轴半轮距（米）。
    pub half_track_rear_m: f32,
    /// **几何真值**（GLB 轮子包围盒），不是推测。前后轴分开。
    pub wheel_radius_front_m: f32,
    pub wheel_width_front_m: f32,
    pub wheel_radius_rear_m: f32,
    pub wheel_width_rear_m: f32,
    pub cog_height_m: f32,
    /// 质心在车身局部坐标系的纵向位置（+Z 车头，米）。
    /// 默认 0（车身原点=质心）；前驱/中置车可由原型 `front_weight_bias`
    /// 推出非零值，使静态前后载荷与实车一致。
    pub cg_z_m: f32,
    /// GLB 车身原点离地高度（米）。渲染把质心位置转换到车身原点用：
    /// `body_y = pos.y - (cog_height - body_origin_height)`。
    /// 依据：轮拱洞底在 GLB y ≈ -0.25（车下缘不插地 → 原点离地 ≥ 0.27），
    /// 恰好等于 ride_height。即 GLB 的 y=0 平面就是 ride_height 水平面。
    pub body_origin_height_m: f32,
    pub front: AxleTuning,
    pub rear: AxleTuning,
    /// 从 CSV 直接读到的值，供对照。`None` 表示数据里没有。
    pub csv: CsvSnapshot,
    /// 本篇里哪些字段是真值、哪些是先验、哪些是推导，逐项标出来。
    pub provenance: Provenance,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct CsvSnapshot {
    pub spring_front_n_per_m: Option<f32>,
    pub spring_rear_n_per_m: Option<f32>,
    pub arb_front: Option<f32>,
    pub arb_rear: Option<f32>,
    pub camber_front_rad: Option<f32>,
    pub camber_rear_rad: Option<f32>,
}

#[derive(Debug, Clone, Copy, Default, PartialEq, Serialize, Deserialize)]
pub struct Provenance {
    /// 轮径/胎宽：从 GLB 几何量出。
    pub wheel_radius: FieldSource,
    /// 质量、轴距、轮距：CSV 高质量字段。
    pub mass_and_dims: FieldSource,
    /// 弹簧/防倾杆：CSV 有值但语义不完全确定（arb 单位未知）。
    pub spring_and_arb: FieldSource,
    /// 阻尼比、camber gain、侧倾中心、束角变化：CSV 完全没有。
    pub damper_camber_roll: FieldSource,
    /// 质心高度：CSV 没有，用离地间隙 + 先验。
    pub cog_height: FieldSource,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Serialize, Deserialize)]
pub enum FieldSource {
    /// 从数据/几何直接测得
    Measured,
    /// 由其它量推导
    Derived,
    /// 车型先验
    Prior,
    /// 缺失，用的常量兜底
    #[default]
    Missing,
    /// 由逐车数据文件（`vehicles.toml`）人工覆盖
    Override,
}

/// 推导一台车的 B 层参数。
///
/// `wheel` 来自 [`crate::assets::AssetRoot::wheel_geometry`]；为 `None` 时才退回到按车型先验估。
pub fn derive(car: &CarData, wheel: Option<WheelGeometry>) -> CarTuning {
    derive_with_body(car, wheel, None, None, None)
}

/// 带车身几何的推导。`body_half_width_m` 是车身包围盒的 x 半宽（不含轮子），
/// 是轮距最硬的约束。
pub fn derive_with_body(
    car: &CarData,
    wheel: Option<WheelGeometry>,
    body_half_width_m: Option<f32>,
    axle_z: Option<(f32, f32)>,
    body_dims_m: Option<(f32, f32, f32)>,
) -> CarTuning {
    let mech = car.active_mech();

    // 原型车覆盖真实整备质量：资产里的 `mass_kg` 是游戏值（hc06 1270 vs
    // EP3 真值 1190、v8hp 1420 vs 1795）。这里必须用真实质量推导弹簧频率/
    // 静载荷，否则弹簧按游戏质量配、车按真实质量压，静态压缩对不上。
    let vehicle_cfg = crate::vehicle_config::lookup(car.car_id.as_str());
    let mass_kg = vehicle_cfg
        .and_then(|p| p.mass_kg)
        .filter(|v| *v > 200.0 && *v < 5000.0)
        .unwrap_or_else(|| mech.mass_kg.unwrap_or(1200.0))
        .clamp(120.0, 5000.0);
    // ---- 轴距 ----
    //
    // `wheelbase_mm` 列对 18/66 台车明显错误（`irlx` 1.27m vs 真实 2.74m、
    // `fbmw` 0.83、`ffor` 0.67、`mtru` 8.23）。几何上最硬的约束是
    // **车身轮拱开口的中心**：轮子必须从轮拱里露出来，所以轮拱中心
    // 就是轮轴的真实位置。优先用几何，数据列只在几何缺失时兑底。
    let fallback_wheelbase = (mech.wheelbase_mm.unwrap_or(2500.0) / 1000.0).clamp(1.6, 6.0);
    let (wheelbase_m, axle_front_z, axle_rear_z) = match axle_z {
        // 正常几何：前轴在 +Z、后轴在 -Z。gara/babu 等车 GLB 的前后参考 z
        // 同号（后轴也落在质心前方），会把静态载荷和俯仰算崩；这种几何不可用，
        // 退回 wheelbase_mm 的对称摆法，至少保证质心在两轴之间。
        Some((f, r)) if f.is_finite() && r.is_finite() && f > 0.0 && r < 0.0 && (f - r) >= 1.6 => {
            ((f - r).clamp(1.6, 6.0), Some(f), Some(r))
        }
        _ => (
            fallback_wheelbase,
            Some(fallback_wheelbase * 0.5),
            Some(-fallback_wheelbase * 0.5),
        ),
    };
    // 逐车量产尺寸覆盖（构造期）。仅收录“对所有候选版本族通用”的原厂值：
    //
    // * `hs2k`：本田官方 AP1/AP2 日本规格页（2003/2007 auto-archive）给
    //   轴距 2.400 m、整轮距 1.470/1.510 m，两代相同，车型年代歧义不影响
    //   这两项。
    // * `hnsx`：第一代 NSX 轴距 99.6 in (2530 mm)、前距 59.4/59.5 in
    //   (1510 mm)，1991/1997/2005 三个 OEM 规格页一致；后距 1530 mm
    //   见 1991/1997 OEM 页（2005 页给 1540 mm），资产具体年份未定，
    //   取族内多年度值 1530，10 mm 差异记录在案。
    //
    // * `hc06`："Current Civic Type R"在 2006 年的 RD3 里指 EP3
    //   （2001-2005，FN2 未出世）。本田官方 factbook（2001.10）与
    //   auto-archive 停产版页（2005.08）轴距均 2.570 m，前/后轮距均
    //   1.470 m，全周期不变；后悬为双叉臂（实时架构，见 topology 覆盖）。
    //
    // * `fpau`/`msv4`：同一台 Formula Palmer Audi（fpau 与 msv4 是
    //   PalmerSport 场地变体的重复条目，CSV 数据完全一致）。单一厂商
    //   系列（1998-2010），Van Diemen 铝蜂窝单体壳底盘全周期未换代，
    //   官方 2010 站存档与 Wikipedia 同表：轴距 2667 mm、前轮距
    //   1473 mm、后轮距 1447 mm、干重 530 kg。开轮赛车无轮拱，网格
    //   轮盘原点居中、运行时按物理轮位摆放（盘半径 0.307 与 600R13
    //   的 0.30 吻合），车身半宽 0.659 不含轮，按 OEM 轴位落地不会
    //   穿模。
    //
    // 烤入资产是虚构 TRACK 变体，但轮盘图元是运行时按物理位置摆放的，
    // 物理轮位与视觉轮心同源（`wheel_positions` / `wheel_centers_local`），
    // 按 OEM 值落地不会让轮子脱离车身；hc06 网格半宽 0.859 与实车
    // 全宽 1695 mm（半宽 0.8475）吻合。只改几何类别级尺寸：弹簧/阻尼/
    // 质量/配重仍是既有先验。来源与边界：
    // docs/vehicle-audit/README.md（rbfx host）。
    // 逐车的质量/轴距/轮距/配重/悬挂覆盖统一从 `data/vehicles.toml` 读取；
    // 没写的字段继续走上面的几何推导与类别先验。
    let (wheelbase_m, axle_front_z, axle_rear_z) =
        match vehicle_cfg.and_then(
            |v| match (v.wheelbase_m, v.axle_front_z_m, v.axle_rear_z_m) {
                (Some(wb), Some(fz), Some(rz)) => Some((wb, fz, rz)),
                _ => None,
            },
        ) {
            Some((wb, fz, rz)) => (wb, Some(fz), Some(rz)),
            None => (wheelbase_m, axle_front_z, axle_rear_z),
        };
    // ---- 轮距 ----
    //
    // 数据里没有可靠的轮距列：
    //   * `front_track_width_mm` 对多台车明显离谱（`for1` 0.487、`goka` 0.225、`mtru` 4.058）；
    //   * `front_left_wheel_x_m` 多数准（`45gt` 0.885），但也有远端离群（`for1` 1.010）；
    //   * **车身几何的 x 半宽**是最硬的约束——轮子不会离车身太远。
    // ---- 半轮距（轮心到中线的 |x|，不是整距）----
    //
    // 数据里没有可靠的整轮距列：
    //   * `front_track_width_mm` 是**整距**（45gt=1860mm → 半距 0.93m）；
    //   * `front_left_wheel_x_m` 是左前轮的 x 坐标（45gt=-0.885），
    //     绝对值就是半轮距；
    //   * **车身几何的 x 半宽**是最硬的约束——轮子不会离车身太远。
    //
    // 做法：优先用 `wheel_x`（半轮距），钳制在 [模型半宽×0.95, 模型半宽×1.35]。
    // 开轮赛车（F1）允许略宽，封轮车（GT/房车）基本贴合。
    // 三个分支全部产出**半轮距**，字段名 `half_track_*` 与此一致。
    let wheel_x = mech
        .front_left_wheel_x_m
        .map(|v| v.abs())
        .filter(|v| *v > 0.15);
    let half_track_front_m = match (wheel_x, body_half_width_m) {
        (Some(wx), Some(half)) => wx.clamp(half * 0.95, half * 1.35),
        (Some(wx), None) => wx.clamp(0.60, 1.30),
        (None, Some(half)) => (half * 1.05).clamp(0.60, 1.30),
        // `front_track_width_mm` 是整距，除以 2000 得半轮距；
        // 旧代码直接 /1000 当半距用，等于把轮距放大一倍。
        (None, None) => (mech.front_track_width_mm.unwrap_or(1600.0) / 2000.0).clamp(0.5, 1.3),
    };
    // 后轮半距：数据里没有独立列。老式赛车后轮距通常略窄，取 0.965 作为先验，
    // 但**不窄于**模型半宽（否则轮子会缩进车身里）。
    let half_track_rear_m = match body_half_width_m {
        Some(half) => (half_track_front_m * 0.965).max(half * 0.95),
        None => half_track_front_m * 0.965,
    };
    // 量产轮距覆盖（与上面轴距覆盖同一依据，见 vehicles.toml）。注意两车
    // 后轮距都比前轮距宽（S2000 1.510>1.470、NSX 1530>1510），0.965
    // 窄距先验方向就错了，必须整字段覆盖而不是乘系数。
    let (half_track_front_m, half_track_rear_m) =
        match vehicle_cfg.and_then(|v| match (v.half_track_front_m, v.half_track_rear_m) {
            (Some(f), Some(r)) => Some((f, r)),
            _ => None,
        }) {
            Some((front, rear)) => (front, rear),
            None => (half_track_front_m, half_track_rear_m),
        };
    // 车型分类：车长/车高由几何量出（缺失时用轴距近似，长≈轴距×1.8）。
    let (body_len, body_h) = match body_dims_m {
        Some((_, l, h)) => (l, h),
        None => (wheelbase_m * 1.8, 1.2),
    };
    let class = CarClass::classify(mass_kg, wheelbase_m, body_len, body_h);
    let (f_hz, r_hz, ratio, rc, _cg, bs) = class.priors();
    // 外倾增益按实际连杆拓扑取先验（后轴保留 ×0.9），而不是车型类平均。
    // `axle_topology` 已经合并了 `vehicles.toml` 的逐车拓扑覆盖。
    let topo_front = axle_topology(class, car.car_id.as_str(), true);
    let topo_rear = axle_topology(class, car.car_id.as_str(), false);
    let camber_front = camber_gain_prior(topo_front);
    let camber_rear = camber_gain_prior(topo_rear) * 0.9;
    let (bump_travel_m, droop_travel_m, motion_ratio, tire_deflection_m) = class.dynamics();
    let spring_kind = class.spring_kind();

    // 质心纵向位置：默认车身原点（z=0）。原型数据给出静态前轴载荷占比时，
    // 由前后轴 z 反推 CG：front_share = (cg_z - rear_z) / (front_z - rear_z)。
    let cg_z_m = {
        let bias = vehicle_cfg
            .and_then(|p| p.front_weight_bias)
            .filter(|b| b.is_finite() && *b > 0.05 && *b < 0.95);
        match (bias, axle_front_z, axle_rear_z) {
            (Some(b), Some(f), Some(r)) if f > r => r + b * (f - r),
            _ => 0.0,
        }
    };
    // 静态前轴载荷占比必须与质心纵向位置一致（与 suspension::Axle::derive 同源）：
    // `cg_z_m` 由显式 `front_weight_bias` 或原厂几何反推；旧写法只看原始轮拱几何，
    // 会把配重/轴位覆盖后的前轴静载算错，弹簧刚度前后分配随之偏掉。
    let front_bias = match (axle_front_z, axle_rear_z) {
        (Some(f), Some(r)) if f > r => ((cg_z_m - r) / (f - r)).clamp(0.2, 0.8),
        _ => front_fraction(axle_z),
    };
    let sprung = mass_kg * SPRUNG_FRACTION;
    let corner_front = sprung * front_bias / 2.0;
    let corner_rear = sprung * (1.0 - front_bias) / 2.0;
    // 目标区间由 ride frequency 给出（车型先验），CSV 只提供区间内的相对位置。
    let target_front = {
        let o = std::f32::consts::TAU * f_hz;
        o * o * corner_front
    };
    let target_rear = {
        let o = std::f32::consts::TAU * r_hz;
        o * o * corner_rear
    };

    let csv_front = mech.front_spring_rate_n_per_mm.map(|v| v * 1000.0);
    let csv_rear = mech.rear_spring_rate_n_per_mm.map(|v| v * 1000.0);
    // CSV 的前后刚度比用来分配前后平衡非常不可靠：逐轴独立缩放到 ±40% 会让
    // 前后刚度比最高偏到 2.33×，同一套底盘先验下有的车推头、有的车甩尾。
    // 只保留 CSV 的“整车偏硬/偏软”这一个自由度（前后共用同一比例），
    // 前后平衡交给静态载荷 + 车型 ride-frequency 先验。
    let spring_scale = spring_stiffness_scale(csv_front, target_front, csv_rear, target_rear);
    let spring_front = target_front * spring_scale;
    let spring_rear = target_rear * spring_scale;

    // ARB：原始单位未定，只当相对强度。用“轮心等效刚度”表达，量级与弹簧同阶。
    let arb_scale = 2.5; // 假设：arb_stiffness × 2.5 = 轮心 N/m 量级
    let arb_front = mech.front_arb_stiffness.unwrap_or(0.0) * arb_scale;
    let arb_rear = mech.rear_arb_stiffness.unwrap_or(0.0) * arb_scale;

    // 前后轴分开量。没有几何时按车型兜底（f1 0.32、GT 0.34、卡车 0.55）。
    let fallback_radius = match class {
        CarClass::Formula => 0.32,
        CarClass::GT => 0.34,
        CarClass::Touring => 0.33,
        CarClass::Heavy => 0.55,
    };
    let (radius_f, width_f) = match wheel {
        Some(w) => (w.front.radius_m, w.front.width_m),
        None => (fallback_radius, fallback_radius * 0.62),
    };
    let (radius_r, width_r) = match wheel {
        Some(w) => (w.rear.radius_m, w.rear.width_m),
        None => (radius_f, width_f),
    };

    let mut front = AxleTuning {
        spring_n_per_m: spring_front,
        damper_critical_ratio: ratio,
        arb_n_per_m: arb_front,
        camber_gain_per_m: camber_front,
        roll_center_m: rc,
        bump_steer_per_m: bs,
        topology: topo_front,
        spring_kind,
        motion_ratio,
        bump_travel_m,
        droop_travel_m,
        tire_deflection_m,
        suspension_tier: SuspensionTier::Linearized,
        hardpoint: None,
        roll_center_explicit: false,
    };
    let mut rear = AxleTuning {
        spring_n_per_m: spring_rear,
        damper_critical_ratio: ratio * 1.05,
        arb_n_per_m: arb_rear,
        camber_gain_per_m: camber_rear,
        roll_center_m: rc + 0.02,
        bump_steer_per_m: 0.0,
        topology: topo_rear,
        spring_kind,
        motion_ratio,
        bump_travel_m,
        droop_travel_m,
        tire_deflection_m,
        suspension_tier: SuspensionTier::Linearized,
        hardpoint: None,
        roll_center_explicit: false,
    };
    // 逐车/逐轴组件覆盖（`data/vehicles.toml`）：只改显式写出的字段。
    let suspension_override = crate::vehicle_config::suspension_overrides(car.car_id.as_str());
    if let Some(ov) = suspension_override {
        ov.front
            .apply_to(&mut front)
            .expect("embedded vehicles.toml validated at parse time");
        ov.rear
            .apply_to(&mut rear)
            .expect("embedded vehicles.toml validated at parse time");
    }

    CarTuning {
        car_id: car.car_id.clone(),
        class,
        mass_kg,
        wheelbase_m,
        axle_front_z_m: axle_front_z,
        axle_rear_z_m: axle_rear_z,
        half_track_front_m,
        half_track_rear_m,
        wheel_radius_front_m: radius_f,
        wheel_width_front_m: width_f,
        wheel_radius_rear_m: radius_r,
        wheel_width_rear_m: width_r,
        // 质心高度：离地间隙 + 0.30 是先验；F1 更低，卡车更高
        cog_height_m: (mech.ride_height_m.unwrap_or(0.15) + 0.30)
            * match class {
                CarClass::Formula => 0.85,
                CarClass::GT => 1.0,
                CarClass::Touring => 1.05,
                CarClass::Heavy => 1.25,
            },
        cg_z_m,
        // GLB 原点 = ride_height 水平面（见字段注释）
        body_origin_height_m: mech.ride_height_m.unwrap_or(0.15),
        front,
        rear,
        csv: CsvSnapshot {
            spring_front_n_per_m: mech.front_spring_rate_n_per_mm.map(|v| v * 1000.0),
            spring_rear_n_per_m: mech.rear_spring_rate_n_per_mm.map(|v| v * 1000.0),
            arb_front: mech.front_arb_stiffness,
            arb_rear: mech.rear_arb_stiffness,
            camber_front_rad: mech.front_static_camber_rad,
            camber_rear_rad: mech.rear_static_camber_rad,
        },
        provenance: Provenance {
            wheel_radius: if wheel.is_some() {
                FieldSource::Measured
            } else {
                FieldSource::Prior
            },
            mass_and_dims: if mech.mass_kg.is_some() && mech.wheelbase_mm.is_some() {
                FieldSource::Measured
            } else {
                FieldSource::Missing
            },
            spring_and_arb: if suspension_override.is_some_and(|ov| ov.overrides_spring_or_arb()) {
                FieldSource::Override
            } else if mech.front_spring_rate_n_per_mm.is_some() {
                FieldSource::Derived
            } else {
                FieldSource::Prior
            },
            damper_camber_roll: if suspension_override.is_some_and(|ov| ov.has_any()) {
                FieldSource::Override
            } else {
                FieldSource::Prior
            },
            cog_height: if mech.ride_height_m.is_some() {
                FieldSource::Derived
            } else {
                FieldSource::Prior
            },
        },
    }
}

/// 车身（GLB）局部坐标系下的 4 个**轮轴中心**，顺序 `[FL, FR, RL, RR]`。
///
/// 返回的是轮胎**轮轴**位置（mesh 中心落点），不是渲染实体原点——
/// 实体原点还要再减去该轮组的 `axle_x` 偏心（见 rd3-app `WheelRig`）。
/// 物理 `VehicleSpec::wheel_positions` 的 x/z 与这里同源，保证两边不分叉。
///
/// # 坐标约定
///
/// GLB 原点 = 离地 `body_origin_height_m`（ride_height）水平面，+Z 车头、+Y 朝上。
///
/// # 三个分量怎么来
///
/// * **z**：优先 [`CarTuning::axle_front_z_m`]/[`CarTuning::axle_rear_z_m`]
///   （车身轮拱开口的中心，几何真值）；轮拱量不出来的车型（敞开座舱、
///   侧面无覆盖）退回 ±`wheelbase_m/2`，与 `VehicleSpec::wheel_positions` 一致。
/// * **x**：`half_track_*_m`（轮心到中线的半轮距，已在 [`derive_with_body`]
///   里按车身半宽钳过）。符号按该槽位对应轮组的 `axle_x` 判定——
///   几何上哪边就是哪边；判不出时退回槽位奇偶（0,2 左 / 1,3 右）。
/// * **y**：轮半径 - `body_origin_height_m`。轮胎触地时轮心离地 = 半径，
///   而 GLB 原点在离地 ride_height 处，所以局部 y = r - ride_height。
///   静止载荷压缩量由运行时按 `compression_m` 增量补上。
pub fn wheel_centers_local(t: &CarTuning, split: Option<&WheelSplit>) -> [Vec3; 4] {
    let front_z = t.axle_front_z_m.unwrap_or(t.wheelbase_m * 0.5);
    let rear_z = t.axle_rear_z_m.unwrap_or(-t.wheelbase_m * 0.5);
    // 槽位 i 对应 split.wheels[i]（与 WheelVisual.index / wheel_prims 对齐）。
    // 前两槽是前轴、后两槽是后轴——沿用 WheelSplit 的轴配对（按直径）。
    let half = [
        t.half_track_front_m,
        t.half_track_front_m,
        t.half_track_rear_m,
        t.half_track_rear_m,
    ];
    let zs = [front_z, front_z, rear_z, rear_z];
    let radii = [
        t.wheel_radius_front_m,
        t.wheel_radius_front_m,
        t.wheel_radius_rear_m,
        t.wheel_radius_rear_m,
    ];

    let mut out = [Vec3::ZERO; 4];
    // x 符号：优先几何（该组胎面中心 x 的符号），判不出退回槽位奇偶。
    // 死区 1.5cm：90gp 这类车的 axle_x 只有 ±0.005，属于噪声级，
    // 硬判会把同侧两轮都判成一边。
    let mut side = [0.0f32; 4];
    for (i, s) in side.iter_mut().enumerate() {
        *s = match split {
            Some(sp) if sp.wheels[i].axle_x < -0.015 => -1.0,
            Some(sp) if sp.wheels[i].axle_x > 0.015 => 1.0,
            _ => {
                if i % 2 == 0 {
                    -1.0
                } else {
                    1.0
                }
            }
        };
    }
    // 每轴必须一左一右：若前轴（0,1）或后轴（2,3）两槽同号，
    // 说明几何没判出可靠左右（或 WheelSplit 配对把同侧并成一轴），
    // 该轴退回槽位奇偶约定——位置集合对称即可，mesh 由 axle_x
    // 偏心修正自校正，左右互换视觉无差别。
    for pair in [(0usize, 1usize), (2usize, 3usize)] {
        if side[pair.0] == side[pair.1] {
            side[pair.0] = -1.0;
            side[pair.1] = 1.0;
        }
    }
    for (i, o) in out.iter_mut().enumerate() {
        *o = Vec3::new(side[i] * half[i], radii[i] - t.body_origin_height_m, zs[i]);
    }
    out
}

/// 渲染实体原点 = 轮轴中心 - 该轮组 primitive 的 x 偏心（`axle_x`）。
///
/// 轮子 mesh 的包围盒中心并不在实体原点（`WheelBlur`/轮辋有几何偏移），
/// 直接把实体放在轮轴上会让 mesh 整体偏出轮拱；减去 `axle_x` 后 mesh
/// 中心正好落在轮轴上。返回 `[FL, FR, RL, RR]` 顺序的实体原点。
pub fn wheel_entity_centers(t: &CarTuning, split: &WheelSplit) -> [Vec3; 4] {
    let axle = wheel_centers_local(t, Some(split));
    let mut out = [Vec3::ZERO; 4];
    for i in 0..4 {
        out[i] = axle[i] - Vec3::new(split.wheels[i].axle_x, 0.0, 0.0);
    }
    out
}

/// 从 CSV 估算**整车**弹簧刚度相对目标的共同缩放系数。
///
/// CSV 的绝对单位不可靠，前后比值更不可靠（逐轴独立 clamp 会让前后刚度比
/// 偏离到 2.33×，直接制造推头/甩尾车）。这里把两轴相对目标值的几何平均
/// 当作整车“偏硬/偏软”的唯一系数，再钳制在 ±40%；前后平衡留给物理目标。
/// 完全没数据时返回 1.0（直接用目标刚度）。
fn spring_stiffness_scale(
    csv_front_n_per_m: Option<f32>,
    target_front: f32,
    csv_rear_n_per_m: Option<f32>,
    target_rear: f32,
) -> f32 {
    let normalized = |csv: Option<f32>, target: f32| {
        csv.filter(|v| *v > 1_000.0 && target > 0.0)
            .map(|v| v / CSV_TO_WHEEL / target)
    };
    let f = normalized(csv_front_n_per_m, target_front);
    let r = normalized(csv_rear_n_per_m, target_rear);
    let scale = match (f, r) {
        (Some(f), Some(r)) => (f * r).sqrt(),
        (Some(x), None) | (None, Some(x)) => x,
        (None, None) => 1.0,
    };
    if scale.is_finite() {
        scale.clamp(0.6, 1.4)
    } else {
        1.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// CSV 里那个 `N/mm` 数不能直接用：全车队隐含 5.6–17.9 Hz。
    /// 缩放后应当落回各车型的合理区间。
    #[test]
    fn csv_springs_are_scaled_into_plausible_range() {
        for hz in [4.2f32, 2.0, 1.25] {
            let corner = 300.0;
            let o = std::f32::consts::TAU * hz;
            let target = o * o * corner;
            // 一台 CSV 刚度是“真实”20 倍的车（实测中位 10 Hz / 目标 2 Hz = 5 倍频率 = 25 倍刚度）
            let csv = target * 25.0;
            let scaled = target * spring_stiffness_scale(Some(csv), target, None, target);
            let implied_hz = (scaled / corner).sqrt() / std::f32::consts::TAU;
            assert!(
                (implied_hz - hz).abs() / hz < 0.5,
                "hz={hz} 缩放后 {implied_hz}"
            );
        }
    }

    #[test]
    fn csv_skew_does_not_change_front_rear_balance() {
        let (tf, tr) = (40_000.0f32, 30_000.0f32);
        // 前 CSV 给 2× 目标、后给 0.5× 目标：几何平均 = 1，不应改变前后平衡。
        let s = spring_stiffness_scale(
            Some(tf * 2.0 * CSV_TO_WHEEL),
            tf,
            Some(tr * 0.5 * CSV_TO_WHEEL),
            tr,
        );
        assert!((s - 1.0).abs() < 1e-4, "scale={s}");
    }

    #[test]
    fn ride_frequency_round_trip() {
        // k = (2πf)²m，反解回来应当仍是 f
        let corner = 300.0;
        let t = AxleTuning::from_ride_frequency(2.0, corner, 0.45, 0.0);
        let f = (t.spring_n_per_m / corner).sqrt() / std::f32::consts::TAU;
        assert!((f - 2.0).abs() < 1e-4, "f={f}");
        assert_eq!(t.damper_critical_ratio, 0.45);
    }

    #[test]
    fn class_boundaries() {
        // 分类 = 质量 + 车长/车高（方程式识别）。轴距不参与。
        // (质量, 轴距, 车长, 车高)
        assert_eq!(CarClass::classify(200.0, 1.8, 1.7, 0.8), CarClass::Formula);
        assert_eq!(
            CarClass::classify(890.0, 2.4, 4.34, 1.57),
            CarClass::Formula
        ); // W196
        assert_eq!(
            CarClass::classify(900.0, 2.0, 4.55, 1.38),
            CarClass::Formula
        ); // F1
        assert_eq!(CarClass::classify(1050.0, 2.15, 3.61, 2.18), CarClass::GT); // Clio（高胖）
        assert_eq!(CarClass::classify(1400.0, 2.6, 4.5, 1.4), CarClass::Touring);
        assert_eq!(CarClass::classify(2450.0, 3.0, 5.4, 4.1), CarClass::Heavy);
    }

    #[test]
    fn formula_is_stiffer_than_truck() {
        let f = CarClass::Formula.priors();
        let t = CarClass::Heavy.priors();
        assert!(f.0 > t.0, "F1 轮频率应高于卡车");
        assert!(f.3 < t.3, "F1 侧倾中心应低于卡车");
    }

    #[test]
    fn aero_balance_defaults_when_missing() {
        assert!((aero_balance(&Mech::default()) - 0.5).abs() < 1e-6);
    }
    #[test]
    fn axle_tuning_hardpoint_serde_round_trip_preserves_fields() {
        use rd3_sim::sim::suspension::{HardpointKind, HardpointSpec};
        let spec = HardpointSpec {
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
        };
        let axle = AxleTuning {
            suspension_tier: SuspensionTier::Hardpoint,
            hardpoint: Some(spec),
            roll_center_explicit: true,
            ..AxleTuning::PRIOR
        };
        let json = serde_json::to_string(&axle).expect("serialize");
        let back: AxleTuning = serde_json::from_str(&json).expect("deserialize");
        assert_eq!(back.suspension_tier, SuspensionTier::Hardpoint);
        assert_eq!(back.hardpoint, Some(spec));
        assert!(back.roll_center_explicit);
    }
}
