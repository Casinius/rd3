//! 逐车车辆配置（`data/vehicles.toml`，唯一运行时数据入口）。
//!
//! 原 `data/prototypes.json`（原型/动力/轮胎）、`tuning.rs` 中的
//! `stock_axles`/`stock_mass`（尺寸/质量）与 `data/suspension.toml`
//! （悬挂组件）已合并到本轮统一文件。嵌入方式与旧 `prototype.rs` 相同：
//! `include_str!` + `OnceLock`，只读资产目录与单元测试都不需要文件系统状态。
//!
//! 优先级：本文件显式写出的字段 > 资产/CSV 测量值 > 车型类别先验。
//! 没写的字段保持 `derive_with_body` 的推导结果，不会被清零。

use std::collections::HashMap;
use std::sync::OnceLock;

use serde::Deserialize;

use crate::sim::suspension::{HardpointKind, HardpointSpec, SuspensionTier};
use crate::sim::{Differential, EngineType};
use crate::tuning::{
    AxleTopology, AxleTuning, SpringKind, validate_axle_tuning, validate_hardpoint_against_vehicle,
};

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleDb {
    pub schema_version: u32,
    #[serde(default)]
    pub cars: HashMap<String, VehicleConfig>,
}

/// 单台车的全部可覆盖配置。所有字段都是 `Option`，只能覆盖显式写出的值。
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleConfig {
    // ---- 原型身份 ----
    #[serde(default)]
    pub prototype: Option<String>,
    #[serde(default)]
    pub year: Option<u16>,
    #[serde(default)]
    pub confidence: Option<String>,
    #[serde(default)]
    pub source: Option<String>,
    // ---- 动力/气动/配重 ----
    #[serde(default)]
    pub peak_torque_nm: Option<f32>,
    #[serde(default)]
    pub gear_ratios: Option<Vec<f32>>,
    pub reverse_ratio: Option<f32>,
    pub auto_shift: Option<bool>,
    #[serde(default, deserialize_with = "read_differential")]
    pub differential: Option<Differential>,
    #[serde(default, deserialize_with = "read_differential")]
    pub front_differential: Option<Differential>,
    #[serde(default, deserialize_with = "read_differential")]
    pub center_differential: Option<Differential>,
    #[serde(default)]
    pub torque_shape: Option<Vec<f32>>,
    #[serde(default)]
    pub front_weight_bias: Option<f32>,
    #[serde(default)]
    pub drag_area_m2: Option<f32>,
    #[serde(default)]
    pub idle_rpm: Option<f32>,
    #[serde(default)]
    pub redline_rpm: Option<f32>,
    // ---- 扭矩曲线合成（缺实测曲线时使用） ----
    /// 发动机类型；缺省 `petrol_na`。
    #[serde(default)]
    pub engine_type: Option<EngineType>,
    /// 缸数（1..=16）；缺省 4。
    #[serde(default)]
    pub engine_cylinders: Option<u8>,
    /// 排量（升）；缺省按缸数 × 机型每缸排量估计。
    #[serde(default)]
    pub engine_displacement_l: Option<f32>,
    /// 峰值扭矩转速（rpm）；缺省用机型先验。
    #[serde(default)]
    pub peak_torque_rpm: Option<f32>,
    /// 牵引力控制开关；缺省 false（关闭）。写 true 为该车开启 TC。
    #[serde(default)]
    pub traction_control: Option<bool>,
    // ---- 底盘几何/质量 ----
    #[serde(default)]
    pub mass_kg: Option<f32>,
    /// 轴距 (m)。
    #[serde(default)]
    pub wheelbase_m: Option<f32>,
    /// 前轴纵向坐标 (m, 前 +Z)。
    #[serde(default)]
    pub axle_front_z_m: Option<f32>,
    /// 后轴纵向坐标 (m, 后 -Z)。
    #[serde(default)]
    pub axle_rear_z_m: Option<f32>,
    /// 前轴半轮距 (m)。
    #[serde(default)]
    pub half_track_front_m: Option<f32>,
    /// 后轴半轮距 (m)。
    #[serde(default)]
    pub half_track_rear_m: Option<f32>,
    // ---- 轮胎 / 悬挂 ----
    #[serde(default)]
    pub tire: Option<VehicleTire>,
    #[serde(default)]
    pub suspension: CarSuspension,
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct VehicleTire {
    pub mu_peak: Option<f32>,
    pub width_m: Option<f32>,
    /// 侧向/纵向峰值附着比（类别默认侧向峰值附着比的逐车覆盖）。
    #[serde(default)]
    pub lat_mu_scale: Option<f32>,
}

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct CarSuspension {
    #[serde(default)]
    pub front: AxleOverride,
    #[serde(default)]
    pub rear: AxleOverride,
}

impl CarSuspension {
    pub fn has_any(&self) -> bool {
        self.front.has_any() || self.rear.has_any()
    }

    /// 是否覆盖了 `spring_n_per_m` / `arb_n_per_m`（用于 provenance 标注）。
    pub fn overrides_spring_or_arb(&self) -> bool {
        self.front.overrides_spring_or_arb() || self.rear.overrides_spring_or_arb()
    }
}

/// 单轴可覆盖字段。全部 `Option`：只能覆盖显式写出的值。
///
/// 标量语义与 [`AxleTuning`] 相同（轮心等效值）；拓扑/弹性元件是枚举字符串：
/// * `topology`：`macpherson` / `double_wishbone` / `multi_link` / `solid_axle` / `rigid`
/// * `spring_kind`：`linear` / `progressive` / `torsion_bar` / `leaf`
#[derive(Debug, Clone, Default, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct AxleOverride {
    /// 连杆拓扑；缺省沿用车型类别先验。
    pub topology: Option<AxleTopology>,
    /// 弹性元件类型；缺省沿用车型类别先验。
    pub spring_kind: Option<SpringKind>,
    pub spring_n_per_m: Option<f32>,
    pub damper_critical_ratio: Option<f32>,
    pub arb_n_per_m: Option<f32>,
    pub camber_gain_per_m: Option<f32>,
    pub roll_center_m: Option<f32>,
    pub bump_steer_per_m: Option<f32>,
    /// 轮心位移 / 弹簧位移（`motion_ratio`）。
    pub motion_ratio: Option<f32>,
    /// 从静平衡起的压缩行程（m）。
    pub bump_travel_m: Option<f32>,
    /// 从静平衡起的回弹行程（m）。
    pub droop_travel_m: Option<f32>,
    /// 静载下轮胎的垂直挠度（m），决定轮胎垂向刚度 `m·g / deflection`。
    pub tire_deflection_m: Option<f32>,
    /// 悬挂精度层级（`linearized` / `hardpoint` / `rigid`）；缺省 `Linearized`。
    pub suspension_tier: Option<SuspensionTier>,
    /// 显式硬点几何（`suspension_tier = "hardpoint"` 时配齐）。
    pub hardpoint: Option<HardpointConfig>,
}

/// 显式硬点几何配置（右轮设计位局部坐标，`[x, y, z]`；`+X` 向右、`+Y` 向上、
/// `+Z` 向前；原点在设计轮心高度截面上，因此设计轮心通常 `[half_track, 0, 0]`，
/// 地面在 `y - tire_radius`）。双叉臂需要 `upper_chassis_front/rear` 与
/// `upper_ball_joint`；麦弗逊需要 `strut_top` 与 `strut_knuckle`。给错 kind 的
/// 字段会在校验时报错而不是静默丢弃。
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct HardpointConfig {
    pub kind: HardpointKind,
    pub wheel_center: [f32; 3],
    pub tire_radius: f32,
    pub lower_chassis_front: [f32; 3],
    pub lower_chassis_rear: [f32; 3],
    pub lower_ball_joint: [f32; 3],
    pub tie_rod_inner: [f32; 3],
    pub tie_rod_outer: [f32; 3],
    pub damper_chassis: [f32; 3],
    pub damper_lower: [f32; 3],
    #[serde(default)]
    pub upper_chassis_front: Option<[f32; 3]>,
    #[serde(default)]
    pub upper_chassis_rear: Option<[f32; 3]>,
    #[serde(default)]
    pub upper_ball_joint: Option<[f32; 3]>,
    #[serde(default)]
    pub strut_top: Option<[f32; 3]>,
    #[serde(default)]
    pub strut_knuckle: Option<[f32; 3]>,
}

impl HardpointConfig {
    /// 严格校验并转换。非法/缺失/与 kind 冲突的字段返回明确错误，而不是静默丢弃。
    pub fn validate(&self) -> Result<HardpointSpec, String> {
        let v = |a: [f32; 3]| glam::Vec3::new(a[0], a[1], a[2]);
        let (upper_chassis_front, upper_chassis_rear, upper_ball_joint) = match self.kind {
            HardpointKind::DoubleWishbone => {
                if self.strut_top.is_some() || self.strut_knuckle.is_some() {
                    return Err(
                        "kind=double_wishbone 不能同时提供 strut_top/strut_knuckle（字段冲突）"
                            .into(),
                    );
                }
                (
                    v(self
                        .upper_chassis_front
                        .ok_or("double_wishbone 缺少 upper_chassis_front")?),
                    v(self
                        .upper_chassis_rear
                        .ok_or("double_wishbone 缺少 upper_chassis_rear")?),
                    v(self
                        .upper_ball_joint
                        .ok_or("double_wishbone 缺少 upper_ball_joint")?),
                )
            }
            HardpointKind::MacPherson => {
                if self.upper_chassis_front.is_some()
                    || self.upper_chassis_rear.is_some()
                    || self.upper_ball_joint.is_some()
                {
                    return Err("kind=macpherson 不能同时提供 upper_* 字段（字段冲突）".into());
                }
                (glam::Vec3::ZERO, glam::Vec3::ZERO, glam::Vec3::ZERO)
            }
        };
        let (strut_top, strut_knuckle) = match self.kind {
            HardpointKind::MacPherson => (
                v(self.strut_top.ok_or("macpherson 缺少 strut_top")?),
                v(self.strut_knuckle.ok_or("macpherson 缺少 strut_knuckle")?),
            ),
            HardpointKind::DoubleWishbone => (glam::Vec3::ZERO, glam::Vec3::ZERO),
        };
        let spec = HardpointSpec {
            kind: self.kind,
            wheel_center: v(self.wheel_center),
            tire_radius: self.tire_radius,
            lower_chassis_front: v(self.lower_chassis_front),
            lower_chassis_rear: v(self.lower_chassis_rear),
            lower_ball_joint: v(self.lower_ball_joint),
            upper_chassis_front,
            upper_chassis_rear,
            upper_ball_joint,
            tie_rod_inner: v(self.tie_rod_inner),
            tie_rod_outer: v(self.tie_rod_outer),
            strut_top,
            strut_knuckle,
            damper_chassis: v(self.damper_chassis),
            damper_lower: v(self.damper_lower),
        };
        if !spec.is_valid() {
            return Err(
                "hardpoint 几何缺失/退化/坐标越界（摆臂轴零长、球头在轴上、减振器端点重合、半径/坐标越界等）"
                    .into(),
            );
        }
        Ok(spec)
    }

    /// 兼容旧返回 Option 的包装；需要错误信息时用 [`Self::validate`]。
    pub fn to_spec(&self) -> Option<HardpointSpec> {
        self.validate().ok()
    }
}

impl AxleOverride {
    pub fn has_any(&self) -> bool {
        self.topology.is_some()
            || self.spring_kind.is_some()
            || self.spring_n_per_m.is_some()
            || self.damper_critical_ratio.is_some()
            || self.arb_n_per_m.is_some()
            || self.camber_gain_per_m.is_some()
            || self.roll_center_m.is_some()
            || self.bump_steer_per_m.is_some()
            || self.motion_ratio.is_some()
            || self.bump_travel_m.is_some()
            || self.droop_travel_m.is_some()
            || self.tire_deflection_m.is_some()
            || self.suspension_tier.is_some()
            || self.hardpoint.is_some()
    }

    pub fn overrides_spring_or_arb(&self) -> bool {
        self.spring_n_per_m.is_some() || self.arb_n_per_m.is_some()
    }

    /// 把显式写出的字段写入已推导的 [`AxleTuning`]。非法硬点几何、字段冲突或
    /// 不兼容 tier/topology 返回错误（不再静默丢弃 hardpoint）。
    pub fn apply_to(&self, axle: &mut AxleTuning) -> Result<(), String> {
        // 先原子地构造新值：任何校验错误都不污染原 axle。
        let mut next = *axle;
        if let Some(v) = self.topology {
            next.topology = v;
        }
        if let Some(v) = self.spring_kind {
            next.spring_kind = v;
        }
        if let Some(v) = self.spring_n_per_m {
            next.spring_n_per_m = v;
        }
        if let Some(v) = self.damper_critical_ratio {
            next.damper_critical_ratio = v;
        }
        if let Some(v) = self.arb_n_per_m {
            next.arb_n_per_m = v;
        }
        if let Some(v) = self.camber_gain_per_m {
            next.camber_gain_per_m = v;
        }
        if let Some(v) = self.roll_center_m {
            next.roll_center_m = v;
            next.roll_center_explicit = true;
        }
        if let Some(v) = self.bump_steer_per_m {
            next.bump_steer_per_m = v;
        }
        if let Some(v) = self.motion_ratio {
            next.motion_ratio = v;
        }
        if let Some(v) = self.bump_travel_m {
            next.bump_travel_m = v;
        }
        if let Some(v) = self.droop_travel_m {
            next.droop_travel_m = v;
        }
        if let Some(v) = self.tire_deflection_m {
            next.tire_deflection_m = v;
        }
        if let Some(v) = self.suspension_tier {
            next.suspension_tier = v;
        }
        if let Some(cfg) = &self.hardpoint {
            next.hardpoint = Some(cfg.validate()?);
        }
        validate_axle_tuning(&next, None, None)?;
        *axle = next;
        Ok(())
    }
}

// 与 car.toml 共用差速器的类型、缺省值和范围校验。
fn read_differential<'de, D: serde::Deserializer<'de>>(
    deserializer: D,
) -> Result<Option<Differential>, D::Error> {
    crate::pack::PackDifferential::deserialize(deserializer)?
        .to_differential(std::path::Path::new("vehicles.toml"), "differential")
        .map(Some)
        .map_err(serde::de::Error::custom)
}

static DB: OnceLock<VehicleDb> = OnceLock::new();

/// 解析并校验 TOML 文本。供内嵌配置和测试共用。
pub fn parse(text: &str) -> Result<VehicleDb, String> {
    let db: VehicleDb = toml::from_str(text).map_err(|e| format!("vehicles.toml 解析失败: {e}"))?;
    validate(&db)?;
    Ok(db)
}

/// 校验全部覆盖值都在物理/数值合理区间内。
pub fn validate(db: &VehicleDb) -> Result<(), String> {
    if db.schema_version != 1 {
        return Err(format!(
            "vehicles.toml schema_version={}，只支持 1",
            db.schema_version
        ));
    }
    let mut errors = Vec::new();
    for (car_id, car) in &db.cars {
        if car_id.is_empty() {
            errors.push("cars 里出现空 car_id".to_string());
            continue;
        }
        check_range(&mut errors, car_id, "mass_kg", car.mass_kg, 120.0, 5000.0);
        check_range(
            &mut errors,
            car_id,
            "front_weight_bias",
            car.front_weight_bias,
            0.05,
            0.95,
        );
        check_range(
            &mut errors,
            car_id,
            "peak_torque_nm",
            car.peak_torque_nm,
            0.1,
            5000.0,
        );
        check_range(
            &mut errors,
            car_id,
            "drag_area_m2",
            car.drag_area_m2,
            0.05,
            5.0,
        );
        check_range(&mut errors, car_id, "idle_rpm", car.idle_rpm, 100.0, 3000.0);
        check_range(
            &mut errors,
            car_id,
            "redline_rpm",
            car.redline_rpm,
            1500.0,
            12000.0,
        );
        if let Some(cyl) = car.engine_cylinders {
            if !(1..=16).contains(&cyl) {
                errors.push(format!(
                    "cars.{car_id}.engine_cylinders={cyl} 超出允许区间 [1, 16]"
                ));
            }
        }
        check_range(
            &mut errors,
            car_id,
            "engine_displacement_l",
            car.engine_displacement_l,
            0.05,
            20.0,
        );
        check_range(
            &mut errors,
            car_id,
            "peak_torque_rpm",
            car.peak_torque_rpm,
            500.0,
            12000.0,
        );
        check_range(
            &mut errors,
            car_id,
            "wheelbase_m",
            car.wheelbase_m,
            0.5,
            8.0,
        );
        check_range(
            &mut errors,
            car_id,
            "axle_front_z_m",
            car.axle_front_z_m,
            -4.0,
            4.0,
        );
        check_range(
            &mut errors,
            car_id,
            "axle_rear_z_m",
            car.axle_rear_z_m,
            -4.0,
            4.0,
        );
        check_range(
            &mut errors,
            car_id,
            "half_track_front_m",
            car.half_track_front_m,
            0.2,
            1.5,
        );
        check_range(
            &mut errors,
            car_id,
            "half_track_rear_m",
            car.half_track_rear_m,
            0.2,
            1.5,
        );

        // 轴距/轴位三件套要么全写，要么都不写（避免半套覆盖导致轴不跨 CG）。
        let axle_fields = [
            car.wheelbase_m.is_some(),
            car.axle_front_z_m.is_some(),
            car.axle_rear_z_m.is_some(),
        ];
        if axle_fields.iter().any(|x| *x) && !axle_fields.iter().all(|x| *x) {
            errors.push(format!(
                "cars.{car_id}: wheelbase_m / axle_front_z_m / axle_rear_z_m 必须同时给出"
            ));
        }
        if let (Some(f), Some(r)) = (car.axle_front_z_m, car.axle_rear_z_m) {
            if f > 0.0 && r < 0.0 && f - r >= 0.5 && f > r && f.is_finite() && r.is_finite() {
                // 合法：前轴在 +Z、后轴在 -Z 且间距合理。
            } else {
                errors.push(format!(
                    "cars.{car_id}: axle_front_z_m={f} / axle_rear_z_m={r} 必须满足前正后负且间距 >= 0.5"
                ));
            }
        }

        check_range(
            &mut errors,
            car_id,
            "reverse_ratio",
            car.reverse_ratio,
            0.3,
            100.0,
        );
        if let Some(ratios) = &car.gear_ratios {
            if ratios.is_empty()
                || ratios
                    .iter()
                    .any(|r| !r.is_finite() || *r < 0.1 || *r > 50.0)
            {
                errors.push(format!("cars.{car_id}.gear_ratios 含非法值或为空"));
            }
        }
        if let Some(shape) = &car.torque_shape {
            if shape.is_empty() || shape.iter().any(|v| !v.is_finite() || *v < 0.0 || *v > 3.0) {
                errors.push(format!("cars.{car_id}.torque_shape 含非法值或为空"));
            }
        }
        if let Some(tire) = &car.tire {
            check_range(&mut errors, car_id, "tire.mu_peak", tire.mu_peak, 0.05, 3.0);
            check_range(&mut errors, car_id, "tire.width_m", tire.width_m, 0.01, 1.0);
            check_range(
                &mut errors,
                car_id,
                "tire.lat_mu_scale",
                tire.lat_mu_scale,
                0.3,
                1.6,
            );
        }

        for (axle_name, axle) in [
            ("front", &car.suspension.front),
            ("rear", &car.suspension.rear),
        ] {
            let prefix = format!("{car_id}.suspension.{axle_name}");
            check_range(
                &mut errors,
                &prefix,
                "spring_n_per_m",
                axle.spring_n_per_m,
                100.0,
                5_000_000.0,
            );
            check_range(
                &mut errors,
                &prefix,
                "damper_critical_ratio",
                axle.damper_critical_ratio,
                0.05,
                1.5,
            );
            check_range(
                &mut errors,
                &prefix,
                "arb_n_per_m",
                axle.arb_n_per_m,
                0.0,
                1_000_000.0,
            );
            check_range(
                &mut errors,
                &prefix,
                "camber_gain_per_m",
                axle.camber_gain_per_m,
                -3.0,
                3.0,
            );
            check_range(
                &mut errors,
                &prefix,
                "roll_center_m",
                axle.roll_center_m,
                -0.5,
                1.0,
            );
            check_range(
                &mut errors,
                &prefix,
                "bump_steer_per_m",
                axle.bump_steer_per_m,
                -0.5,
                0.5,
            );
            check_range(
                &mut errors,
                &prefix,
                "motion_ratio",
                axle.motion_ratio,
                0.2,
                2.0,
            );
            check_range(
                &mut errors,
                &prefix,
                "bump_travel_m",
                axle.bump_travel_m,
                0.0,
                0.5,
            );
            check_range(
                &mut errors,
                &prefix,
                "droop_travel_m",
                axle.droop_travel_m,
                0.0,
                0.5,
            );
            check_range(
                &mut errors,
                &prefix,
                "tire_deflection_m",
                axle.tire_deflection_m,
                0.001,
                0.2,
            );
            if axle.hardpoint.is_some() && axle.suspension_tier != Some(SuspensionTier::Hardpoint) {
                errors.push(format!(
                    "cars.{car_id}.suspension.{axle_name}: 提供了 hardpoint 几何但 suspension_tier 不是 hardpoint"
                ));
            }
            if axle.suspension_tier == Some(SuspensionTier::Hardpoint) {
                if axle.hardpoint.is_none() {
                    errors.push(format!(
                        "cars.{car_id}.suspension.{axle_name}: suspension_tier = hardpoint 需要显式 hardpoint 几何"
                    ));
                }
                if axle.topology.is_none() {
                    errors.push(format!(
                        "cars.{car_id}.suspension.{axle_name}: suspension_tier = hardpoint 需要显式兼容 topology（double_wishbone 或 macpherson）"
                    ));
                }
            }
            if let Some(hp) = &axle.hardpoint {
                match hp.validate() {
                    Ok(spec) => {
                        if let Some(topology) = axle.topology {
                            match (topology, spec.kind) {
                                (AxleTopology::DoubleWishbone, HardpointKind::DoubleWishbone)
                                | (AxleTopology::MacPherson, HardpointKind::MacPherson) => {}
                                _ => errors.push(format!(
                                    "cars.{car_id}.suspension.{axle_name}: topology={topology:?} 与 hardpoint.kind={:?} 不匹配（hardpoint 只支持匹配的 double_wishbone/macpherson；拒绝 multi_link/solid_axle/torsion_beam/rigid）",
                                    spec.kind
                                )),
                            }
                        }
                        let half_track = if axle_name == "front" {
                            car.half_track_front_m
                        } else {
                            car.half_track_rear_m
                        };
                        if let Err(e) = validate_hardpoint_against_vehicle(&spec, half_track, None)
                        {
                            errors.push(format!(
                                "cars.{car_id}.suspension.{axle_name}.hardpoint: {e}"
                            ));
                        }
                    }
                    Err(e) => errors.push(format!(
                        "cars.{car_id}.suspension.{axle_name}.hardpoint: {e}"
                    )),
                }
            }
        }
    }
    if errors.is_empty() {
        Ok(())
    } else {
        Err(errors.join("; "))
    }
}

fn check_range(
    errors: &mut Vec<String>,
    car_id: &str,
    field: &str,
    value: Option<f32>,
    lo: f32,
    hi: f32,
) {
    if let Some(v) = value {
        if !v.is_finite() || v < lo || v > hi {
            errors.push(format!(
                "cars.{car_id}.{field}={v} 超出允许区间 [{lo}, {hi}]"
            ));
        }
    }
}

/// 内嵌配置库（`crates/rd3-vehicle-data/data/vehicles.toml`）。
pub fn db() -> &'static VehicleDb {
    DB.get_or_init(|| {
        parse(include_str!("../data/vehicles.toml")).expect("embedded vehicles.toml must be valid")
    })
}

/// 取某台车的配置；没有条目返回 `None`（全走资产/类别先验）。
pub fn lookup(car_id: &str) -> Option<&'static VehicleConfig> {
    db().cars.get(car_id)
}

/// 取某台车的悬挂覆盖；条目存在但没有任何悬挂字段时返回 `None`。
pub fn suspension_overrides(car_id: &str) -> Option<&'static CarSuspension> {
    lookup(car_id)
        .map(|v| &v.suspension)
        .filter(|s| s.has_any())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_database_is_valid_and_covers_known_cars() {
        let db = db();
        assert_eq!(db.schema_version, 1);
        for id in [
            "goka", "hs2k", "hnsx", "hc06", "doff", "jtra", "msv3", "fpau", "msv4", "45gt",
        ] {
            assert!(db.cars.contains_key(id), "缺少 {id} 条目");
        }
        assert_eq!(
            db.cars["hs2k"].suspension.front.topology,
            Some(AxleTopology::DoubleWishbone)
        );
        assert_eq!(
            db.cars["doff"].suspension.rear.spring_kind,
            Some(SpringKind::Progressive)
        );
        assert_eq!(db.cars["45gt"].mass_kg, Some(829.0));
        assert_eq!(db.cars["hs2k"].wheelbase_m, Some(2.4));
        assert_eq!(db.cars["hs2k"].front_weight_bias, Some(0.49));
        assert_eq!(
            db.cars["goka"].prototype.as_deref(),
            Some("Go Kart Mari Mk 9")
        );
    }

    #[test]
    fn unknown_field_and_bad_values_are_rejected() {
        let unknown = "schema_version = 1\n[cars.\"x\"]\nbanana = 1.0\n";
        assert!(parse(unknown).is_err());
        let range = "schema_version = 1\n[cars.\"x\"]\nmass_kg = 50.0\n";
        assert!(parse(range).is_err());
        let susp_range =
            "schema_version = 1\n[cars.\"x\".suspension.front]\ndamper_critical_ratio = 9.0\n";
        assert!(parse(susp_range).is_err());
        let nan = "schema_version = 1\n[cars.\"x\".suspension.front]\nspring_n_per_m = inf\n";
        assert!(parse(nan).is_err());
        let version = "schema_version = 2\n";
        assert!(parse(version).is_err());
        let partial_axles = "schema_version = 1\n[cars.\"x\"]\nwheelbase_m = 2.4\n";
        assert!(parse(partial_axles).is_err());
        let bad_axle_sign = "schema_version = 1\n[cars.\"x\"]\nwheelbase_m = 2.4\naxle_front_z_m = -1.2\naxle_rear_z_m = 1.2\n";
        assert!(parse(bad_axle_sign).is_err());
        let bad_engine = "schema_version = 1\n[cars.\"x\"]\nengine_cylinders = 0\n";
        assert!(parse(bad_engine).is_err());
        let bad_engine_type = "schema_version = 1\n[cars.\"x\"]\nengine_type = \"electric\"\n";
        assert!(parse(bad_engine_type).is_err());
        let bad_displacement = "schema_version = 1\n[cars.\"x\"]\nengine_displacement_l = -1.0\n";
        assert!(parse(bad_displacement).is_err());
        let tc_default = parse("schema_version = 1\n[cars.\"x\"]\n").unwrap();
        assert_eq!(tc_default.cars["x"].traction_control, None);
        let tc_on = parse("schema_version = 1\n[cars.\"x\"]\ntraction_control = true\n").unwrap();
        assert_eq!(tc_on.cars["x"].traction_control, Some(true));
    }

    #[test]
    fn every_field_applies_to_axle_tuning() {
        let text = r#"
schema_version = 1

[cars."demo"]
prototype = "Demo Car"
year = 2000
peak_torque_nm = 300.0
confidence = "low"
source = "unit test"
mass_kg = 1200.0
front_weight_bias = 0.55
drag_area_m2 = 0.6
gear_ratios = [12.0, 8.0, 5.0]
torque_shape = [0.5, 1.0]
idle_rpm = 800.0
redline_rpm = 7000.0
engine_type = "petrol_turbo"
engine_cylinders = 6
engine_displacement_l = 3.0
peak_torque_rpm = 4500.0
traction_control = true
wheelbase_m = 2.5
axle_front_z_m = 1.25
axle_rear_z_m = -1.25
half_track_front_m = 0.75
half_track_rear_m = 0.76

[cars."demo".tire]
mu_peak = 1.1
width_m = 0.235
lat_mu_scale = 0.95

[cars."demo".suspension.front]
topology = "multi_link"
spring_kind = "progressive"
spring_n_per_m = 31000.0
damper_critical_ratio = 0.55
arb_n_per_m = 4200.0
camber_gain_per_m = 0.65
roll_center_m = 0.12
bump_steer_per_m = 0.04
motion_ratio = 0.88
bump_travel_m = 0.09
droop_travel_m = 0.07
tire_deflection_m = 0.015
"#;
        let parsed = parse(text).expect("valid toml");
        let car = &parsed.cars["demo"];
        assert_eq!(car.mass_kg, Some(1200.0));
        assert_eq!(car.engine_type, Some(EngineType::PetrolTurbo));
        assert_eq!(car.engine_cylinders, Some(6));
        assert_eq!(car.engine_displacement_l, Some(3.0));
        assert_eq!(car.peak_torque_rpm, Some(4500.0));
        assert_eq!(car.traction_control, Some(true));
        assert_eq!(car.wheelbase_m, Some(2.5));
        assert_eq!(car.tire.as_ref().and_then(|t| t.mu_peak), Some(1.1));
        let ov = &car.suspension.front;
        let mut axle = AxleTuning::PRIOR;
        ov.apply_to(&mut axle).unwrap();
        assert_eq!(axle.topology, AxleTopology::MultiLink);
        assert_eq!(axle.spring_kind, SpringKind::Progressive);
        assert_eq!(axle.spring_n_per_m, 31000.0);
        assert_eq!(axle.damper_critical_ratio, 0.55);
        assert_eq!(axle.arb_n_per_m, 4200.0);
        assert_eq!(axle.camber_gain_per_m, 0.65);
        assert_eq!(axle.roll_center_m, 0.12);
        assert_eq!(axle.bump_steer_per_m, 0.04);
        assert_eq!(axle.motion_ratio, 0.88);
        assert_eq!(axle.bump_travel_m, 0.09);
        assert_eq!(axle.droop_travel_m, 0.07);
        assert_eq!(axle.tire_deflection_m, 0.015);
    }

    #[test]
    fn partial_override_leaves_other_fields_untouched() {
        let text = "schema_version = 1\n[cars.\"demo\".suspension.rear]\nroll_center_m = 0.21\n";
        let parsed = parse(text).unwrap();
        let mut axle = AxleTuning::PRIOR;
        parsed.cars["demo"]
            .suspension
            .rear
            .apply_to(&mut axle)
            .unwrap();
        assert_eq!(axle.roll_center_m, 0.21);
        assert_eq!(axle.spring_n_per_m, AxleTuning::PRIOR.spring_n_per_m);
        assert_eq!(axle.topology, AxleTuning::PRIOR.topology);
        // 显式 roll_center 覆盖标记。
        assert!(axle.roll_center_explicit);
    }

    #[test]
    fn suspension_tier_and_hardpoint_config_parse_and_apply() {
        let text = r#"
schema_version = 1

[cars."demo".suspension.front]
topology = "double_wishbone"
suspension_tier = "hardpoint"

[cars."demo".suspension.front.hardpoint]
kind = "double_wishbone"
wheel_center = [0.75, 0.0, 0.0]
tire_radius = 0.32
lower_chassis_front = [0.30, -0.10, 0.15]
lower_chassis_rear = [0.30, -0.10, -0.15]
lower_ball_joint = [0.72, -0.12, 0.0]
tie_rod_inner = [0.52, 0.02, -0.12]
tie_rod_outer = [0.70, 0.03, -0.10]
damper_chassis = [0.32, 0.40, 0.0]
damper_lower = [0.52, -0.10, 0.0]
upper_chassis_front = [0.42, 0.32, 0.12]
upper_chassis_rear = [0.42, 0.32, -0.12]
upper_ball_joint = [0.66, 0.28, 0.0]

[cars."demo".suspension.rear]
suspension_tier = "rigid"
"#;
        let parsed = parse(text).expect("valid hardpoint config");
        let mut front = AxleTuning::PRIOR;
        parsed.cars["demo"]
            .suspension
            .front
            .apply_to(&mut front)
            .unwrap();
        assert_eq!(front.suspension_tier, SuspensionTier::Hardpoint);
        let hp = front.hardpoint.expect("hardpoint spec applied");
        assert_eq!(hp.kind, HardpointKind::DoubleWishbone);
        assert_eq!(hp.tire_radius, 0.32);
        assert!(hp.is_valid());
        let mut rear = AxleTuning::PRIOR;
        parsed.cars["demo"]
            .suspension
            .rear
            .apply_to(&mut rear)
            .unwrap();
        assert_eq!(rear.suspension_tier, SuspensionTier::Rigid);
        assert!(rear.hardpoint.is_none());
        // 缺省仍是 Linearized。
        assert_eq!(
            AxleTuning::PRIOR.suspension_tier,
            SuspensionTier::Linearized
        );

        // hardpoint 层级缺几何 → 校验拒绝。
        let missing =
            "schema_version = 1\n[cars.\"x\".suspension.front]\nsuspension_tier = \"hardpoint\"\n";
        assert!(parse(missing).is_err());
        // 双叉臂缺 upper_* → 校验拒绝。
        let incomplete = r#"
schema_version = 1
[cars."x".suspension.front]
topology = "double_wishbone"
suspension_tier = "hardpoint"
[cars."x".suspension.front.hardpoint]
kind = "double_wishbone"
wheel_center = [0.75, 0.0, 0.0]
tire_radius = 0.32
lower_chassis_front = [0.30, -0.10, 0.15]
lower_chassis_rear = [0.30, -0.10, -0.15]
lower_ball_joint = [0.72, -0.12, 0.0]
tie_rod_inner = [0.52, 0.02, -0.12]
tie_rod_outer = [0.70, 0.03, -0.10]
damper_chassis = [0.32, 0.40, 0.0]
damper_lower = [0.52, -0.10, 0.0]
"#;
        assert!(parse(incomplete).is_err());
    }
    #[test]
    fn invalid_and_conflicting_hardpoint_configs_are_rejected_with_errors() {
        let base_geometry = r#"
wheel_center = [0.75, 0.0, 0.0]
tire_radius = 0.32
lower_chassis_front = [0.30, -0.10, 0.15]
lower_chassis_rear = [0.30, -0.10, -0.15]
lower_ball_joint = [0.72, -0.12, 0.0]
tie_rod_inner = [0.52, 0.02, -0.12]
tie_rod_outer = [0.70, 0.03, -0.10]
damper_chassis = [0.32, 0.40, 0.0]
damper_lower = [0.52, -0.10, 0.0]
upper_chassis_front = [0.42, 0.32, 0.12]
upper_chassis_rear = [0.42, 0.32, -0.12]
upper_ball_joint = [0.66, 0.28, 0.0]
"#;
        let make = |tier_line: &str, topo_line: &str, kind: &str, extra: &str| {
            format!(
                "schema_version = 1\n[cars.\"demo\".suspension.front]\n{topo_line}{tier_line}[cars.\"demo\".suspension.front.hardpoint]\nkind = \"{kind}\"\n{base_geometry}{extra}"
            )
        };
        // 合法基线可解析。
        let valid = make(
            "suspension_tier = \"hardpoint\"\n",
            "topology = \"double_wishbone\"\n",
            "double_wishbone",
            "",
        );
        assert!(parse(&valid).is_ok(), "valid baseline should parse");

        // hardpoint block without tier is no longer silently Linearized.
        let no_tier = make(
            "",
            "topology = \"double_wishbone\"\n",
            "double_wishbone",
            "",
        );
        assert!(parse(&no_tier).is_err());
        // tier hardpoint without explicit compatible topology.
        let no_topo = make(
            "suspension_tier = \"hardpoint\"\n",
            "",
            "double_wishbone",
            "",
        );
        assert!(parse(&no_topo).is_err());
        // mismatched topology/kind and unsupported Hardpoint topologies.
        for topo in [
            "macpherson",
            "multi_link",
            "solid_axle",
            "torsion_beam",
            "rigid",
        ] {
            let bad = make(
                "suspension_tier = \"hardpoint\"\n",
                &format!("topology = \"{topo}\"\n"),
                "double_wishbone",
                "",
            );
            assert!(
                parse(&bad).is_err(),
                "topology {topo} + Hardpoint must reject"
            );
        }
        // 冲突字段：MacPherson 带 upper_*；DoubleWishbone 带 strut_*。
        let mp_conflict = format!(
            "schema_version = 1\n[cars.\"demo\".suspension.front]\ntopology = \"macpherson\"\nsuspension_tier = \"hardpoint\"\n[cars.\"demo\".suspension.front.hardpoint]\nkind = \"macpherson\"\nwheel_center = [0.75, 0.0, 0.0]\ntire_radius = 0.32\nlower_chassis_front = [0.30, -0.10, 0.15]\nlower_chassis_rear = [0.30, -0.10, -0.15]\nlower_ball_joint = [0.72, -0.12, 0.0]\ntie_rod_inner = [0.52, 0.02, -0.12]\ntie_rod_outer = [0.70, 0.03, -0.10]\ndamper_chassis = [0.32, 0.40, 0.0]\ndamper_lower = [0.52, -0.10, 0.0]\nstrut_top = [0.55, 0.62, 0.0]\nstrut_knuckle = [0.68, -0.05, 0.0]\nupper_ball_joint = [0.66, 0.28, 0.0]\n"
        );
        assert!(parse(&mp_conflict).is_err());
        let dw_conflict = make(
            "suspension_tier = \"hardpoint\"\n",
            "topology = \"double_wishbone\"\n",
            "double_wishbone",
            "strut_top = [0.55, 0.62, 0.0]\n",
        );
        assert!(parse(&dw_conflict).is_err());

        // 退化几何：减振器端点重合、球头落在摆臂轴上、坐标越界、半径非法。
        let mutate = |old: &str, new: &str| valid.replace(old, new);
        assert!(
            parse(&mutate(
                "damper_lower = [0.52, -0.10, 0.0]",
                "damper_lower = [0.32, 0.40, 0.0]"
            ))
            .is_err()
        );
        assert!(
            parse(&mutate(
                "lower_ball_joint = [0.72, -0.12, 0.0]",
                "lower_ball_joint = [0.30, -0.10, 0.15]"
            ))
            .is_err()
        );
        assert!(
            parse(&mutate(
                "wheel_center = [0.75, 0.0, 0.0]",
                "wheel_center = [50.0, 0.0, 0.0]"
            ))
            .is_err()
        );
        assert!(parse(&mutate("tire_radius = 0.32", "tire_radius = -1.0")).is_err());

        // 与显式 half_track 不一致。
        let mismatch = format!(
            "schema_version = 1\n[cars.\"demo\"]\nhalf_track_front_m = 0.9\n[cars.\"demo\".suspension.front]\ntopology = \"double_wishbone\"\nsuspension_tier = \"hardpoint\"\n[cars.\"demo\".suspension.front.hardpoint]\nkind = \"double_wishbone\"\n{base_geometry}"
        );
        assert!(parse(&mismatch).is_err());

        // 程序化 apply_to 失败时返回错误且不污染原值。
        let text = format!(
            "schema_version = 1\n[cars.\"demo\".suspension.front]\ntopology = \"double_wishbone\"\nsuspension_tier = \"hardpoint\"\n[cars.\"demo\".suspension.front.hardpoint]\nkind = \"double_wishbone\"\n{base_geometry}"
        );
        let parsed = parse(&text).unwrap();
        let ov = &parsed.cars["demo"].suspension.front;
        let mut axle = AxleTuning::PRIOR;
        assert!(ov.apply_to(&mut axle).is_ok());
        let mut bad = ov.clone();
        if let Some(hp) = &mut bad.hardpoint {
            hp.damper_lower = hp.damper_chassis;
        }
        let before = axle;
        assert!(bad.apply_to(&mut axle).is_err());
        assert_eq!(axle, before);
    }
}
