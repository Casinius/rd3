//! 中性资产包（Asset Pack）：把原始游戏资产解耦成一份自包含、可手工编辑的输入格式。
//!
//! 包根目录必须有 `pack.toml`；车辆与赛道分别由 `car.toml` / `track.toml` 描述，
//! 数据层只读取包内声明的内容，不再依赖原始资产目录结构或游戏文件。
//! 这是开放格式的第一版（`schema_version = 1`）。

use std::f32::consts::TAU;
use std::path::{Component, Path, PathBuf};

use glam::Vec3;
use serde::Deserialize;
use serde::de::DeserializeOwned;

use rd3_sim::sim::{
    DEFAULT_TORQUE_SHAPE_SAMPLES, Differential, DriveLayout, EngineSpec, EngineType, GRAVITY,
    synthesize_torque_shape,
};

use crate::assets::{AssetError, CollisionMesh, Surface, SurfaceTable, TrackData, TrackManifest};
use crate::geom::Bvh;
use crate::resolve::{SpecInputs, assemble_vehicle_spec, downforce_ref_cap_ratio};
use crate::tire_profile::{
    TireClass, TireProfile, TireProvenance, TireSource, class_shape_defaults,
};
use crate::tuning::{
    AxleTuning, CarClass, CarTuning, FieldSource, Provenance, SPRUNG_FRACTION, base_topology,
    camber_gain_prior,
};
use crate::vehicle_config::CarSuspension;

const SCHEMA_VERSION: u32 = 1;

/// 中性资产包的错误。
#[derive(Debug, thiserror::Error)]
pub enum PackError {
    #[error("读取 {path} 失败: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("解析 {path} 失败: {source}")]
    Toml {
        path: PathBuf,
        #[source]
        source: toml::de::Error,
    },
    #[error("资产包 {pack} 中找不到车辆 {car}")]
    CarNotFound { pack: String, car: String },
    #[error("资产包 {pack} 中找不到赛道 {track}")]
    TrackNotFound { pack: String, track: String },
    #[error("资产包无效: {0}")]
    Invalid(String),
    #[error(transparent)]
    Asset(#[from] AssetError),
}

fn check(cond: bool, path: &Path, msg: impl FnOnce() -> String) -> Result<(), PackError> {
    if cond {
        Ok(())
    } else {
        Err(PackError::Invalid(format!("{}: {}", path.display(), msg())))
    }
}

fn check_range(v: f32, lo: f32, hi: f32, path: &Path, what: &str) -> Result<(), PackError> {
    check(v.is_finite() && v >= lo && v <= hi, path, || {
        format!("{what} = {v} 超出允许范围 [{lo}, {hi}]")
    })
}

fn check_finite(v: f32, path: &Path, what: &str) -> Result<(), PackError> {
    check(v.is_finite(), path, || format!("{what} 不是有限数值: {v}"))
}

fn checked_join(base: &Path, rel: &str, what: &str) -> Result<PathBuf, PackError> {
    let p = Path::new(rel);
    if p.is_absolute()
        || p.components().any(|c| {
            matches!(
                c,
                Component::ParentDir | Component::RootDir | Component::Prefix(_)
            )
        })
    {
        return Err(PackError::Invalid(format!(
            "{what} 必须是包内相对路径，不能包含 `..` 或绝对路径: {rel:?}"
        )));
    }
    Ok(base.join(p))
}

fn read_toml<T: DeserializeOwned>(path: &Path) -> Result<T, PackError> {
    let text = std::fs::read_to_string(path).map_err(|source| PackError::Io {
        path: path.to_path_buf(),
        source,
    })?;
    toml::from_str(&text).map_err(|source| PackError::Toml {
        path: path.to_path_buf(),
        source,
    })
}

// ---------------------------------------------------------------------------
// pack.toml
// ---------------------------------------------------------------------------

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct PackManifest {
    schema_version: u32,
    id: String,
    name: String,
    #[serde(default)]
    description: Option<String>,
    #[serde(default)]
    cars: Vec<PackEntry>,
    #[serde(default)]
    tracks: Vec<PackEntry>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
struct PackEntry {
    id: String,
    #[serde(default)]
    dir: Option<String>,
}

/// 已打开的资产包。
#[derive(Debug, Clone)]
pub struct PackRoot {
    root: PathBuf,
    manifest: PackManifest,
}

impl PackRoot {
    /// 判断目录是否是一个资产包（存在 `pack.toml`）。
    pub fn is_pack(root: &Path) -> bool {
        root.join("pack.toml").is_file()
    }

    /// 打开并校验一个资产包。
    pub fn open(root: impl Into<PathBuf>) -> Result<Self, PackError> {
        let root = root.into();
        let manifest_path = root.join("pack.toml");
        let manifest: PackManifest = read_toml(&manifest_path)?;
        check(
            manifest.schema_version == SCHEMA_VERSION,
            &manifest_path,
            || {
                format!(
                    "schema_version = {} 不受支持（当前支持 {SCHEMA_VERSION}）",
                    manifest.schema_version
                )
            },
        )?;
        check(!manifest.id.trim().is_empty(), &manifest_path, || {
            "id 不能为空".into()
        })?;
        check(!manifest.name.trim().is_empty(), &manifest_path, || {
            "name 不能为空".into()
        })?;
        for (kind, entries) in [("车辆", &manifest.cars), ("赛道", &manifest.tracks)] {
            let mut seen = std::collections::HashSet::new();
            for entry in entries {
                validate_id(&entry.id, &manifest_path, kind)?;
                check(seen.insert(entry.id.as_str()), &manifest_path, || {
                    format!("{kind} id 重复: {}", entry.id)
                })?;
            }
        }
        Ok(Self { root, manifest })
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    /// 资产包元信息（`(id, name, description)`）。
    pub fn meta(&self) -> (&str, &str, Option<&str>) {
        (
            &self.manifest.id,
            &self.manifest.name,
            self.manifest.description.as_deref(),
        )
    }

    /// 包中声明的车辆 id 列表。
    pub fn car_ids(&self) -> impl Iterator<Item = &str> {
        self.manifest.cars.iter().map(|e| e.id.as_str())
    }

    /// 包中声明的赛道 id 列表。
    pub fn track_ids(&self) -> impl Iterator<Item = &str> {
        self.manifest.tracks.iter().map(|e| e.id.as_str())
    }

    fn car_entry(&self, car_id: &str) -> Result<&PackEntry, PackError> {
        self.manifest
            .cars
            .iter()
            .find(|e| e.id == car_id)
            .ok_or_else(|| PackError::CarNotFound {
                pack: self.manifest.id.clone(),
                car: car_id.to_string(),
            })
    }

    fn track_entry(&self, track_id: &str) -> Result<&PackEntry, PackError> {
        self.manifest
            .tracks
            .iter()
            .find(|e| e.id == track_id)
            .ok_or_else(|| PackError::TrackNotFound {
                pack: self.manifest.id.clone(),
                track: track_id.to_string(),
            })
    }

    /// 解析车辆的标定（[`CarTuning`]），保留类别先验 + 显式覆盖的来源标记。
    pub fn car_tuning(&self, car_id: &str) -> Result<CarTuning, PackError> {
        let entry = self.car_entry(car_id)?;
        let dir_rel = entry
            .dir
            .clone()
            .unwrap_or_else(|| format!("cars/{}", entry.id));
        let dir = checked_join(&self.root, &dir_rel, "车辆目录")?;
        let path = dir.join("car.toml");
        let m: CarManifest = read_toml(&path)?;
        build_tuning(&path, &entry.id, &m)
    }

    /// 解析车辆为 `(VehicleSpec, TireProfile)`。
    pub fn car_spec(
        &self,
        car_id: &str,
    ) -> Result<(rd3_sim::sim::VehicleSpec, TireProfile), PackError> {
        let entry = self.car_entry(car_id)?;
        let dir_rel = entry
            .dir
            .clone()
            .unwrap_or_else(|| format!("cars/{}", entry.id));
        let dir = checked_join(&self.root, &dir_rel, "车辆目录")?;
        let path = dir.join("car.toml");
        let m: CarManifest = read_toml(&path)?;
        build_spec(&path, &entry.id, &m)
    }

    /// 解析车辆为可直接仿真的 [`rd3_sim::sim::Vehicle`]。
    pub fn car(&self, car_id: &str) -> Result<rd3_sim::sim::Vehicle, PackError> {
        let (spec, profile) = self.car_spec(car_id)?;
        Ok(rd3_sim::sim::Vehicle::new(spec, profile))
    }

    /// 加载包内赛道为 [`TrackData`]。
    pub fn track(&self, track_id: &str) -> Result<TrackData, PackError> {
        load_track(&self.root, self.track_entry(track_id)?)
    }

    /// 可选视觉模型：车辆目录下的 `model.glb`（约定文件名）。
    /// 找不到车辆返回 [`PackError::CarNotFound`]；车辆存在但没有模型返回 `Ok(None)`。
    pub fn car_model_path(&self, car_id: &str) -> Result<Option<PathBuf>, PackError> {
        let entry = self.car_entry(car_id)?;
        let dir_rel = entry
            .dir
            .clone()
            .unwrap_or_else(|| format!("cars/{}", entry.id));
        let dir = checked_join(&self.root, &dir_rel, "车辆目录")?;
        let path = dir.join("model.glb");
        Ok(path.is_file().then_some(path))
    }

    /// 视觉模型相对仿真质心的垂直偏移（米）。
    ///
    /// GLB 原点位于离地 `body_origin_height_m` 的水平面，而仿真快照的
    /// `position` 是质心；渲染根节点应放在 `position - UP * body_drop`。
    pub fn car_body_drop(&self, car_id: &str) -> Result<f32, PackError> {
        let tuning = self.car_tuning(car_id)?;
        Ok((tuning.cog_height_m - tuning.body_origin_height_m).max(0.0))
    }
}

fn validate_id(id: &str, path: &Path, kind: &str) -> Result<(), PackError> {
    check(
        !id.is_empty()
            && id
                .chars()
                .all(|c| c.is_ascii_alphanumeric() || c == '_' || c == '-'),
        path,
        || format!("{kind} id 只能包含字母、数字、下划线和连字符: {id:?}"),
    )
}

// ---------------------------------------------------------------------------
// car.toml
// ---------------------------------------------------------------------------

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct CarManifest {
    #[serde(default)]
    name: Option<String>,
    mass_kg: f32,
    wheelbase_m: f32,
    half_track_front_m: f32,
    half_track_rear_m: f32,
    #[serde(default)]
    axle_front_z_m: Option<f32>,
    #[serde(default)]
    axle_rear_z_m: Option<f32>,
    wheel_radius_front_m: f32,
    wheel_width_front_m: f32,
    #[serde(default)]
    wheel_radius_rear_m: Option<f32>,
    #[serde(default)]
    wheel_width_rear_m: Option<f32>,
    cog_height_m: f32,
    #[serde(default)]
    cg_z_m: Option<f32>,
    #[serde(default)]
    body_origin_height_m: Option<f32>,
    #[serde(default)]
    class: Option<PackClass>,
    #[serde(default)]
    body_dims_m: Option<[f32; 3]>,
    #[serde(default)]
    tire_shoulder_radius_front_m: Option<f32>,
    #[serde(default)]
    tire_shoulder_radius_rear_m: Option<f32>,
    #[serde(default)]
    steering: SteeringManifest,
    #[serde(default)]
    alignment: AlignmentManifest,
    drivetrain: DrivetrainManifest,
    engine: EngineManifest,
    aero: AeroManifest,
    #[serde(default)]
    suspension: CarSuspension,
    #[serde(default)]
    tire: TireManifest,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum PackClass {
    Formula,
    Gt,
    Touring,
    Heavy,
}

impl PackClass {
    fn into_car_class(self) -> CarClass {
        match self {
            PackClass::Formula => CarClass::Formula,
            PackClass::Gt => CarClass::GT,
            PackClass::Touring => CarClass::Touring,
            PackClass::Heavy => CarClass::Heavy,
        }
    }
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct SteeringManifest {
    #[serde(default)]
    max_steer_deg: Option<f32>,
    #[serde(default)]
    ackermann_factor: Option<f32>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct AlignmentManifest {
    #[serde(default)]
    camber_front_deg: Option<f32>,
    #[serde(default)]
    camber_rear_deg: Option<f32>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct DrivetrainManifest {
    #[serde(default)]
    layout: Option<PackDriveLayout>,
    gear_ratios: Vec<f32>,
    #[serde(default)]
    reverse_ratio: Option<f32>,
    #[serde(default)]
    auto_shift: bool,
    #[serde(default)]
    differential: Option<PackDifferential>,
    #[serde(default)]
    front_differential: Option<PackDifferential>,
    #[serde(default)]
    center_differential: Option<PackDifferential>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum PackDriveLayout {
    Fwd,
    Rwd,
    Awd,
}

impl PackDriveLayout {
    fn into_drive(self) -> DriveLayout {
        match self {
            PackDriveLayout::Fwd => DriveLayout::Front,
            PackDriveLayout::Rwd => DriveLayout::Rear,
            PackDriveLayout::Awd => DriveLayout::All,
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
pub(crate) struct PackDifferential {
    kind: PackDiffKind,
    #[serde(default)]
    lock_ratio: Option<f32>,
    #[serde(default)]
    preload_nm: Option<f32>,
    #[serde(default)]
    front_bias: Option<f32>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum PackDiffKind {
    Open,
    Lsd,
    Locked,
    FixedSplit,
}

impl PackDifferential {
    pub(crate) fn to_differential(
        &self,
        path: &Path,
        field: &str,
    ) -> Result<Differential, PackError> {
        match self.kind {
            PackDiffKind::Open => Ok(Differential::Open),
            PackDiffKind::Lsd => {
                let lock_ratio = self.lock_ratio.unwrap_or(0.4);
                let preload_nm = self.preload_nm.unwrap_or(25.0);
                check_range(lock_ratio, 0.0, 1.0, path, &format!("{field}.lock_ratio"))?;
                check_range(
                    preload_nm,
                    0.0,
                    5000.0,
                    path,
                    &format!("{field}.preload_nm"),
                )?;
                if let Some(front_bias) = self.front_bias {
                    check_range(front_bias, 0.0, 1.0, path, &format!("{field}.front_bias"))?;
                    Ok(Differential::BiasedLimitedSlip {
                        front_bias,
                        lock_ratio,
                        preload_nm,
                    })
                } else {
                    Ok(Differential::LimitedSlip {
                        lock_ratio,
                        preload_nm,
                    })
                }
            }
            PackDiffKind::Locked => Ok(Differential::Locked),
            PackDiffKind::FixedSplit => {
                let front_bias = self.front_bias.unwrap_or(0.5);
                check_range(front_bias, 0.0, 1.0, path, &format!("{field}.front_bias"))?;
                Ok(Differential::FixedSplit { front_bias })
            }
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct EngineManifest {
    idle_rpm: f32,
    redline_rpm: f32,
    peak_torque_nm: f32,
    #[serde(default)]
    torque_curve: Option<Vec<f32>>,
    #[serde(default)]
    traction_control: bool,
    #[serde(default)]
    cylinders: Option<u8>,
    #[serde(default)]
    engine_type: Option<PackEngineType>,
    #[serde(default)]
    displacement_l: Option<f32>,
    #[serde(default)]
    peak_torque_rpm: Option<f32>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum PackEngineType {
    PetrolNa,
    PetrolTurbo,
    PetrolSupercharged,
    DieselNa,
    DieselTurbo,
    Rotary,
    TwoStroke,
}

impl PackEngineType {
    fn into_engine_type(self) -> EngineType {
        match self {
            PackEngineType::PetrolNa => EngineType::PetrolNa,
            PackEngineType::PetrolTurbo => EngineType::PetrolTurbo,
            PackEngineType::PetrolSupercharged => EngineType::PetrolSupercharged,
            PackEngineType::DieselNa => EngineType::DieselNa,
            PackEngineType::DieselTurbo => EngineType::DieselTurbo,
            PackEngineType::Rotary => EngineType::Rotary,
            PackEngineType::TwoStroke => EngineType::TwoStroke,
        }
    }
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct AeroManifest {
    drag_area_m2: f32,
    #[serde(default)]
    downforce_front_n: Option<f32>,
    #[serde(default)]
    downforce_rear_n: Option<f32>,
    #[serde(default)]
    downforce_max_n: Option<f32>,
}

#[derive(Debug, Default, Deserialize)]
#[serde(deny_unknown_fields)]
struct TireManifest {
    #[serde(default)]
    class: Option<PackTireClass>,
    #[serde(default)]
    mu_peak: Option<f32>,
    /// 胎面宽度（m）。缺省沿用 `wheel_width_front_m`（baked 转换里部分车型的
    /// 轮胎规格宽度与几何量出的轮宽不同，用此字段保持与旧解析一致）。
    #[serde(default)]
    width_m: Option<f32>,
    #[serde(default)]
    aspect_ratio: Option<f32>,
    #[serde(default)]
    brush_stiffness_long: Option<f32>,
    #[serde(default)]
    brush_stiffness_lat: Option<f32>,
    #[serde(default)]
    relaxation_length_long_m: Option<f32>,
    #[serde(default)]
    relaxation_length_lat_m: Option<f32>,
    #[serde(default)]
    lat_mu_scale: Option<f32>,
    #[serde(default)]
    load_sensitivity: Option<f32>,
    #[serde(default)]
    camber_thrust_coeff: Option<f32>,
    #[serde(default)]
    camber_gain: Option<f32>,
    #[serde(default)]
    spec_note: Option<String>,
}

#[derive(Debug, Clone, Copy, Deserialize)]
#[serde(rename_all = "snake_case")]
enum PackTireClass {
    Slick,
    SemiSlick,
    PerformanceStreet,
    Street,
    Rally,
    OffRoad,
    Small,
}

impl PackTireClass {
    fn into_tire_class(self) -> TireClass {
        match self {
            PackTireClass::Slick => TireClass::Slick,
            PackTireClass::SemiSlick => TireClass::SemiSlick,
            PackTireClass::PerformanceStreet => TireClass::PerformanceStreet,
            PackTireClass::Street => TireClass::Street,
            PackTireClass::Rally => TireClass::Rally,
            PackTireClass::OffRoad => TireClass::OffRoad,
            PackTireClass::Small => TireClass::Small,
        }
    }
}

impl CarManifest {
    fn tire_class_default(&self, class: CarClass) -> TireClass {
        match class {
            CarClass::Formula => TireClass::Slick,
            CarClass::GT => TireClass::SemiSlick,
            CarClass::Touring => TireClass::PerformanceStreet,
            CarClass::Heavy => TireClass::Street,
        }
    }
}

fn build_tuning(path: &Path, car_id: &str, m: &CarManifest) -> Result<CarTuning, PackError> {
    // --- 质量与几何 ---
    check_range(m.mass_kg, 80.0, 5000.0, path, "mass_kg")?;
    check_range(m.wheelbase_m, 1.2, 7.0, path, "wheelbase_m")?;
    check_range(m.half_track_front_m, 0.3, 2.0, path, "half_track_front_m")?;
    check_range(m.half_track_rear_m, 0.3, 2.0, path, "half_track_rear_m")?;

    let (front_z, rear_z) = match (m.axle_front_z_m, m.axle_rear_z_m) {
        (Some(f), Some(r)) => (f, r),
        (Some(f), None) => (f, f - m.wheelbase_m),
        (None, Some(r)) => (r + m.wheelbase_m, r),
        (None, None) => (m.wheelbase_m * 0.5, -m.wheelbase_m * 0.5),
    };
    check_finite(front_z, path, "axle_front_z_m")?;
    check_finite(rear_z, path, "axle_rear_z_m")?;
    check(front_z > rear_z, path, || {
        format!("前轴 z ({front_z}) 必须大于后轴 z ({rear_z})")
    })?;

    let radius_f = m.wheel_radius_front_m;
    let width_f = m.wheel_width_front_m;
    let radius_r = m.wheel_radius_rear_m.unwrap_or(radius_f);
    let width_r = m.wheel_width_rear_m.unwrap_or(width_f);
    check_range(radius_f, 0.10, 1.5, path, "wheel_radius_front_m")?;
    check_range(radius_r, 0.10, 1.5, path, "wheel_radius_rear_m")?;
    check_range(width_f, 0.05, 2.0, path, "wheel_width_front_m")?;
    check_range(width_r, 0.05, 2.0, path, "wheel_width_rear_m")?;

    check_range(m.cog_height_m, 0.15, 2.5, path, "cog_height_m")?;
    let cg_z = m.cg_z_m.unwrap_or(0.0);
    check_finite(cg_z, path, "cg_z_m")?;
    check(cg_z > rear_z && cg_z < front_z, path, || {
        format!("cg_z_m = {cg_z} 必须落在前后轴之间 ({rear_z}, {front_z})")
    })?;
    let body_origin_height = m
        .body_origin_height_m
        .unwrap_or_else(|| (m.cog_height_m - 0.30).max(0.0));
    check_range(body_origin_height, 0.0, 2.0, path, "body_origin_height_m")?;

    if let Some(d) = m.body_dims_m {
        for (name, v) in ["半宽", "车长", "车高"].iter().zip(d.iter()) {
            check_range(*v, 0.05, 20.0, path, &format!("body_dims_m.{name}"))?;
        }
    }

    let class = m.class.map(PackClass::into_car_class).unwrap_or_else(|| {
        let (len, height) = match m.body_dims_m {
            Some(d) => (d[1], d[2]),
            None => (m.wheelbase_m * 1.8, 1.2),
        };
        CarClass::classify(m.mass_kg, m.wheelbase_m, len, height)
    });

    // --- 轮距 / 转向 / 外倾 ---
    let max_steer_deg = m.steering.max_steer_deg.unwrap_or(30.0);
    check_range(max_steer_deg, 5.0, 45.0, path, "steering.max_steer_deg")?;
    let ackermann = m.steering.ackermann_factor.unwrap_or(match class {
        CarClass::Formula => 0.85,
        CarClass::GT => 0.55,
        CarClass::Touring => 0.6,
        CarClass::Heavy => 0.5,
    });
    check_range(ackermann, 0.0, 1.5, path, "steering.ackermann_factor")?;

    let camber_front_deg = m.alignment.camber_front_deg.unwrap_or(0.0);
    let camber_rear_deg = m.alignment.camber_rear_deg.unwrap_or(0.0);
    check_range(
        camber_front_deg,
        -12.0,
        12.0,
        path,
        "alignment.camber_front_deg",
    )?;
    check_range(
        camber_rear_deg,
        -12.0,
        12.0,
        path,
        "alignment.camber_rear_deg",
    )?;

    // --- 标定：类别先验 + car.toml 的 suspension 覆盖 ---
    let (f_hz, r_hz, ratio, rc, _camber_prior, bump_steer) = class.priors();
    let (bump, droop, motion, tire_defl) = class.dynamics();
    let spring_kind = class.spring_kind();
    let topo_front = base_topology(class, true);
    let topo_rear = base_topology(class, false);
    let camber_front = camber_gain_prior(topo_front);
    let camber_rear = camber_gain_prior(topo_rear) * 0.9;
    let sprung = m.mass_kg * SPRUNG_FRACTION;
    let front_bias = ((cg_z - rear_z) / (front_z - rear_z)).clamp(0.2, 0.8);
    let corner_front = sprung * front_bias / 2.0;
    let corner_rear = sprung * (1.0 - front_bias) / 2.0;

    let mut front = AxleTuning {
        spring_n_per_m: (TAU * f_hz).powi(2) * corner_front,
        damper_critical_ratio: ratio,
        arb_n_per_m: 0.0,
        camber_gain_per_m: camber_front,
        roll_center_m: rc,
        bump_steer_per_m: bump_steer,
        topology: topo_front,
        spring_kind,
        motion_ratio: motion,
        bump_travel_m: bump,
        droop_travel_m: droop,
        tire_deflection_m: tire_defl,
        ..AxleTuning::PRIOR
    };
    let mut rear = AxleTuning {
        spring_n_per_m: (TAU * r_hz).powi(2) * corner_rear,
        damper_critical_ratio: ratio * 1.05,
        arb_n_per_m: 0.0,
        camber_gain_per_m: camber_rear,
        roll_center_m: rc + 0.02,
        bump_steer_per_m: 0.0,
        topology: topo_rear,
        spring_kind,
        motion_ratio: motion,
        bump_travel_m: bump,
        droop_travel_m: droop,
        tire_deflection_m: tire_defl,
        ..AxleTuning::PRIOR
    };
    m.suspension
        .front
        .apply_to(&mut front)
        .map_err(|e| PackError::Invalid(format!("{}: suspension.front: {e}", path.display())))?;
    m.suspension
        .rear
        .apply_to(&mut rear)
        .map_err(|e| PackError::Invalid(format!("{}: suspension.rear: {e}", path.display())))?;

    let provenance = Provenance {
        wheel_radius: FieldSource::Override,
        mass_and_dims: FieldSource::Override,
        spring_and_arb: if m.suspension.overrides_spring_or_arb() {
            FieldSource::Override
        } else {
            FieldSource::Derived
        },
        damper_camber_roll: if m.suspension.has_any() {
            FieldSource::Override
        } else {
            FieldSource::Prior
        },
        cog_height: FieldSource::Override,
    };

    let _ = &m.name;
    Ok(CarTuning {
        car_id: car_id.to_string(),
        class,
        mass_kg: m.mass_kg,
        wheelbase_m: m.wheelbase_m,
        axle_front_z_m: Some(front_z),
        axle_rear_z_m: Some(rear_z),
        half_track_front_m: m.half_track_front_m,
        half_track_rear_m: m.half_track_rear_m,
        wheel_radius_front_m: radius_f,
        wheel_width_front_m: width_f,
        wheel_radius_rear_m: radius_r,
        wheel_width_rear_m: width_r,
        cog_height_m: m.cog_height_m,
        cg_z_m: cg_z,
        body_origin_height_m: body_origin_height,
        front,
        rear,
        csv: Default::default(),
        provenance,
    })
}

fn build_spec(
    path: &Path,
    car_id: &str,
    m: &CarManifest,
) -> Result<(rd3_sim::sim::VehicleSpec, TireProfile), PackError> {
    let tuning = build_tuning(path, car_id, m)?;
    let class = tuning.class;
    let max_steer_deg = m.steering.max_steer_deg.unwrap_or(30.0);
    let ackermann = m.steering.ackermann_factor.unwrap_or(match class {
        CarClass::Formula => 0.85,
        CarClass::GT => 0.55,
        CarClass::Touring => 0.6,
        CarClass::Heavy => 0.5,
    });
    let camber_front_deg = m.alignment.camber_front_deg.unwrap_or(0.0);
    let camber_rear_deg = m.alignment.camber_rear_deg.unwrap_or(0.0);

    // --- 传动 ---
    let drive = m
        .drivetrain
        .layout
        .unwrap_or(PackDriveLayout::Rwd)
        .into_drive();
    check(
        !m.drivetrain.gear_ratios.is_empty() && m.drivetrain.gear_ratios.len() <= 12,
        path,
        || {
            format!(
                "drivetrain.gear_ratios 需要 1..=12 个档位，当前 {}",
                m.drivetrain.gear_ratios.len()
            )
        },
    )?;
    for (i, r) in m.drivetrain.gear_ratios.iter().enumerate() {
        check_range(
            *r,
            0.3,
            100.0,
            path,
            &format!("drivetrain.gear_ratios[{i}]"),
        )?;
    }
    // car.toml 写"发动机转几圈 / 轮转一圈"的正向总减速比；仿真层存反比。
    let gear_ratios: Vec<f32> = m.drivetrain.gear_ratios.iter().map(|r| 1.0 / r).collect();
    let reverse_forward = m
        .drivetrain
        .reverse_ratio
        .unwrap_or(m.drivetrain.gear_ratios[0]);
    check_range(
        reverse_forward,
        0.3,
        100.0,
        path,
        "drivetrain.reverse_ratio",
    )?;
    let reverse_ratio_inverse = 1.0 / reverse_forward;

    let axle_differential = match &m.drivetrain.differential {
        Some(d) => d.to_differential(path, "drivetrain.differential")?,
        None => match class {
            CarClass::Formula | CarClass::GT => Differential::LimitedSlip {
                lock_ratio: 0.4,
                preload_nm: 25.0,
            },
            CarClass::Touring | CarClass::Heavy => Differential::Open,
        },
    };
    let front_differential = if let Some(d) = &m.drivetrain.front_differential {
        check(drive == DriveLayout::All, path, || {
            "非四驱车不能设置 drivetrain.front_differential".into()
        })?;
        Some(d.to_differential(path, "drivetrain.front_differential")?)
    } else {
        None
    };
    let center_differential = if drive == DriveLayout::All {
        Some(match &m.drivetrain.center_differential {
            Some(d) => d.to_differential(path, "drivetrain.center_differential")?,
            None => Differential::Open,
        })
    } else {
        check(m.drivetrain.center_differential.is_none(), path, || {
            "非四驱车不能设置 drivetrain.center_differential".into()
        })?;
        None
    };

    // --- 发动机 ---
    check_range(m.engine.idle_rpm, 200.0, 6000.0, path, "engine.idle_rpm")?;
    check_range(
        m.engine.redline_rpm,
        1000.0,
        20000.0,
        path,
        "engine.redline_rpm",
    )?;
    check(m.engine.redline_rpm > m.engine.idle_rpm, path, || {
        "engine.redline_rpm 必须大于 idle_rpm".into()
    })?;
    check_range(
        m.engine.peak_torque_nm,
        1.0,
        5000.0,
        path,
        "engine.peak_torque_nm",
    )?;
    let idle_rad_s = m.engine.idle_rpm * TAU / 60.0;
    let redline_rad_s = m.engine.redline_rpm * TAU / 60.0;
    let torque_shape = match &m.engine.torque_curve {
        Some(curve) => {
            check(curve.len() >= 2 && curve.len() <= 256, path, || {
                format!(
                    "engine.torque_curve 需要 2..=256 个采样点，当前 {}",
                    curve.len()
                )
            })?;
            for (i, v) in curve.iter().enumerate() {
                check(*v >= 0.0, path, || {
                    format!("engine.torque_curve[{i}] 不能为负: {v}")
                })?;
                check_finite(*v, path, &format!("engine.torque_curve[{i}]"))?;
            }
            let max = curve.iter().copied().fold(0.0f32, f32::max);
            check(max > 0.0, path, || "engine.torque_curve 全为 0".into())?;
            curve.iter().map(|v| v / max).collect()
        }
        None => {
            let cylinders = m.engine.cylinders.unwrap_or(4);
            check_range(cylinders as f32, 1.0, 16.0, path, "engine.cylinders")?;
            if let Some(d) = m.engine.displacement_l {
                check_range(d, 0.05, 20.0, path, "engine.displacement_l")?;
            }
            let engine = EngineSpec {
                cylinders,
                engine_type: m
                    .engine
                    .engine_type
                    .map(PackEngineType::into_engine_type)
                    .unwrap_or(EngineType::PetrolNa),
                displacement_l: m.engine.displacement_l,
                idle_rpm: m.engine.idle_rpm,
                redline_rpm: m.engine.redline_rpm,
                peak_torque_rpm: m.engine.peak_torque_rpm,
                peak_torque_nm: Some(m.engine.peak_torque_nm),
            };
            synthesize_torque_shape(&engine, DEFAULT_TORQUE_SHAPE_SAMPLES)
        }
    };

    // --- 气动 ---
    check_range(m.aero.drag_area_m2, 0.05, 5.0, path, "aero.drag_area_m2")?;
    let downforce_front = m.aero.downforce_front_n.unwrap_or(0.0);
    let downforce_rear = m.aero.downforce_rear_n.unwrap_or(0.0);
    check_range(
        downforce_front,
        0.0,
        50000.0,
        path,
        "aero.downforce_front_n",
    )?;
    check_range(downforce_rear, 0.0, 50000.0, path, "aero.downforce_rear_n")?;
    let downforce_cap_default = downforce_ref_cap_ratio(class) * m.mass_kg * GRAVITY;
    let downforce_max_n = m.aero.downforce_max_n.unwrap_or(downforce_cap_default);
    check_range(downforce_max_n, 1.0, 50000.0, path, "aero.downforce_max_n")?;
    let total = downforce_front + downforce_rear;
    let scale = if total > downforce_max_n {
        downforce_max_n / total
    } else {
        1.0
    };
    let downforce_front = downforce_front * scale;
    let downforce_rear = downforce_rear * scale;

    // --- 轮胎 ---
    let tire_class = m
        .tire
        .class
        .map(PackTireClass::into_tire_class)
        .unwrap_or_else(|| m.tire_class_default(class));
    let (
        def_mu,
        def_cx,
        def_cy,
        def_rl,
        def_rlat,
        def_load,
        def_lat_mu,
        def_camber_gain,
        def_camber_thrust,
    ) = class_shape_defaults(tire_class);
    let mu_peak = m.tire.mu_peak.unwrap_or(def_mu);
    let tire_width_m = m.tire.width_m.unwrap_or(tuning.wheel_width_front_m);
    check_range(tire_width_m, 0.05, 2.0, path, "tire.width_m")?;
    let aspect_ratio = m.tire.aspect_ratio.unwrap_or(0.5);
    let cx = m.tire.brush_stiffness_long.unwrap_or(def_cx);
    let cy = m.tire.brush_stiffness_lat.unwrap_or(def_cy);
    let relax_long = m.tire.relaxation_length_long_m.unwrap_or(def_rl);
    let relax_lat = m.tire.relaxation_length_lat_m.unwrap_or(def_rlat);
    let lat_mu_scale = m.tire.lat_mu_scale.unwrap_or(def_lat_mu);
    let load_sensitivity = m.tire.load_sensitivity.unwrap_or(def_load);
    let camber_thrust = m.tire.camber_thrust_coeff.unwrap_or(def_camber_thrust);
    let camber_gain = m.tire.camber_gain.unwrap_or(def_camber_gain);
    check_range(mu_peak, 0.1, 3.0, path, "tire.mu_peak")?;
    check_range(aspect_ratio, 0.1, 1.2, path, "tire.aspect_ratio")?;
    check_range(cx, 1.0, 30.0, path, "tire.brush_stiffness_long")?;
    check_range(cy, 1.0, 30.0, path, "tire.brush_stiffness_lat")?;
    check_range(relax_long, 0.0, 1.5, path, "tire.relaxation_length_long_m")?;
    check_range(relax_lat, 0.0, 1.5, path, "tire.relaxation_length_lat_m")?;
    check_range(lat_mu_scale, 0.2, 1.5, path, "tire.lat_mu_scale")?;
    check_range(load_sensitivity, 0.0, 1.0, path, "tire.load_sensitivity")?;
    check_range(camber_thrust, 0.0, 2.0, path, "tire.camber_thrust_coeff")?;
    check_range(camber_gain, 0.0, 3.0, path, "tire.camber_gain")?;
    let shape_overridden = m.tire.mu_peak.is_some()
        || m.tire.width_m.is_some()
        || m.tire.aspect_ratio.is_some()
        || m.tire.brush_stiffness_long.is_some()
        || m.tire.brush_stiffness_lat.is_some()
        || m.tire.relaxation_length_long_m.is_some()
        || m.tire.relaxation_length_lat_m.is_some()
        || m.tire.lat_mu_scale.is_some()
        || m.tire.load_sensitivity.is_some()
        || m.tire.camber_thrust_coeff.is_some()
        || m.tire.camber_gain.is_some();
    let spec_note: &'static str = match &m.tire.spec_note {
        Some(note) => Box::leak(note.clone().into_boxed_str()),
        None => match tire_class {
            TireClass::Slick => "neutral pack tire (slick)",
            TireClass::SemiSlick => "neutral pack tire (semi_slick)",
            TireClass::PerformanceStreet => "neutral pack tire (performance_street)",
            TireClass::Street => "neutral pack tire (street)",
            TireClass::Rally => "neutral pack tire (rally)",
            TireClass::OffRoad => "neutral pack tire (off_road)",
            TireClass::Small => "neutral pack tire (small)",
        },
    };
    let profile = TireProfile {
        radius_m: tuning.wheel_radius_front_m,
        width_m: tire_width_m,
        aspect_ratio,
        class: tire_class,
        mu_peak,
        brush_stiffness_long: cx,
        brush_stiffness_lat: cy,
        relaxation_length_long_m: relax_long,
        relaxation_length_lat_m: relax_lat,
        lat_mu_scale,
        load_sensitivity,
        camber_thrust_coeff: camber_thrust,
        camber_gain,
        provenance: TireProvenance {
            geometry: TireSource::Measured,
            class: if m.tire.class.is_some() {
                TireSource::Spec
            } else {
                TireSource::Class
            },
            shape: if shape_overridden {
                TireSource::Spec
            } else {
                TireSource::Class
            },
        },
        spec_note,
    };

    let shoulder_front = m.tire_shoulder_radius_front_m.unwrap_or(0.0);
    let shoulder_rear = m.tire_shoulder_radius_rear_m.unwrap_or(shoulder_front);
    check_range(
        shoulder_front,
        0.0,
        0.5,
        path,
        "tire_shoulder_radius_front_m",
    )?;
    check_range(shoulder_rear, 0.0, 0.5, path, "tire_shoulder_radius_rear_m")?;

    let inputs = SpecInputs {
        drive,
        max_steer_rad: max_steer_deg.to_radians(),
        front_camber_rad: camber_front_deg.to_radians(),
        rear_camber_rad: camber_rear_deg.to_radians(),
        gear_ratios,
        reverse_ratio_inverse,
        auto_shift: m.drivetrain.auto_shift,
        traction_control: m.engine.traction_control,
        idle_rad_s,
        redline_rad_s,
        peak_torque_nm: m.engine.peak_torque_nm,
        torque_shape,
        drag_area_m2: m.aero.drag_area_m2,
        downforce_front_n: downforce_front,
        downforce_rear_n: downforce_rear,
        downforce_max_n,
        ackermann_factor: ackermann,
        axle_differential,
        front_differential,
        center_differential,
        body_dims_m: m.body_dims_m.map(|d| (d[0], d[1], d[2])),
        profile,
        tire_shoulder_radius_front_m: shoulder_front,
        tire_shoulder_radius_rear_m: shoulder_rear,
    };
    Ok(assemble_vehicle_spec(&tuning, inputs))
}

// ---------------------------------------------------------------------------
// track.toml
// ---------------------------------------------------------------------------

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct TrackManifestFile {
    #[serde(default)]
    name: Option<String>,
    #[serde(default)]
    collision_obj: Option<String>,
    #[serde(default)]
    surfaces: Option<String>,
    #[serde(default)]
    centerline: Option<String>,
    #[serde(default)]
    centerline_half_width_m: Option<f32>,
    #[serde(default)]
    spawn: Option<PackSpawn>,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct PackSpawn {
    position: [f32; 3],
    #[serde(default)]
    yaw_deg: f32,
}

#[derive(Debug, Deserialize)]
#[serde(deny_unknown_fields)]
struct CenterlineFile {
    points: Vec<[f32; 3]>,
    #[serde(default)]
    half_width_m: Option<f32>,
}

fn default_surface() -> Surface {
    Surface {
        index: 0,
        name: "asphalt".to_string(),
        grip: 1.0,
        friction_multiple: 0.6,
        on_road: true,
        track_surface: true,
        ..Surface::default()
    }
}

fn load_track(pack_root: &Path, entry: &PackEntry) -> Result<TrackData, PackError> {
    let dir_rel = entry
        .dir
        .clone()
        .unwrap_or_else(|| format!("tracks/{}", entry.id));
    let dir = checked_join(pack_root, &dir_rel, "赛道目录")?;
    let path = dir.join("track.toml");
    let m: TrackManifestFile = read_toml(&path)?;
    let _ = &m.name;

    let surfaces = match &m.surfaces {
        Some(rel) => {
            let surfaces_path = checked_join(&dir, rel, "surfaces 文件")?;
            SurfaceTable::load(&surfaces_path)?
        }
        None => SurfaceTable::from_vec(vec![default_surface()], &path)?,
    };
    check(!surfaces.track_surface_names().is_empty(), &path, || {
        "路面表里没有 trackSurface=true 的赛道表面（也没有名为 TARMAC 的兼容项）".into()
    })?;

    let manifest = TrackManifest::minimal(entry.id.clone());
    let obj_rel = m.collision_obj.as_deref().unwrap_or("collision.obj");
    let obj_path = checked_join(&dir, obj_rel, "collision_obj")?;
    let collision = CollisionMesh::from_obj(&obj_path, &manifest, &surfaces)?;
    check(!collision.indices.is_empty(), &obj_path, || {
        "collision obj 里没有可用三角形".into()
    })?;
    let bvh = Bvh::build(&collision.positions, &collision.indices);

    // 中心线
    let centerline_path = match &m.centerline {
        Some(rel) => Some(checked_join(&dir, rel, "centerline 文件")?),
        None => {
            let p = dir.join("centerline.toml");
            p.is_file().then_some(p)
        }
    };
    let (centerline, file_half_width) = match centerline_path {
        Some(cl_path) => {
            let f: CenterlineFile = read_toml(&cl_path)?;
            check(f.points.len() >= 3, &cl_path, || {
                format!("中心线至少需要 3 个点，当前 {}", f.points.len())
            })?;
            let mut pts = Vec::with_capacity(f.points.len());
            for (i, p) in f.points.iter().enumerate() {
                check(p.iter().all(|v| v.is_finite()), &cl_path, || {
                    format!("中心线第 {i} 个点含非有限值: {p:?}")
                })?;
                pts.push(Vec3::new(p[0], p[1], p[2]));
            }
            if let Some(hw) = f.half_width_m {
                check_range(hw, 0.2, 100.0, &cl_path, "half_width_m")?;
            }
            (Some(pts), f.half_width_m)
        }
        None => (None, None),
    };
    let centerline_half_width_m = m.centerline_half_width_m.or(file_half_width);
    if let Some(hw) = centerline_half_width_m {
        check_range(hw, 0.2, 100.0, &path, "centerline_half_width_m")?;
    }

    // 发车点
    let spawn = match &m.spawn {
        Some(s) => {
            check(s.position.iter().all(|v| v.is_finite()), &path, || {
                format!("spawn.position 含非有限值: {:?}", s.position)
            })?;
            check_finite(s.yaw_deg, &path, "spawn.yaw_deg")?;
            let yaw = s.yaw_deg.to_radians();
            Some((Vec3::new(s.position[0], s.position[1], s.position[2]), yaw))
        }
        None => None,
    };

    Ok(TrackData {
        key: entry.id.clone(),
        manifest,
        collision,
        bvh,
        surfaces,
        spawn,
        centerline,
        centerline_half_width_m,
    })
}

/// 供外部读取 `pack.toml` 公开字段（`schema_version` / `id` / `name` / `description`）。
#[derive(Debug, Clone)]
pub struct PackManifestView {
    pub schema_version: u32,
    pub id: String,
    pub name: String,
    pub description: Option<String>,
    pub car_ids: Vec<String>,
    pub track_ids: Vec<String>,
}

impl PackRoot {
    /// 资产包清单的公开只读视图。
    pub fn manifest_view(&self) -> PackManifestView {
        PackManifestView {
            schema_version: self.manifest.schema_version,
            id: self.manifest.id.clone(),
            name: self.manifest.name.clone(),
            description: self.manifest.description.clone(),
            car_ids: self.manifest.cars.iter().map(|e| e.id.clone()).collect(),
            track_ids: self.manifest.tracks.iter().map(|e| e.id.clone()).collect(),
        }
    }
}
