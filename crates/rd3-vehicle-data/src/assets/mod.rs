//! 资产层：只做“把磁盘上的 JSON/OBJ 变成结构体”，不含任何仿真或渲染假设。

mod car;
mod collision;
mod manifest;
mod surfaces;
mod wheel_split;
mod wheels;

pub use car::{CarData, EngineCurve, Mech, MechFile};
pub use collision::{CollisionMesh, SurfaceGroup};
pub use manifest::{
    Bounds, CarEntry, CarGlb, ChunkEntry, CollisionSummary, Counts, MetaEntry, SurfaceGroupSummary,
    TextureEntry, TopManifest, TrackEntry, TrackManifest,
};
pub use surfaces::{Surface, SurfaceTable};
pub use wheel_split::{WheelGroup, WheelSplit};
pub use wheels::{AxleGeometry, WheelGeometry, axle_z_positions, body_dims, body_half_width};

use std::path::{Path, PathBuf};

use glam::Vec3;
use serde::de::DeserializeOwned;

pub mod prototype;
pub use prototype::{PrototypeCar, PrototypeDb, lookup as prototype_lookup};

use crate::geom::{Bvh, Hit};

/// 资产根目录的解析错误。
#[derive(Debug, thiserror::Error)]
pub enum AssetError {
    #[error("读取 {path} 失败: {source}")]
    Io {
        path: PathBuf,
        #[source]
        source: std::io::Error,
    },
    #[error("解析 {path} 失败: {source}")]
    Json {
        path: PathBuf,
        #[source]
        source: serde_json::Error,
    },
    #[error("解析 {path} 失败: {msg}")]
    Parse { path: PathBuf, msg: String },
    #[error("清单中找不到赛道 {0}")]
    TrackNotFound(String),
}

/// `decompiled/` 的根目录。
#[derive(Debug, Clone)]
pub struct AssetRoot {
    root: PathBuf,
}

impl AssetRoot {
    pub fn new<P: Into<PathBuf>>(root: P) -> Self {
        Self { root: root.into() }
    }

    /// 依次尝试：`$RD3_ASSETS`、`./baked`、`./decompiled`、
    /// `/home/cyan/rd3/baked`、`/home/cyan/rd3/decompiled`。
    ///
    /// `baked/` 是 `tools/bake` 的产物（贴图已转 BC1/BC3 KTX2、带 mip 链），
    /// 优先用它：没有 `decompiled/` 也能跑。回退到 `decompiled/` 是为了让
    /// 还没烘焙过的机器/`decompiled` 一份资产都能继续工作。
    ///
    /// 用绝对兜底路径是有意的：git worktree 里没有资产目录（2 GB 级，被
    /// .gitignore 排除），子线程也必须能读到资产。
    pub fn from_env() -> Self {
        if let Some(p) = std::env::var_os("RD3_ASSETS") {
            return Self::new(p);
        }
        for candidate in ["baked", "decompiled"] {
            let local = PathBuf::from(candidate);
            if local.join("manifest.json").is_file() {
                return Self::new(local);
            }
        }
        for candidate in ["/home/cyan/rd3/baked", "/home/cyan/rd3/decompiled"] {
            let path = PathBuf::from(candidate);
            if path.join("manifest.json").is_file() {
                return Self::new(path);
            }
        }
        Self::new("decompiled")
    }

    pub fn root(&self) -> &Path {
        &self.root
    }

    pub fn path(&self, rel: &str) -> PathBuf {
        self.root.join(rel)
    }

    pub fn read_json<T: DeserializeOwned>(&self, rel: &str) -> Result<T, AssetError> {
        let path = self.path(rel);
        let text = std::fs::read_to_string(&path).map_err(|source| AssetError::Io {
            path: path.clone(),
            source,
        })?;
        let text = sanitize_json(&text);
        serde_json::from_str(text.as_ref()).map_err(|source| AssetError::Json { path, source })
    }

    pub fn top(&self) -> Result<TopManifest, AssetError> {
        self.read_json("manifest.json")
    }

    pub fn surfaces(&self) -> Result<SurfaceTable, AssetError> {
        SurfaceTable::load(&self.path("data/surface-map.json"))
    }

    /// 读一条赛道：清单 + `collision.obj` + BVH + 路面表。约 1 MB、几毫秒。
    pub fn track(&self, key: &str) -> Result<TrackData, AssetError> {
        let top = self.top()?;
        let entry = top
            .tracks
            .iter()
            .find(|t| t.track_key == key)
            .ok_or_else(|| AssetError::TrackNotFound(key.to_string()))?;

        let manifest: TrackManifest = self.read_json(&entry.manifest)?;
        let dir = self.root.join(
            Path::new(&entry.manifest)
                .parent()
                .unwrap_or(Path::new(".")),
        );

        let surfaces = self.surfaces()?;
        let obj_path = dir.join("collision.obj");
        let collision = CollisionMesh::from_obj(&obj_path, &manifest, &surfaces)?;
        let bvh = Bvh::build(&collision.positions, &collision.indices);

        Ok(TrackData {
            key: entry.track_key.clone(),
            manifest,
            collision,
            bvh,
            surfaces,
            spawn: None,
            centerline: None,
            centerline_half_width_m: None,
        })
    }

    pub fn body_half_width(&self, car_id: &str) -> Result<Option<f32>, AssetError> {
        Ok(self.body_dims(car_id)?.map(|(w, _, _)| w))
    }

    /// 车身包围盒尺寸 `(半宽, 长, 高)`（米，不含轮子）。轮距钳制与车型分类用。
    pub fn body_dims(&self, car_id: &str) -> Result<Option<(f32, f32, f32)>, AssetError> {
        let top = self.top()?;
        let Some(car) = top.cars.iter().find(|c| c.car_id == car_id) else {
            return Ok(None);
        };
        let Some(glb) = car.glbs.first() else {
            return Ok(None);
        };
        body_dims(&self.path(&glb.path))
    }

    /// 前/后轴的 z 位置（米），从车身轮拱开口量出。轮距推导用。
    /// `None` = 几何判不出（开放轮赛车等），调用方退回数据列。
    pub fn axle_z_positions(&self, car_id: &str) -> Result<Option<(f32, f32)>, AssetError> {
        let top = self.top()?;
        let Some(car) = top.cars.iter().find(|c| c.car_id == car_id) else {
            return Ok(None);
        };
        let Some(glb) = car.glbs.first() else {
            return Ok(None);
        };
        axle_z_positions(&self.path(&glb.path))
    }

    /// 把车体 GLB 切成「车身 + 4 轮」。
    pub fn wheel_split(&self, car_id: &str) -> Result<Option<WheelSplit>, AssetError> {
        let top = self.top()?;
        let Some(car) = top.cars.iter().find(|c| c.car_id == car_id) else {
            return Ok(None);
        };
        for glb in &car.glbs {
            if let Some(s) = WheelSplit::from_glb(&self.path(&glb.path))? {
                return Ok(Some(s));
            }
        }
        Ok(None)
    }

    /// 车身局部坐标系下的 4 个轮心 `[FL, FR, RL, RR]`（米）。
    ///
    /// z 用轮拱开口（`axle_z_positions`），量不出来的车型退回轴距对半分；
    /// x 用轮距（已按车身半宽钳过）加每组 primitive 的 x 偏心修正；
    /// y = 轮半径 - `body_origin_height_m`（GLB 原点在离地 ride_height 处）。
    /// 推导见 [`crate::tuning::wheel_centers_local`]。
    pub fn wheel_centers(&self, car_id: &str) -> Result<Option<[glam::Vec3; 4]>, AssetError> {
        let car = self.car(car_id)?;
        let wheel = self.wheel_geometry(car_id).ok().flatten();
        let split = self.wheel_split(car_id).ok().flatten();
        let body_dims = self.body_dims(car_id).ok().flatten();
        let axle_z = self.axle_z_positions(car_id).ok().flatten();
        let t =
            crate::tuning::derive_with_body(&car, wheel, body_dims.map(|d| d.0), axle_z, body_dims);
        Ok(Some(crate::tuning::wheel_centers_local(&t, split.as_ref())))
    }

    /// 从车体 GLB 量轮子半径/胎宽。取第一个量得到的 GLB（一台车可能有多个 p3d）。
    pub fn wheel_geometry(&self, car_id: &str) -> Result<Option<WheelGeometry>, AssetError> {
        let top = self.top()?;
        let Some(car) = top.cars.iter().find(|c| c.car_id == car_id) else {
            return Ok(None);
        };
        for glb in &car.glbs {
            if let Some(g) = WheelGeometry::from_glb(&self.path(&glb.path))? {
                return Ok(Some(g));
            }
        }
        Ok(None)
    }

    pub fn car(&self, car_id: &str) -> Result<CarData, AssetError> {
        let mut car: CarData = self.read_json(&format!("data/cars/{car_id}.json"))?;
        if let Ok(curves) = self.curves() {
            car.curve = curves.into_iter().find(|c| c.car_id == car_id);
        }
        Ok(car)
    }

    pub fn curves(&self) -> Result<Vec<EngineCurve>, AssetError> {
        #[derive(serde::Deserialize)]
        #[serde(rename_all = "camelCase")]
        struct CurvesFile {
            #[serde(default)]
            cars: Vec<EngineCurve>,
        }
        let file: CurvesFile = self.read_json("data/engine-curves.json")?;
        Ok(file.cars)
    }
}

/// 资产里有一处**标准 JSON 不允许**的裸 `Infinity`（`data/cars/irlx.json` 的 `type.info.type`，
/// 看起来是 Python `json.dump` 的产物）。serde_json 严格模式会整文件失败，所以先替换成 `null`。
///
/// 只在真的出现时才分配新字符串，正常文件零开销。
fn sanitize_json(text: &str) -> std::borrow::Cow<'_, str> {
    if !text.contains("Infinity") && !text.contains("NaN") {
        return std::borrow::Cow::Borrowed(text);
    }
    std::borrow::Cow::Owned(
        text.replace("-Infinity", "null")
            .replace("Infinity", "null")
            .replace("NaN", "null"),
    )
}

/// 一条已装载的赛道：渲染分块信息 + 可直接查询的碰撞世界。
pub struct TrackData {
    pub key: String,
    pub manifest: TrackManifest,
    pub collision: CollisionMesh,
    pub bvh: Bvh,
    pub surfaces: SurfaceTable,
    /// 中性资产包显式给出的起跑点 `(地面位置, 朝向 yaw)`；旧 RD3 资产为 `None`，
    /// 走 `find_track_start` 自动搜索。
    pub spawn: Option<(Vec3, f32)>,
    /// 中性资产包显式给出的赛道中心线闭环控制点（按行驶方向排序，可含重复首点）。
    /// 旧 RD3 资产为 `None`，走 TARMAC 三角图提取。
    pub centerline: Option<Vec<Vec3>>,
    /// 显式中心线的车道半宽（m）；`None` 时用 `Centerline::from_points` 的默认值。
    pub centerline_half_width_m: Option<f32>,
}

impl TrackData {
    /// 世界空间射线查询。返回最近的三角形命中，`Hit::surface` 已填好。
    pub fn raycast(&self, origin: Vec3, dir: Vec3, max_dist: f32) -> Option<Hit> {
        let mut hit = self.bvh.raycast(
            &self.collision.positions,
            &self.collision.indices,
            origin,
            dir,
            max_dist,
        )?;
        hit.surface = self.collision.tri_surface[hit.tri as usize];
        Some(hit)
    }

    /// 从高空垂直向下找地面，返回 `(高度, 路面索引)`。
    pub fn ground_at(&self, xz: Vec3) -> Option<(f32, u8)> {
        let hit = self.raycast(Vec3::new(xz.x, 5000.0, xz.z), Vec3::NEG_Y, 10_000.0)?;
        Some((hit.point.y, hit.surface))
    }

    pub fn surface_name(&self, index: u8) -> &str {
        self.surfaces.name(index)
    }
}

impl crate::sim::SurfaceProbe for TrackData {
    fn wheel_contact(
        &self,
        patch: &mut crate::sim::tire::geometry::DiscPatch,
        scratch: &mut Vec<u32>,
    ) {
        scratch.clear();
        let (min, max) = patch.bounds();
        self.bvh.query_aabb(min, max, scratch);
        for &id in scratch.iter() {
            let surface = self.collision.tri_surface[id as usize];
            let props = self.surfaces.get(surface);
            if !props.wall {
                // 原始碰撞里少量草坪会高于 tarmac；on-road 优先，避免车轮被垫起。
                patch.triangle_with_priority(
                    self.collision.triangle(id),
                    surface,
                    u8::from(props.on_road),
                );
            }
        }
    }
    fn chassis_contacts(
        &self,
        chassis: &crate::sim::ChassisBox,
        out: &mut Vec<crate::sim::ChassisContact>,
    ) {
        self.collision
            .chassis_contacts(&self.bvh, &self.surfaces, chassis, out);
    }

    fn ray(&self, origin: Vec3, dir: Vec3, max_dist: f32) -> Option<Hit> {
        self.raycast(origin, dir, max_dist)
    }

    fn surface(&self, index: u8) -> crate::sim::SurfaceProps {
        let s = self.surfaces.get(index);
        crate::sim::SurfaceProps {
            grip: s.grip,
            friction_multiple: s.friction_multiple,
            roll_inducement: s.roll_inducement,
            on_road: s.on_road,
            rough: s.rough,
        }
    }
}
