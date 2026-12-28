//! 清单结构体。字段名严格按 `docs/manifest-schema.md` 的 camelCase。
//!
//! 原则：只声明内核真正要用的字段，其余交给 serde 忽略——
//! `collision.json` 里的 `verticesData`/`trianglesData` 有 1 MB 以上，内核改用 `collision.obj`，
//! 这样可以省掉一次大数组解析。

use glam::Vec3;
use serde::Deserialize;

#[derive(Debug, Clone, Copy, Deserialize)]
pub struct Bounds {
    pub min: [f32; 3],
    pub max: [f32; 3],
}

impl Bounds {
    pub fn center(&self) -> Vec3 {
        (Vec3::from(self.min) + Vec3::from(self.max)) * 0.5
    }

    /// 包围球半径（用于视锥剔除）。
    pub fn radius(&self) -> f32 {
        (Vec3::from(self.max) - Vec3::from(self.min)).length() * 0.5
    }

    pub fn size(&self) -> Vec3 {
        Vec3::from(self.max) - Vec3::from(self.min)
    }
}

#[derive(Debug, Clone, Copy, Default, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Counts {
    #[serde(default)]
    pub cars: u32,
    #[serde(default)]
    pub car_glbs: u32,
    #[serde(default)]
    pub tracks: u32,
    #[serde(default)]
    pub track_chunks: u32,
    #[serde(default)]
    pub track_textures: u32,
    #[serde(default)]
    pub chunks: u32,
    #[serde(default)]
    pub always_loaded: u32,
    #[serde(default)]
    pub triangles: u64,
    #[serde(default)]
    pub vertices: u64,
    #[serde(default)]
    pub textures: u32,
    #[serde(default)]
    pub bytes: u64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CarGlb {
    pub path: String,
    #[serde(default)]
    pub model: String,
    #[serde(default)]
    pub triangles: u64,
    #[serde(default)]
    pub vertices: u64,
    #[serde(default)]
    pub materials: u32,
    #[serde(default)]
    pub textures: u32,
    #[serde(default)]
    pub bytes: u64,
    #[serde(default)]
    pub primary: bool,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CarEntry {
    pub car_id: String,
    #[serde(default)]
    pub dir: String,
    #[serde(default)]
    pub glbs: Vec<CarGlb>,
    #[serde(default)]
    pub bytes: u64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TrackEntry {
    pub track_key: String,
    #[serde(default)]
    pub track_id: String,
    #[serde(default)]
    pub env: String,
    pub manifest: String,
    #[serde(default)]
    pub chunks: u32,
    #[serde(default)]
    pub triangles: u64,
    #[serde(default)]
    pub vertices: u64,
    #[serde(default)]
    pub bounds: Option<Bounds>,
    #[serde(default)]
    pub bytes: u64,
    #[serde(default)]
    pub textures: u32,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TopManifest {
    #[serde(default)]
    pub schema_version: u32,
    #[serde(default)]
    pub counts: Counts,
    #[serde(default)]
    pub cars: Vec<CarEntry>,
    #[serde(default)]
    pub tracks: Vec<TrackEntry>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct ChunkEntry {
    pub name: String,
    /// 相对赛道目录，例如 `chunks/x0_z0.glb`。
    pub path: String,
    #[serde(default)]
    pub always_loaded: bool,
    #[serde(default)]
    pub sources: Vec<String>,
    #[serde(default)]
    pub triangles: u64,
    #[serde(default)]
    pub vertices: u64,
    #[serde(default)]
    pub bytes: u64,
    pub bounds: Bounds,
    #[serde(default)]
    pub textures: Vec<String>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TextureEntry {
    pub name: String,
    pub path: String,
    #[serde(default)]
    pub width: u32,
    #[serde(default)]
    pub height: u32,
    #[serde(default)]
    pub format: String,
    #[serde(default)]
    pub bytes: u64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct MetaEntry {
    pub name: String,
    pub path: String,
    #[serde(default)]
    pub bytes: u64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct SurfaceGroupSummary {
    pub name: String,
    #[serde(default)]
    pub surface_index: u8,
    #[serde(default)]
    pub surface: String,
    #[serde(default)]
    pub triangles: u64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CollisionSummary {
    #[serde(default)]
    pub vertices: u64,
    #[serde(default)]
    pub triangles: u64,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct CollisionMeshSummary {
    pub path: String,
    #[serde(default)]
    pub flavour: String,
    #[serde(default)]
    pub bytes: u64,
    #[serde(default)]
    pub triangles: u64,
    #[serde(default)]
    pub groups: Vec<SurfaceGroupSummary>,
}

#[derive(Debug, Clone, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TrackManifest {
    #[serde(default)]
    pub schema_version: u32,
    pub track_key: String,
    #[serde(default)]
    pub variant: String,
    #[serde(default)]
    pub chunk_size: f32,
    #[serde(default)]
    pub bounds: Option<Bounds>,
    #[serde(default)]
    pub counts: Counts,
    #[serde(default)]
    pub chunks: Vec<ChunkEntry>,
    #[serde(default)]
    pub textures: Vec<TextureEntry>,
    #[serde(default)]
    pub meta: Vec<MetaEntry>,
    #[serde(default)]
    pub collision: Option<CollisionSummary>,
    #[serde(default)]
    pub collision_mesh: Option<CollisionMeshSummary>,
    #[serde(default)]
    pub always_loaded: Vec<String>,
    #[serde(default)]
    pub missing_textures: Vec<String>,
}

impl TrackManifest {
    /// 中性资产包（碰撞/简单渲染，不依赖 RD3 分块清单）用的最小轨道清单。
    pub fn minimal(track_key: impl Into<String>) -> Self {
        Self {
            schema_version: 1,
            track_key: track_key.into(),
            variant: String::new(),
            chunk_size: 0.0,
            bounds: None,
            counts: Counts::default(),
            chunks: Vec::new(),
            textures: Vec::new(),
            meta: Vec::new(),
            collision: None,
            collision_mesh: None,
            always_loaded: Vec::new(),
            missing_textures: Vec::new(),
        }
    }

    /// 常驻块（`sky`/`shadow`/`carshadow`）不能按距离卸载，否则视角一转就露洞。
    pub fn resident_chunks(&self) -> impl Iterator<Item = &ChunkEntry> {
        self.chunks.iter().filter(|c| c.always_loaded)
    }

    pub fn streamed_chunks(&self) -> impl Iterator<Item = &ChunkEntry> {
        self.chunks.iter().filter(|c| !c.always_loaded)
    }
}
