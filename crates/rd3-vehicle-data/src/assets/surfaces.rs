//! `data/surface-map.json`：42 种路面的引擎侧物理表。
//!
//! 警告（来自资产文档）：`frictionHint` 是 `0.9 × frictionMultiple / 0.6 × grip` 派生的便利值，
//! 不是实测摩擦系数；`grip` 也不是 μ，不同路面的量纲并不一致（GRAVEL 的 grip=1.5、ICE=0.56、
//! CONCRETE=0.0 且 `wall=true`）。物理里只应把它当“形状提示”，标定后写自己的表。

use std::path::Path;

use serde::Deserialize;

use super::AssetError;

#[derive(Debug, Clone, Default, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct Surface {
    pub index: u8,
    pub name: String,
    #[serde(default)]
    pub grip: f32,
    #[serde(default)]
    pub hardness: f32,
    #[serde(default)]
    pub friction_multiple: f32,
    #[serde(default)]
    pub roll_inducement: f32,
    #[serde(default)]
    pub on_road: bool,
    #[serde(default)]
    pub wall: bool,
    #[serde(default)]
    pub rough: bool,
    #[serde(default)]
    pub rumble_strip: bool,
    #[serde(default)]
    pub collision_detect: bool,
    #[serde(default)]
    pub suspension_detect: bool,
    #[serde(default)]
    pub elasticity_suspension: f32,
    #[serde(default)]
    pub elasticity_car: f32,
    #[serde(default)]
    pub wet_splashes: bool,
    #[serde(default)]
    pub tyre_smoke: bool,
    #[serde(default)]
    pub mud_splats: bool,
    #[serde(default)]
    pub gravel_particles: bool,
    /// 路面名，不是 bool。
    #[serde(default)]
    pub skidmark: String,
    #[serde(default)]
    pub force_feedback: String,
    #[serde(default)]
    pub sound_id: String,
    /// bool
    #[serde(default)]
    pub dirt_buildup: bool,
    #[serde(default)]
    pub bump_tool_level: f32,
    #[serde(default)]
    pub wear_multiple: f32,
    #[serde(default)]
    pub heat_multiple: f32,
    #[serde(default)]
    pub friction_hint: f32,
    /// 这条路面是否算“赛道/可行驶主路面”。起跑点搜索、中心线提取和
    /// 赛道覆盖率统计只看这个标志，不再按路面名字 `TARMAC` 硬编码。
    /// 旧 RD3 `surface-map.json` 没有该字段时，见 `SurfaceTable::load` 的兼容兜底。
    #[serde(default)]
    pub track_surface: bool,
}

#[derive(Debug, Clone)]
pub struct SurfaceTable {
    /// 按 `index` 排列，`surfaces[i].index == i as u8`。
    surfaces: Vec<Surface>,
}

impl SurfaceTable {
    pub fn load(path: &Path) -> Result<Self, AssetError> {
        #[derive(Deserialize)]
        struct File {
            #[serde(default)]
            surfaces: Vec<Surface>,
        }
        let text = std::fs::read_to_string(path).map_err(|source| AssetError::Io {
            path: path.to_path_buf(),
            source,
        })?;
        let file: File = serde_json::from_str(&text).map_err(|source| AssetError::Json {
            path: path.to_path_buf(),
            source,
        })?;

        let mut surfaces = file.surfaces;
        // 兼容旧 RD3 surface-map.json：旧表没有 `trackSurface` 字段，全 false 时
        // 把名为 TARMAC 的路面视为赛道主路面（与原先硬编码行为一致）。
        if !surfaces.iter().any(|s| s.track_surface) {
            for s in &mut surfaces {
                if s.name.eq_ignore_ascii_case("TARMAC") {
                    s.track_surface = true;
                }
            }
        }
        if surfaces.is_empty() {
            return Err(AssetError::Parse {
                path: path.to_path_buf(),
                msg: "surface-map.json 里没有 surfaces[]".into(),
            });
        }
        Self::from_vec(surfaces, path)
    }

    /// 由内存构造路面表（中性资产包未提供 `surfaces.json` 时用内置默认表）。
    pub fn from_vec(mut surfaces: Vec<Surface>, path: &Path) -> Result<Self, AssetError> {
        if surfaces.is_empty() {
            return Err(AssetError::Parse {
                path: path.to_path_buf(),
                msg: "路面表为空".into(),
            });
        }
        surfaces.sort_by_key(|s| s.index);
        for (i, s) in surfaces.iter().enumerate() {
            if s.index as usize != i {
                return Err(AssetError::Parse {
                    path: path.to_path_buf(),
                    msg: format!("路面索引不连续：第 {i} 项的 index 是 {}", s.index),
                });
            }
        }
        Ok(Self { surfaces })
    }

    pub fn len(&self) -> usize {
        self.surfaces.len()
    }

    pub fn is_empty(&self) -> bool {
        self.surfaces.is_empty()
    }

    pub fn get(&self, index: u8) -> &Surface {
        &self.surfaces[index as usize]
    }

    pub fn name(&self, index: u8) -> &str {
        self.get(index).name.as_str()
    }

    /// 该路面是否标为赛道主路面（起跑点/中心线/覆盖率判定用）。
    pub fn is_track_surface(&self, index: u8) -> bool {
        self.get(index).track_surface
    }

    /// 所有标为赛道主路面的路面名字，报错时用。
    pub fn track_surface_names(&self) -> Vec<&str> {
        self.surfaces
            .iter()
            .filter(|s| s.track_surface)
            .map(|s| s.name.as_str())
            .collect()
    }

    pub fn iter(&self) -> impl Iterator<Item = &Surface> {
        self.surfaces.iter()
    }
}
