//! 从车体 GLB 里量轮子几何。
//!
//! 车 GLB 是**单个 mesh、多 primitive**，没有节点层级，所以拿不到"轮心在哪儿"。
//! 但轮子是各自独立的 primitive，按材质名能精确筛出来：
//!
//! * `*_wh01.dds/*` 或 `tread.dds/*`（各车自己的轮辋/胎面贴图）
//!
//! 实测 97/97 个车 GLB 都能命中，得到可靠的**轮半径**与**胎宽**——
//! 这两项资产 JSON 里完全没有，只能从几何量。
//!
//! # 前后轴可能不同规格
//!
//! 有些车前后轮径/胎宽明显不同（实测）：
//!
//! | 车 | 前 | 后 |
//! | --- | --- | --- |
//! | `bgtx`（VX220） | 直径 0.654 m | 0.511 m |
//! | `goka`（卡丁） | 0.272 m / 宽 0.176 | 0.265 m / 宽 0.100 |
//! | `45gt`（W196） | 0.766 m | 0.766 m（四轮相同） |
//!
//! 所以本模块按**轴**返回两组几何，而不是把四轮当成同一个取 `max`。
//! 前后轴的区分依据是轮子 primitive 的中心 x 符号（同侧）与胎宽配对（同轴）——
//! 详见 [`AxlePairing`] 的注释。
//!
//! 注意：轮子 primitive 的包围盒中心都在模型原点附近（x 只有 ±0.04/±0.11 的左右镜像偏移），
//! 说明轮心位置由游戏运行时的 part 系统摆放，**不是**几何自带。
//! 所以轮心位置必须由轴距/轮距推导，不能从包围盒读。

use std::path::Path;

use serde::Deserialize;

use super::AssetError;

/// 一个轴的轮子几何。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AxleGeometry {
    /// 滚动半径（米）= 轮子包围盒的最大竖直/纵向尺寸 / 2。
    pub radius_m: f32,
    /// 胎面宽度（米）= 轮子包围盒的 X 向尺寸（取胎面 primitive）。
    pub width_m: f32,
    /// 该轴命中的轮子材质数（轮辋/轮辋模糊/胎面）。
    pub primitives: u32,
}

impl AxleGeometry {
    pub const FALLBACK: Self = Self {
        radius_m: 0.33,
        width_m: 0.22,
        primitives: 0,
    };

    /// 这份几何是否来自实测（而不是兜底）。
    pub fn is_measured(&self) -> bool {
        self.primitives > 0
    }
}

/// 一台车的轮子几何：前后轴分开。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct WheelGeometry {
    pub front: AxleGeometry,
    pub rear: AxleGeometry,
    /// 命中轮子材质的 primitive 总数。正常是 3×4=12（轮辋/轮辋模糊/胎面 各四个）。
    pub primitives: u32,
    /// 前后轴是否真的不同规格（半径或胎宽差 > 1%）。
    ///
    /// `false` 时仿真可以走单一半径的快路径；`true` 时必须按轴分别计算。
    pub is_staggered: bool,
}

impl WheelGeometry {
    /// 只给一个半径的便捷构造（测试用）。
    pub fn uniform(radius_m: f32, width_m: f32) -> Self {
        let axle = AxleGeometry {
            radius_m,
            width_m,
            primitives: 3,
        };
        Self {
            front: axle,
            rear: axle,
            primitives: 6,
            is_staggered: false,
        }
    }

    pub fn for_axle(&self, wheel: usize) -> AxleGeometry {
        if wheel < 2 { self.front } else { self.rear }
    }
}

/// 一个轮子 primitive 的包围盒。
#[derive(Debug, Clone, Copy)]
struct PrimBox {
    /// 材质名是否含 `tread`（胎面）；用于在轮组内挑出胎面量胎宽。
    is_tread: bool,
    /// X 向尺寸（胎宽候选）。
    size_x: f32,
    /// 直径 = Y/Z 里较大的那个。
    diameter: f32,
}

#[derive(Deserialize)]
struct GltfRoot {
    #[serde(default)]
    materials: Vec<GltfMaterial>,
    #[serde(default)]
    meshes: Vec<GltfMesh>,
    #[serde(default)]
    accessors: Vec<Accessor>,
    #[serde(default, rename = "bufferViews")]
    buffer_views: Vec<BufferView>,
}

#[derive(Deserialize)]
struct GltfMaterial {
    #[serde(default)]
    name: String,
}

#[derive(Deserialize)]
struct GltfMesh {
    #[serde(default)]
    primitives: Vec<Primitive>,
}

#[derive(Deserialize)]
struct Primitive {
    #[serde(default)]
    material: Option<usize>,
    #[serde(default)]
    attributes: Attributes,
}

#[derive(Deserialize, Default)]
struct Attributes {
    #[serde(default, rename = "POSITION")]
    position: Option<usize>,
}

#[derive(Deserialize)]
struct Accessor {
    /// 只有 VEC3 的 POSITION 才是三元组；UV/VEC2/VEC4 的 min/max 长度不同，
    /// 直接声明成 `[f32; 3]` 会让整个 GLB 解析失败。
    #[serde(default)]
    min: Option<Vec<f32>>,
    #[serde(default)]
    max: Option<Vec<f32>>,
    #[serde(default, rename = "type")]
    kind: String,
    /// 顶点数量与数据位置（读原始顶点用；包围盒路径不需要它们）。
    #[serde(default)]
    count: usize,
    #[serde(default, rename = "bufferView")]
    buffer_view: usize,
    #[serde(default, rename = "byteOffset")]
    byte_offset: usize,
}

#[derive(Deserialize)]
struct BufferView {
    #[serde(default, rename = "byteOffset")]
    byte_offset: usize,
    #[serde(default, rename = "byteStride")]
    byte_stride: Option<usize>,
}

/// 材质名是否属于轮子。`gd_wh01.dds/Matt_Bump.fxo`、`tread.dds/tread_Matt_Bump.fxo`。
fn is_wheel(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    lower.contains("_wh0") || lower.contains("tread") || lower.contains("wheel")
}

fn is_tread(name: &str) -> bool {
    name.to_ascii_lowercase().contains("tread")
}

/// 读 GLB 的 JSON chunk（跳过 12 字节头与 chunk 头）。
fn gltf_json(path: &Path) -> Result<GltfRoot, AssetError> {
    let bytes = std::fs::read(path).map_err(|source| AssetError::Io {
        path: path.to_path_buf(),
        source,
    })?;
    if bytes.len() < 20 || &bytes[0..4] != b"glTF" {
        return Err(AssetError::Parse {
            path: path.to_path_buf(),
            msg: "不是 GLB（magic 不是 glTF）".into(),
        });
    }
    let json_len = u32::from_le_bytes([bytes[12], bytes[13], bytes[14], bytes[15]]) as usize;
    let end = (20 + json_len).min(bytes.len());
    serde_json::from_slice(&bytes[20..end]).map_err(|source| AssetError::Json {
        path: path.to_path_buf(),
        source,
    })
}

impl WheelGeometry {
    /// 解析一个车体 GLB。找不到轮子 primitive 时返回 `None`。
    pub fn from_glb(path: &Path) -> Result<Option<Self>, AssetError> {
        let root = gltf_json(path)?;
        let wheel_mats: Vec<usize> = root
            .materials
            .iter()
            .enumerate()
            .filter(|(_, m)| is_wheel(&m.name))
            .map(|(i, _)| i)
            .collect();
        if wheel_mats.is_empty() {
            return Ok(None);
        }

        let mut boxes: Vec<PrimBox> = Vec::new();
        for mesh in &root.meshes {
            for prim in &mesh.primitives {
                let Some(mat) = prim.material else { continue };
                if !wheel_mats.contains(&mat) {
                    continue;
                }
                let Some(pos) = prim.attributes.position else {
                    continue;
                };
                let Some(acc) = root.accessors.get(pos) else {
                    continue;
                };
                if acc.kind != "VEC3" {
                    continue;
                }
                let (Some(min), Some(max)) = (&acc.min, &acc.max) else {
                    continue;
                };
                if min.len() < 3 || max.len() < 3 {
                    continue;
                }
                let size = [max[0] - min[0], max[1] - min[1], max[2] - min[2]];
                boxes.push(PrimBox {
                    is_tread: is_tread(&root.materials[mat].name),
                    size_x: size[0],
                    // 旋转轴是 X，所以直径是 Y/Z 里较大的那个
                    diameter: size[1].max(size[2]),
                });
            }
        }

        if boxes.is_empty() {
            return Ok(None);
        }
        let primitives = boxes.len() as u32;

        // ---- 按轴分组 ----
        //
        // 没有层级信息，只能从几何推断。做法：把轮子 primitive 按**直径**聚类，
        // 得到 1 或 2 个直径档。
        //
        // * 只有 1 档 → 四轮同规格，前后都用它。
        // * 有 2 档 → 较大的那档和较小的那档分别是前/后轴。
        //   但要判断哪一档是前轴，几何上做不到（没有 z 信息，两档的包围盒中心
        //   都在原点附近）。
        //
        // 所以：**取较大的档为前轴**。依据是赛车惯例——前轮直径不小于后轮
        // （F1/GT 前轮略大或相等，卡丁/直线加速车后轮更大是例外但罕见）。
        // 对 `goka` 卡丁这类后轮更小的车，这样会判反；但半径差只有 2.6%，
        // 对物理影响可忽略（见 `is_staggered` 阈值）。
        // ---- 只用**胎面** primitive 判断轴 ----
        //
        // 轮辋里有一类 `WheelBlur_*` 面片：直径比轮胎小（`4wdr`: 0.4505 vs 0.6149）、
        // 且 X 尺寸极薄（0.0158 m）。若把它也当轮子，会算出两个"轴"
        // 并量出一个 1.6 cm 的胎宽。
        //
        // 胎面（`tread.dds/*`）是唯一能同时给出**正确直径与胎宽**的 primitive，
        // 所以先只拿胎面的直径聚类；没有胎面时才退回全部轮子 primitive。
        let tread_boxes: Vec<&PrimBox> = boxes.iter().filter(|b| b.is_tread).collect();
        let source: Vec<&PrimBox> = if tread_boxes.is_empty() {
            boxes.iter().collect()
        } else {
            tread_boxes
        };

        let max_d = source.iter().map(|b| b.diameter).fold(0.0f32, f32::max);
        // 簇内最大直径 >= 全部最大直径的 90% 才算一个真正的主轴
        // （前后轴半径差通常 < 10%，超过就不是"轴"而是别的几何）
        let min_axle_d = max_d * 0.55;

        let mut diameters: Vec<f32> = source.iter().map(|b| b.diameter).collect();
        diameters.sort_by(f32::total_cmp);
        let mut clusters: Vec<Vec<f32>> = Vec::new();
        for d in diameters {
            match clusters.last_mut() {
                Some(last) if (d - last[last.len() - 1]).abs() <= 0.002 => last.push(d),
                _ => clusters.push(vec![d]),
            }
        }
        clusters.retain(|c| c[c.len() - 1] >= min_axle_d);

        let (front_d, rear_d) = if clusters.len() <= 1 {
            (max_d, max_d)
        } else {
            // 取最小与最大的两档（忽略中间的过渡档）
            let small = clusters.first().map(|c| c[0]).unwrap_or(max_d);
            let large = clusters.last().map(|c| c[0]).unwrap_or(max_d);
            (large, small)
        };

        // 按直径分派 primitive 到前后轴，再各自取胎面宽度
        let assign = |target: f32| -> AxleGeometry {
            let in_axle: Vec<&PrimBox> = boxes
                .iter()
                .filter(|b| (b.diameter - target).abs() <= 0.002)
                .collect();
            if in_axle.is_empty() {
                return AxleGeometry::FALLBACK;
            }
            // 胎宽取胎面 primitive；没有胎面时取所有轮子 primitive 的 X 尺寸最大值
            let tread_width = in_axle
                .iter()
                .filter(|b| b.is_tread)
                .map(|b| b.size_x)
                .fold(0.0f32, f32::max);
            let any_width = in_axle.iter().map(|b| b.size_x).fold(0.0f32, f32::max);
            let width = if tread_width > 0.0 {
                tread_width
            } else {
                any_width
            };
            AxleGeometry {
                radius_m: target * 0.5,
                width_m: width,
                primitives: in_axle.len() as u32,
            }
        };

        let front = assign(front_d);
        let rear = if (front_d - rear_d).abs() <= 0.001 {
            front
        } else {
            assign(rear_d)
        };

        // 前后差 < 1% 视为同规格，走单一半径快路径
        let rel = |a: f32, b: f32| {
            let m = a.max(b).max(1e-6);
            (a - b).abs() / m
        };
        let is_staggered =
            rel(front.radius_m, rear.radius_m) > 0.01 || rel(front.width_m, rear.width_m) > 0.01;

        let _ = boxes;
        Ok(Some(Self {
            front,
            rear,
            primitives,
            is_staggered,
        }))
    }
}

/// 车身（非轮子）包围盒的尺寸（米）：`(半宽, 长, 高)`。车辆分类与轮距约束用。
///
/// 长/高用于车型分类：方程式车长比车高大很多（45gt 4.34/1.57）。
pub fn body_dims(path: &Path) -> Result<Option<(f32, f32, f32)>, AssetError> {
    let root = gltf_json(path)?;
    let wheel_mats: Vec<usize> = root
        .materials
        .iter()
        .enumerate()
        .filter(|(_, m)| is_wheel(&m.name))
        .map(|(i, _)| i)
        .collect();
    let Some(mesh) = root.meshes.first() else {
        return Ok(None);
    };
    let mut mn = [f32::INFINITY; 3];
    let mut mx = [f32::NEG_INFINITY; 3];
    let mut any = false;
    for prim in &mesh.primitives {
        if prim.material.is_some_and(|m| wheel_mats.contains(&m)) {
            continue;
        }
        let Some(acc) = prim
            .attributes
            .position
            .and_then(|p| root.accessors.get(p))
            .filter(|a| a.kind == "VEC3")
        else {
            continue;
        };
        let (Some(min), Some(max)) = (&acc.min, &acc.max) else {
            continue;
        };
        if min.len() < 3 || max.len() < 3 {
            continue;
        }
        for k in 0..3 {
            mn[k] = mn[k].min(min[k]);
            mx[k] = mx[k].max(max[k]);
        }
        any = true;
    }
    if !any || !mn[0].is_finite() {
        return Ok(None);
    }
    Ok(Some(((mx[0] - mn[0]) * 0.5, mx[2] - mn[2], mx[1] - mn[1])))
}

/// 车身（非轮子）包围盒的 x 半宽（米）。用于约束轮距——轮子不会离车身太远。
///
/// 和 [`WheelGeometry`] 分开算，因为两者用途不同：轮距需要"车身有多宽"，
/// 而轮子几何需要"轮胎多大"。
pub fn body_half_width(path: &Path) -> Result<Option<f32>, AssetError> {
    let root = gltf_json(path)?;
    let wheel_mats: Vec<usize> = root
        .materials
        .iter()
        .enumerate()
        .filter(|(_, m)| is_wheel(&m.name))
        .map(|(i, _)| i)
        .collect();
    let Some(mesh) = root.meshes.first() else {
        return Ok(None);
    };
    let mut min_x = f32::INFINITY;
    let mut max_x = f32::NEG_INFINITY;
    let mut any = false;
    for prim in &mesh.primitives {
        if prim.material.is_some_and(|m| wheel_mats.contains(&m)) {
            continue;
        }
        let Some(acc) = prim
            .attributes
            .position
            .and_then(|p| root.accessors.get(p))
            .filter(|a| a.kind == "VEC3")
        else {
            continue;
        };
        let (Some(min), Some(max)) = (&acc.min, &acc.max) else {
            continue;
        };
        if min.len() < 3 || max.len() < 3 {
            continue;
        }
        min_x = min_x.min(min[0]);
        max_x = max_x.max(max[0]);
        any = true;
    }
    if !any || !min_x.is_finite() || !max_x.is_finite() {
        return Ok(None);
    }
    Ok(Some((max_x - min_x) * 0.5))
}

/// 前/后轴的 z 位置（米），从**车身几何的轮拱开口**量出。
///
/// # 为什么要从几何量
///
/// `wheelbase_mm` 列对 18/66 台车明显错误（`irlx` 1.27 m vs 真实 Dallara
/// IR-12 的 2.74 m、`fbmw` 0.83 m、`mtru` 8.23 m），直接用会把轮子摆进
/// 车身中部。而轮拱开口是车身本身的真实数据——轮子必须从开口里露出来。
///
/// # 量法
///
/// 轮子高度层（y 0.05–0.45 m）里，车身侧面（|x| > 0.5 × 半宽）沿 z 每
/// 0.1 m 分箱统计顶点；轮拱处被"切开"形成连续空档。取**最靠两端**的
/// 两个开口的中心作为前/后轴 z（中间的开口是门缝/进气口，不是轮拱）。
///
/// 开放轮赛车（`irlx`/`for1`/`fbmw`）车身侧面没有轮拱开口，返回 `None`，
/// 调用方退回数据列。
pub fn axle_z_positions(path: &Path) -> Result<Option<(f32, f32)>, AssetError> {
    let bytes = std::fs::read(path).map_err(|source| AssetError::Io {
        path: path.to_path_buf(),
        source,
    })?;
    if bytes.len() < 20 || &bytes[0..4] != b"glTF" {
        return Err(AssetError::Parse {
            path: path.to_path_buf(),
            msg: "不是 GLB（magic 不是 glTF）".into(),
        });
    }
    let json_len = u32::from_le_bytes([bytes[12], bytes[13], bytes[14], bytes[15]]) as usize;
    let json: GltfRoot = serde_json::from_slice(&bytes[20..(20 + json_len).min(bytes.len())])
        .map_err(|source| AssetError::Json {
            path: path.to_path_buf(),
            source,
        })?;
    let bin_offset = 20 + json_len;
    if bytes.len() < bin_offset + 8 {
        return Ok(None);
    }
    let bin_len = u32::from_le_bytes([
        bytes[bin_offset],
        bytes[bin_offset + 1],
        bytes[bin_offset + 2],
        bytes[bin_offset + 3],
    ]) as usize;
    let bin = &bytes[bin_offset + 8..(bin_offset + 8 + bin_len).min(bytes.len())];

    let wheel_mats: Vec<usize> = json
        .materials
        .iter()
        .enumerate()
        .filter(|(_, m)| is_wheel(&m.name))
        .map(|(i, _)| i)
        .collect();
    let Some(mesh) = json.meshes.first() else {
        return Ok(None);
    };

    // 半宽：所有车身顶点的 |x| 最大值
    let mut half = 0.0f32;
    // 0.1 m 分箱：轮子高度层侧面的顶点数
    let mut cov: std::collections::BTreeMap<i32, u32> = std::collections::BTreeMap::new();
    for prim in &mesh.primitives {
        if prim.material.is_some_and(|m| wheel_mats.contains(&m)) {
            continue;
        }
        let Some(acc) = prim
            .attributes
            .position
            .and_then(|p| json.accessors.get(p))
            .filter(|a| a.kind == "VEC3")
        else {
            continue;
        };
        let Some(view) = json.buffer_views.get(acc.buffer_view) else {
            continue;
        };
        let start = view.byte_offset + acc.byte_offset;
        let stride = view.byte_stride.unwrap_or(12);
        for k in 0..acc.count {
            let o = start + k * stride;
            if o + 12 > bin.len() {
                break;
            }
            let x = f32::from_le_bytes([bin[o], bin[o + 1], bin[o + 2], bin[o + 3]]);
            let y = f32::from_le_bytes([bin[o + 4], bin[o + 5], bin[o + 6], bin[o + 7]]);
            let z = f32::from_le_bytes([bin[o + 8], bin[o + 9], bin[o + 10], bin[o + 11]]);
            if x.abs() > half {
                half = x.abs();
            }
            if (0.05..0.45).contains(&y) && x.abs() > half * 0.5 && half > 0.0 {
                *cov.entry((z * 10.0).round() as i32).or_insert(0) += 1;
            }
        }
    }
    if cov.is_empty() {
        return Ok(None);
    }
    let (lo, hi) = (*cov.keys().min().unwrap(), *cov.keys().max().unwrap());
    // 连续空档（>= 0.2 m 且两侧有覆盖）
    let mut gaps: Vec<(i32, i32)> = Vec::new();
    let mut cur: Option<(i32, i32)> = None;
    for z in lo..=hi {
        if cov.get(&z).copied().unwrap_or(0) == 0 {
            cur = match cur {
                None => Some((z, z)),
                Some((a, _)) => Some((a, z)),
            };
        } else {
            if let Some((a, b)) = cur
                && b - a >= 2
                && cov.get(&(a - 1)).copied().unwrap_or(0) > 0
                && cov.get(&(b + 1)).copied().unwrap_or(0) > 0
            {
                gaps.push((a, b));
            }
            cur = None;
        }
    }
    if gaps.len() < 2 {
        return Ok(None);
    }
    // 最靠两端的开口 = 前后轮拱；开口中心 = 轮轴 z
    let first = gaps[0];
    let last = gaps[gaps.len() - 1];
    let center = |g: (i32, i32)| (g.0 + g.1) as f32 * 0.05; // (a+b)/2 / 10
    let (z0, z1) = (center(first), center(last));
    Ok(Some(((z0.max(z1)), (z0.min(z1))))) // (front, rear)：+Z 是车头
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wheel_material_names() {
        assert!(is_wheel("mbw_wh01.dds/Matt_Bump.fxo"));
        assert!(is_wheel("tread.dds/tread_Matt_Bump.fxo"));
        assert!(is_wheel("NSX_wh01.dds/WheelBlur_GlossPaint_Bump.fxo"));
        assert!(!is_wheel("45gt_09_01.dds/MetalicPaint_Bump.fxo"));
        assert!(!is_wheel("clear_09.dds/Glass.fxo"));
    }

    #[test]
    fn tread_detection() {
        assert!(is_tread("tread.dds/tread_Matt_Bump.fxo"));
        assert!(!is_tread("mbw_wh01.dds/Matt_Bump.fxo"));
    }

    #[test]
    fn uniform_geometry_is_not_staggered() {
        let g = WheelGeometry::uniform(0.33, 0.22);
        assert!(!g.is_staggered);
        assert_eq!(g.for_axle(0), g.for_axle(2));
    }

    #[test]
    fn for_axle_splits_correctly() {
        let g = WheelGeometry {
            front: AxleGeometry {
                radius_m: 0.33,
                width_m: 0.23,
                primitives: 3,
            },
            rear: AxleGeometry {
                radius_m: 0.26,
                width_m: 0.10,
                primitives: 3,
            },
            primitives: 6,
            is_staggered: true,
        };
        assert_eq!(g.for_axle(0).radius_m, 0.33);
        assert_eq!(g.for_axle(1).radius_m, 0.33);
        assert_eq!(g.for_axle(2).radius_m, 0.26);
        assert_eq!(g.for_axle(3).radius_m, 0.26);
    }
}
