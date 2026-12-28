//! 把车体 GLB 切成「车身 + 4 个轮子」。
//!
//! # 为什么必须切
//!
//! 车 GLB 是**单个 mesh 多 primitive**，轮子只是其中 12 个 primitive（占三角形 21.6%）。
//! 不切出来，轮子无法转向、无法滚动——车就永远像个焊死的模型。
//!
//! # 切法
//!
//! 轮子 primitive 在 `meshes[0].primitives[]` 里**连续成组**。全 97 个 GLB 实测到的组大小模式：
//!
//! | 模式 | 个数 |
//! | --- | ---: |
//! | `(3,3,3,3)` | 86 |
//! | `(1,2,1,2,1,2,1,2)` | 8 |
//! | `(1,3,3,3,3)` | 2 |
//! | `(1,2,3,1,2,3)` | 1 |
//!
//! 后三种里 `1` 是 `WheelBlur` 层，它紧跟在自己的轮子后面。所以按
//! 「非轮子 primitive 作为分隔符」切出的**连续段**，再把相邻的 `(1,2)` 合并，就得到 4 组。
//!
//! # 前后轴判定：用 parts.json 的帧平移
//!
//! 实测轮子包围盒中心：`x = ±0.04 / ±0.11`（左右镜像）、**`z ≈ 0.000`（前后重合）**。
//! 轮心位置由游戏运行时的 part 系统摆放，没有烘焙进包围盒；但同目录的
//! `cars/parts.json` 保存了每个 part 的帧平移：
//!
//! * 66/66 台车损坏盒 `front_reference_z > 0 > rear_reference_z`（如 `45gt`：
//!   +2.19 / -2.19），与车身几何 z 范围 `[-2.195, +2.141]` 一致；
//! * 因此 **+Z 是车头，-Z 是车尾**，按轮组所属 primitive 的帧 z 符号即可
//!   确定前后轴（后轮更大的车也不再反转）；
//! * 左右仍由组中心 `x` 的符号判定。
//!
//! 只有在 `parts.json` 缺失/无法解析时才退回旧的直径聚类（大轮=前轮）兜底。

use std::path::Path;

use serde::Deserialize;

use super::AssetError;
use super::wheels::part_frame_z_for_primitives;

/// 轮组（一个轮子的所有 primitive）。
#[derive(Debug, Clone, PartialEq)]
pub struct WheelGroup {
    /// 该轮在 `meshes[0].primitives[]` 里的索引集合，**升序**。
    pub primitives: Vec<u32>,
    /// 组内最大直径（米），用于核对是否与 `WheelGeometry` 一致。
    pub diameter_m: f32,
    /// 组中心 x（取 |x| 最大的 primitive）。局部坐标，通常与 p3d 实际左右侧同号；
    /// 但轮辋面内偏的车型（例如 F1）可能相反，判左右要用 app 的 p3d 帧 `t.x`。
    pub center_x: f32,
    /// 轮轴所在的 x 偏移（米）：取组内**胎面** primitive 的包围盒中心 x。
    ///
    /// 与 `center_x` 不同：`WheelBlur` 面片在轮子外侧（|x| 更大），
    /// 胎面贴着轮轴。所以轮心修正要用 `axle_x`，`center_x` 只用于判左右。
    /// 没有胎面 primitive 时退回 `center_x`。
    pub axle_x: f32,
    /// 轮辋面片（`WheelBlur` 材质）法线的局部 X 符号：
    /// `+1` = 外侧面朝 +X，`-1` = 朝 -X，`0` = 没找到轮辋面片。
    /// 仅用于诊断；法线方向可能因网格绕序朝内（F1 就是），不能单独决定翻转。
    pub outer_x_sign: i8,
    /// 轮辋面片中心的局部 X（米）。组吸收完附属件后从 `WheelBlur` 重新计算；
    /// `None` = 该组没有轮辋面片。app 用它和 p3d 实际左右侧比较来判“面朝内”。
    pub rim_center_x: Option<f32>,
}

/// 一台车的网格切分结果。
#[derive(Debug, Clone, PartialEq)]
pub struct WheelSplit {
    /// 非轮子的 primitive 索引（车身、玻璃、驾驶员、引擎盖……）。
    pub body: Vec<u32>,
    /// 4 个轮组，顺序固定为 `[FL, FR, RL, RR]`。
    pub wheels: [WheelGroup; 4],
    /// 原始分组顺序（未重排），用于诊断"前后假设是否可能反了"。
    pub raw_order: Vec<WheelGroup>,
}

/// 读取 accessor 的 VEC3 float 数据（受限到 bufferView 边界）。
fn read_vec3(root: &GltfRoot, bin: &[u8], index: usize) -> Option<Vec<[f32; 3]>> {
    let acc = root.accessors.get(index)?;
    if acc.kind != "VEC3" || acc.component_type? != 5126 {
        return None;
    }
    let bv = root.buffer_views.get(acc.buffer_view?)?;
    let count = acc.count?;
    let stride = bv.byte_stride.unwrap_or(12).max(12);
    let start = bv.byte_offset + acc.byte_offset.unwrap_or(0);
    if start + stride * count > bv.byte_offset + bv.byte_length
        || start + stride * count > bin.len()
    {
        return None;
    }
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let off = start + i * stride;
        let x = f32::from_le_bytes(bin[off..off + 4].try_into().ok()?);
        let y = f32::from_le_bytes(bin[off + 4..off + 8].try_into().ok()?);
        let z = f32::from_le_bytes(bin[off + 8..off + 12].try_into().ok()?);
        out.push([x, y, z]);
    }
    Some(out)
}

fn read_indices(root: &GltfRoot, bin: &[u8], index: usize) -> Option<Vec<u32>> {
    let acc = root.accessors.get(index)?;
    if acc.kind != "SCALAR" {
        return None;
    }
    let bv = root.buffer_views.get(acc.buffer_view?)?;
    let count = acc.count?;
    let comp = acc.component_type?;
    let size = match comp {
        5121 => 1,
        5123 => 2,
        5125 => 4,
        _ => return None,
    };
    let stride = bv.byte_stride.unwrap_or(size).max(size);
    let start = bv.byte_offset + acc.byte_offset.unwrap_or(0);
    if start + stride * count > bv.byte_offset + bv.byte_length
        || start + stride * count > bin.len()
    {
        return None;
    }
    let mut out = Vec::with_capacity(count);
    for i in 0..count {
        let off = start + i * stride;
        let v = match comp {
            5121 => bin[off] as u32,
            5123 => u16::from_le_bytes(bin[off..off + 2].try_into().ok()?) as u32,
            _ => u32::from_le_bytes(bin[off..off + 4].try_into().ok()?),
        };
        out.push(v);
    }
    Some(out)
}

/// 轮辋面片（`WheelBlur` 材质）法线的局部 ±X 面积投票。返回值 `+1/-1/0`。
///
/// 之前这里筛的是“`_wh0` 且不是 WheelBlur/tread”，实际命中的是胎侧 `Matt`，
/// 导致 gttu 后轴、4wdr 等被误翻、轮毂面朝内。现在只信 WheelBlur 轮辋面片。
fn rim_outer_x_sign(root: &GltfRoot, bin: &[u8], prims: &[u32]) -> i8 {
    let Some(mesh) = root.meshes.first() else {
        return 0;
    };
    let mut positive = 0.0f32;
    let mut negative = 0.0f32;
    for &pi in prims {
        let Some(prim) = mesh.primitives.get(pi as usize) else {
            continue;
        };
        let name = prim
            .material
            .and_then(|m| root.materials.get(m))
            .map(|m| m.name.to_ascii_lowercase())
            .unwrap_or_default();
        if !name.contains("wheelblur") {
            continue;
        }
        let Some(pos) = prim
            .attributes
            .position
            .and_then(|a| read_vec3(root, bin, a))
        else {
            continue;
        };
        let normals = prim.attributes.normal.and_then(|a| read_vec3(root, bin, a));
        let indices = prim
            .indices
            .and_then(|a| read_indices(root, bin, a))
            .unwrap_or_else(|| (0..pos.len() as u32).collect());
        for tri in indices.chunks_exact(3) {
            let (ia, ib, ic) = (tri[0] as usize, tri[1] as usize, tri[2] as usize);
            let (Some(a), Some(b), Some(c)) = (pos.get(ia), pos.get(ib), pos.get(ic)) else {
                continue;
            };
            let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
            let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
            let cross = [
                u[1] * v[2] - u[2] * v[1],
                u[2] * v[0] - u[0] * v[2],
                u[0] * v[1] - u[1] * v[0],
            ];
            let area =
                0.5 * (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
            if area < 1e-12 {
                continue;
            }
            let nx = if let Some(normals) = normals.as_ref() {
                let (Some(na), Some(nb), Some(nc)) =
                    (normals.get(ia), normals.get(ib), normals.get(ic))
                else {
                    continue;
                };
                let sum = [
                    na[0] + nb[0] + nc[0],
                    na[1] + nb[1] + nc[1],
                    na[2] + nb[2] + nc[2],
                ];
                let len = (sum[0] * sum[0] + sum[1] * sum[1] + sum[2] * sum[2]).sqrt();
                if len > 1e-9 {
                    sum[0] / len
                } else {
                    cross[0] / (area * 2.0)
                }
            } else {
                cross[0] / (area * 2.0)
            };
            if nx > 0.6 {
                positive += area;
            } else if nx < -0.6 {
                negative += area;
            }
        }
    }
    if positive > negative * 1.1 {
        1
    } else if negative > positive * 1.1 {
        -1
    } else {
        0
    }
}

impl WheelSplit {
    /// 该轮组是否被判定为前轴。
    pub fn is_front(&self, wheel: usize) -> bool {
        wheel < 2
    }

    /// 轮组编号 → 局部坐标系的轮位（与 `VehicleSpec::wheel_positions` 一致）。
    pub fn label(wheel: usize) -> &'static str {
        match wheel {
            0 => "FL",
            1 => "FR",
            2 => "RL",
            _ => "RR",
        }
    }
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
struct BufferView {
    #[serde(default, rename = "byteOffset")]
    byte_offset: usize,
    #[serde(default, rename = "byteLength")]
    byte_length: usize,
    #[serde(default, rename = "byteStride")]
    byte_stride: Option<usize>,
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
    #[serde(default)]
    indices: Option<usize>,
}

#[derive(Deserialize, Default)]
struct Attributes {
    #[serde(default, rename = "POSITION")]
    position: Option<usize>,
    #[serde(default, rename = "NORMAL")]
    normal: Option<usize>,
}

#[derive(Deserialize)]
struct Accessor {
    #[serde(default)]
    min: Option<Vec<f32>>,
    #[serde(default)]
    max: Option<Vec<f32>>,
    #[serde(default, rename = "type")]
    kind: String,
    #[serde(default, rename = "bufferView")]
    buffer_view: Option<usize>,
    #[serde(default, rename = "byteOffset")]
    byte_offset: Option<usize>,
    #[serde(default, rename = "componentType")]
    component_type: Option<u32>,
    #[serde(default)]
    count: Option<usize>,
}

fn is_wheel(name: &str) -> bool {
    let lower = name.to_ascii_lowercase();
    lower.contains("_wh0") || lower.contains("tread") || lower.contains("wheel")
}

fn gltf_json(path: &Path) -> Result<(GltfRoot, Vec<u8>), AssetError> {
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
    let mut offset = 12usize;
    let mut json = None;
    let mut bin = Vec::new();
    while offset + 8 <= bytes.len() {
        let len = u32::from_le_bytes([
            bytes[offset],
            bytes[offset + 1],
            bytes[offset + 2],
            bytes[offset + 3],
        ]) as usize;
        let ty = u32::from_le_bytes([
            bytes[offset + 4],
            bytes[offset + 5],
            bytes[offset + 6],
            bytes[offset + 7],
        ]);
        let start = offset + 8;
        let end = (start + len).min(bytes.len());
        if ty == 0x4E4F534A {
            json = Some(
                serde_json::from_slice(&bytes[start..end]).map_err(|source| AssetError::Json {
                    path: path.to_path_buf(),
                    source,
                })?,
            );
        } else if ty == 0x004E4942 {
            bin = bytes[start..end].to_vec();
        }
        offset = start + len;
    }
    let root = json.ok_or_else(|| AssetError::Parse {
        path: path.to_path_buf(),
        msg: "GLB 缺少 JSON chunk".into(),
    })?;
    Ok((root, bin))
}

impl WheelSplit {
    /// 从一个车体 GLB 切成车身 + 4 轮。
    ///
    /// 找不到恰好 4 组时返回 `None`（宁可退回"整车一体"，也不猜错误映射）。
    pub fn from_glb(path: &Path) -> Result<Option<Self>, AssetError> {
        let (root, bin) = gltf_json(path)?;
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
        let Some(mesh) = root.meshes.first() else {
            return Ok(None);
        };

        // 每个 primitive 的几何摘要
        struct Info {
            is_wheel: bool,
            center_x: f32,
            diameter: f32,
        }
        let info: Vec<Info> = mesh
            .primitives
            .iter()
            .map(|prim| {
                let wheel = prim.material.is_some_and(|m| wheel_mats.contains(&m));
                let (mut center_x, mut diameter) = (0.0f32, 0.0f32);
                if let Some(acc) = prim
                    .attributes
                    .position
                    .and_then(|p| root.accessors.get(p))
                    .filter(|acc| acc.kind == "VEC3")
                    && let (Some(min), Some(max)) = (&acc.min, &acc.max)
                    && min.len() >= 3
                    && max.len() >= 3
                {
                    center_x = (min[0] + max[0]) * 0.5;
                    diameter = (max[1] - min[1]).max(max[2] - min[2]);
                }
                Info {
                    is_wheel: wheel,
                    center_x,
                    diameter,
                }
            })
            .collect();
        let frame_zs = part_frame_z_for_primitives(path);

        // 车身 primitive = 所有非轮子
        let mut body: Vec<u32> = info
            .iter()
            .enumerate()
            .filter(|(_, i)| !i.is_wheel)
            .map(|(i, _)| i as u32)
            .collect();

        // ---- 切组：连续段 → 剔除散落 → 同侧合并 ----
        //
        // 实测 4 种分段模式（全 97 个 GLB）：
        //
        // | 段大小 | 个数 | 含义 |
        // | --- | ---: | --- |
        // | `(3,3,3,3)` | 86 | 正好 4 组 |
        // | `(1,2,1,2,1,2,1,2)` | 8 | 模糊层独立成段，需两两合并 |
        // | `(1,3,3,3,3)` | 2 | 首段无胎面 = 散落材质，剔除 |
        // | `(1,2,3,1,2,3)` | 1 | 模糊+轮辋+胎面，按同侧合并 |
        //
        // 判据：**含胎面的段才是真轮组**；其余散落段剔除。
        let is_tread_of = |p: u32| {
            mesh.primitives[p as usize].material.is_some_and(|m| {
                root.materials[m]
                    .name
                    .to_ascii_lowercase()
                    .contains("tread")
            })
        };
        let max_abs_x = |prims: &[u32]| -> f32 {
            prims
                .iter()
                .map(|&p| info[p as usize].center_x.abs())
                .fold(0.0f32, f32::max)
        };

        // 1) 先按"非轮子 primitive"切连续段
        let mut segs: Vec<Vec<u32>> = Vec::new();
        let mut cur: Vec<u32> = Vec::new();
        for (i, inf) in info.iter().enumerate() {
            if inf.is_wheel {
                cur.push(i as u32);
            } else if !cur.is_empty() {
                segs.push(cur.clone());
                cur.clear();
            }
        }
        if !cur.is_empty() {
            segs.push(cur);
        }

        // 2) 剔除不含胎面的段（散落材质）
        segs.retain(|s| s.iter().any(|&p| is_tread_of(p)));

        // 3) 同侧相邻段合并，直到剩 4 段
        while segs.len() > 4 {
            let mut best: Option<(usize, f32)> = None;
            for i in 0..segs.len() - 1 {
                let d = (max_abs_x(&segs[i]) - max_abs_x(&segs[i + 1])).abs();
                if best.is_none_or(|(_, bd)| d < bd) {
                    best = Some((i, d));
                }
            }
            let Some((i, _)) = best else { break };
            let mut merged = segs[i].clone();
            merged.extend(segs[i + 1].iter().copied());
            merged.sort_unstable();
            segs[i] = merged;
            segs.remove(i + 1);
        }
        if segs.len() != 4 {
            return Ok(None);
        }

        let groups: Vec<WheelGroup> = segs
            .iter()
            .map(|prims| {
                let ds: Vec<f32> = prims.iter().map(|&p| info[p as usize].diameter).collect();
                let xs: Vec<f32> = prims.iter().map(|&p| info[p as usize].center_x).collect();
                // 轮轴 x：优先胎面 primitive 的中心 x（贴轮轴）；没有则退回组中心
                let tread_xs: Vec<f32> = prims
                    .iter()
                    .filter(|&&p| is_tread_of(p))
                    .map(|&p| info[p as usize].center_x)
                    .collect();
                let axle_x = if tread_xs.is_empty() {
                    xs.iter()
                        .copied()
                        .max_by(|a, b| a.abs().total_cmp(&b.abs()))
                        .unwrap_or(0.0)
                } else {
                    tread_xs.iter().sum::<f32>() / tread_xs.len() as f32
                };
                WheelGroup {
                    primitives: prims.clone(),
                    diameter_m: ds.iter().copied().fold(0.0f32, f32::max),
                    center_x: xs
                        .iter()
                        .copied()
                        .max_by(|a, b| a.abs().total_cmp(&b.abs()))
                        .unwrap_or(0.0),
                    axle_x,
                    outer_x_sign: rim_outer_x_sign(&root, &bin, prims),
                    rim_center_x: None,
                }
            })
            .collect();

        // ---- 配对：优先按 parts 帧 z（+Z 前 / -Z 后），否则按直径 ----
        //
        // 有 parts.json 时，四组轮子的真实前后轴直接由帧平移 z 的符号给出：
        // +Z 是车头、-Z 是车尾（全 66 台车损坏盒 fFrontZ>0>fRearZ，且与车身
        // 几何一致）。这样后轮更大的车（60gp/spri/goka 等）仍按实际位置编号，
        // 不会被旧的“大轮=前轮”约定反转，导致物理轮半径与视觉模型转速不符。
        //
        // 没有 parts.json 时退回旧配对：直径相同（±2 mm）的是同一轴，取直径
        // 较大的一对当“前轴”（赛车惯例，但实测 23/66 台后轮更大，只是兜底）。
        let order_lr = |i: usize, j: usize| -> (usize, usize) {
            let (ai, aj) = (groups[i].axle_x, groups[j].axle_x);
            if (ai - aj).abs() > 1e-4 {
                if ai < aj { (i, j) } else { (j, i) }
            } else if i < j {
                (i, j)
            } else {
                (j, i)
            }
        };

        let group_frame_z: Vec<Option<f32>> = groups
            .iter()
            .map(|g| {
                g.primitives
                    .iter()
                    .find_map(|&p| {
                        if is_tread_of(p) {
                            frame_zs
                                .as_ref()
                                .and_then(|zs| zs.get(p as usize).copied().flatten())
                        } else {
                            None
                        }
                    })
                    .or_else(|| {
                        g.primitives.iter().find_map(|&p| {
                            frame_zs
                                .as_ref()
                                .and_then(|zs| zs.get(p as usize).copied().flatten())
                        })
                    })
            })
            .collect();
        let front_parts: Vec<usize> = (0..groups.len())
            .filter(|&i| group_frame_z[i].is_some_and(|z| z > 0.0))
            .collect();
        let rear_parts: Vec<usize> = (0..groups.len())
            .filter(|&i| group_frame_z[i].is_some_and(|z| z < 0.0))
            .collect();

        let (fl, fr, rl, rr) = if front_parts.len() == 2 && rear_parts.len() == 2 {
            let (fl, fr) = order_lr(front_parts[0], front_parts[1]);
            let (rl, rr) = order_lr(rear_parts[0], rear_parts[1]);
            (fl, fr, rl, rr)
        } else {
            // 旧兜底：同径配对（含同侧异号惩罚），大轮对当前轴。
            let side_of = |gi: usize| -> f32 {
                let cx = groups[gi].center_x;
                if cx < -0.01 {
                    -1.0
                } else if cx > 0.01 {
                    1.0
                } else {
                    0.0
                }
            };
            let pairings: [[(usize, usize); 2]; 3] =
                [[(0, 1), (2, 3)], [(0, 2), (1, 3)], [(0, 3), (1, 2)]];
            let cost = |p: &[(usize, usize); 2]| -> f32 {
                p.iter()
                    .map(|(i, j)| {
                        let d = (groups[*i].diameter_m - groups[*j].diameter_m).abs();
                        let (si, sj) = (side_of(*i), side_of(*j));
                        if si != 0.0 && sj != 0.0 && si == sj {
                            d + 0.05
                        } else {
                            d
                        }
                    })
                    .sum()
            };
            let best = pairings
                .iter()
                .min_by(|a, b| cost(a).total_cmp(&cost(b)))
                .expect("至少一种配对");
            let mut pairs: Vec<(usize, usize, f32)> = best
                .iter()
                .map(|(i, j)| {
                    (
                        *i,
                        *j,
                        (groups[*i].diameter_m + groups[*j].diameter_m) * 0.5,
                    )
                })
                .collect();
            if pairs.len() != 2 {
                return Ok(None);
            }
            pairs.sort_by(|a, b| b.2.total_cmp(&a.2));
            let (f_i, f_j, _) = pairs[0];
            let (r_i, r_j, _) = pairs[1];
            let (fl, fr) = order_lr(f_i, f_j);
            let (rl, rr) = order_lr(r_i, r_j);
            (fl, fr, rl, rr)
        };

        let mut wheels = [
            groups[fl].clone(),
            groups[fr].clone(),
            groups[rl].clone(),
            groups[rr].clone(),
        ];

        // ---- 吸收"原点归位"的轮子附属件 ----
        //
        // 车体 GLB 里很多部件是原点归位导出的（刹车盘、卡钳、轮毂罩等）：
        // 几何中心在 (0,0,0) 附近，但游戏里应跟轮子走。只按材质名
        // （`_wh0`/`tread`/`wheel`）抓轮子会把它们留在车身里，4 份拷贝叠在
        // 原点——这就是"车身各部分配合不对劲/一坨"的来源之一。
        //
        // 判据（保守）：
        // * 非轮子材质、驾驶员/内饰/玻璃除外；
        // * 包围盒中心在原点附近（|x|,|y|,|z| < 0.25 m）；
        // * 尺寸像轮子附属件（直径 0.15–1.3 m，厚度 < 0.45 m）；
        // * 与某个轮组的 primitive 索引距离 ≤ 6（车模里轮组是连续块，
        //   附属件紧挨着自己的轮子）。
        //
        // 归到**索引距离最近**的轮组；平局时归给"自己紧挨在前面"的那组
        // （实测 45gt 的轮罩 prim 38/42/46/50 分别紧贴 39/43/47/51 之前）。
        let is_origin_wheel_part = |idx: usize| -> bool {
            let inf = &info[idx];
            if inf.is_wheel {
                return false;
            }
            let prim = &mesh.primitives[idx];
            let mat_name = prim
                .material
                .and_then(|m| root.materials.get(m))
                .map(|m| m.name.to_ascii_lowercase())
                .unwrap_or_default();
            if [
                "drv", "driver", "interior", "seat", "cockpit", "steer", "helmet",
            ]
            .iter()
            .any(|k| mat_name.contains(k))
            {
                return false;
            }
            if mat_name.contains("glass") {
                return false;
            }
            let Some(acc) = prim
                .attributes
                .position
                .and_then(|p| root.accessors.get(p))
                .filter(|acc| acc.kind == "VEC3")
            else {
                return false;
            };
            let (Some(min), Some(max)) = (&acc.min, &acc.max) else {
                return false;
            };
            if min.len() < 3 || max.len() < 3 {
                return false;
            }
            let cx = (min[0] + max[0]) * 0.5;
            let cy = (min[1] + max[1]) * 0.5;
            let cz = (min[2] + max[2]) * 0.5;
            let sx = (max[0] - min[0]).abs();
            let sy = (max[1] - min[1]).abs();
            let sz = (max[2] - min[2]).abs();
            let diam = sy.max(sz);
            cx.abs() < 0.25
                && cy.abs() < 0.25
                && cz.abs() < 0.25
                && diam > 0.15
                && diam < 1.3
                && sx < 0.45
        };
        let claimed: std::collections::HashSet<u32> = wheels
            .iter()
            .flat_map(|w| w.primitives.iter().copied())
            .collect();
        const MAX_DIST: usize = 6;
        let mut absorbed: Vec<u32> = Vec::new();
        for idx in 0..info.len() {
            let pi = idx as u32;
            if claimed.contains(&pi) || !is_origin_wheel_part(idx) {
                continue;
            }
            // 找索引距离最近的轮组
            let mut best: Option<(usize, f32, bool)> = None; // (组, 距离, 紧挨在组前)
            for (gi, w) in wheels.iter().enumerate() {
                let d = w
                    .primitives
                    .iter()
                    .map(|&p| (idx as f32 - p as f32).abs())
                    .fold(f32::INFINITY, f32::min);
                if d > MAX_DIST as f32 {
                    continue;
                }
                let precedes = w.primitives.iter().map(|&p| p as usize).min() > Some(idx);
                match best {
                    None => best = Some((gi, d, precedes)),
                    Some((_, bd, bp)) => {
                        if d < bd || (d == bd && !bp && precedes) {
                            best = Some((gi, d, precedes));
                        }
                    }
                }
            }
            if let Some((gi, _, _)) = best {
                wheels[gi].primitives.push(pi);
                wheels[gi].primitives.sort_unstable();
                absorbed.push(pi);
            }
        }
        if !absorbed.is_empty() {
            body.retain(|p| !absorbed.contains(p));
        }

        // 轮辋面片可能在吸收“原点归位”附属件时才进入组，必须在这之后重算。
        // 只认 WheelBlur（轮辋面），不要退回胎面中心。
        let wheelblur_center_x = |p: u32| -> Option<f32> {
            let prim = mesh.primitives.get(p as usize)?;
            let name = prim
                .material
                .and_then(|m| root.materials.get(m))
                .map(|m| m.name.to_ascii_lowercase())
                .unwrap_or_default();
            if !name.contains("wheelblur") {
                return None;
            }
            info.get(p as usize).map(|i| i.center_x)
        };
        for w in wheels.iter_mut() {
            let mut rim_xs: Vec<f32> = w
                .primitives
                .iter()
                .filter_map(|&p| wheelblur_center_x(p))
                .collect();
            w.rim_center_x = if rim_xs.is_empty() {
                None
            } else {
                // 一个轮一般只有一个面片；多个时取 |x| 最大的圆盘。
                rim_xs.sort_by(|a, b| a.abs().total_cmp(&b.abs()));
                Some(*rim_xs.last().unwrap())
            };
        }

        Ok(Some(Self {
            body,
            wheels,
            raw_order: groups,
        }))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn wheel_material_detection() {
        assert!(is_wheel("mbw_wh01.dds/Matt_Bump.fxo"));
        assert!(is_wheel("tread.dds/tread_Matt_Bump.fxo"));
        assert!(!is_wheel("45gt_09_01.dds/GlossPaint_Bump.fxo"));
    }

    #[test]
    fn rim_face_normals_are_detected() {
        let root = crate::assets::AssetRoot::from_env();
        for glb in [
            "cars/4wdr/EV4.glb",
            "cars/45gt/196.glb",
            "cars/gttu/360.glb",
            "cars/bgtx/C5R.glb",
            "cars/for1/F27.glb",
        ] {
            let split = WheelSplit::from_glb(&root.path(glb))
                .unwrap()
                .unwrap_or_else(|| panic!("{glb} wheel split"));
            let signs: Vec<_> = split.wheels.iter().map(|w| w.outer_x_sign).collect();
            println!(
                "{glb}: rim normals {signs:?} rim_centers {:?} centers {:?}",
                split
                    .wheels
                    .iter()
                    .map(|w| w.rim_center_x)
                    .collect::<Vec<_>>(),
                split.wheels.iter().map(|w| w.center_x).collect::<Vec<_>>()
            );
            // bgtx/C5R 的 WheelBlur 被后吸收，建组时还没有它，允许全 0；
            // 其余车型必须能识别到轮辋面法线。翻不翻由 app 用“面片位置 vs
            // p3d 左右侧”决定，不能仅凭法线（F1 的轮辋面在外侧、法线朝内）。
            if glb != "cars/bgtx/C5R.glb" {
                assert!(
                    signs.iter().all(|s| *s != 0),
                    "{glb}: 应检测到每个轮的轮辋面法线: {signs:?}"
                );
            }
            if glb == "cars/for1/F27.glb" {
                assert!(
                    split.wheels.iter().all(|w| w.rim_center_x.is_some()),
                    "for1 的轮辋面片必须进入组并参与翻转判断"
                );
            }
        }
    }

    #[test]
    fn labels_are_axle_major() {
        assert_eq!(WheelSplit::label(0), "FL");
        assert_eq!(WheelSplit::label(1), "FR");
        assert_eq!(WheelSplit::label(2), "RL");
        assert_eq!(WheelSplit::label(3), "RR");
    }
}
