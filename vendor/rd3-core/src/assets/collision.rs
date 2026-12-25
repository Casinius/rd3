//! `collision.obj` 解析：三角汤 + 每三角形一个路面索引。
//!
//! 为什么用 OBJ 而不是 `collision.json`：两者三角形数一致（`uk11/rai` 都是 29,326），
//! 但 OBJ 按 `g <SURFACE>` 分组，1 次线性扫描就拿到 `tri -> surface` 映射；
//! `collision.json` 有 1.2 MB 的 `verticesData`/`trianglesData` 大数组要过 serde，没必要。
//!
//! OBJ 是 `clocksign` 绕序（坐标不动、三角形绕序反转），右手系 Y-up，米。
//! 射线求交是双面的，所以绕序不影响命中，只影响法线符号——法线会按“朝射线来向”翻转。

use std::path::Path;

use glam::Vec3;

use super::{AssetError, Bounds, SurfaceTable, TrackManifest};

#[derive(Debug, Clone)]
pub struct SurfaceGroup {
    pub name: String,
    pub surface_index: u8,
    /// 该路面的第一个三角形（`tri_surface` 的游标）。
    pub first_tri: u32,
    pub triangles: u32,
}

#[derive(Debug, Clone)]
pub struct CollisionMesh {
    pub positions: Vec<Vec3>,
    pub indices: Vec<[u32; 3]>,
    /// `tri_surface[i]` 是三角形 `i` 的路面索引，长度恒等于 `indices.len()`。
    pub tri_surface: Vec<u8>,
    pub groups: Vec<SurfaceGroup>,
    /// OBJ 里写成 `f` 但被跳过（退化、索引越界）的数量，非 0 说明数据有问题。
    pub dropped_faces: u32,
    pub bounds: Bounds,
}

impl CollisionMesh {
    pub fn from_obj(
        path: &Path,
        manifest: &TrackManifest,
        surfaces: &SurfaceTable,
    ) -> Result<Self, AssetError> {
        let text = std::fs::read_to_string(path).map_err(|source| AssetError::Io {
            path: path.to_path_buf(),
            source,
        })?;
        Self::parse(&text, manifest, surfaces, path)
    }

    pub fn parse(
        text: &str,
        manifest: &TrackManifest,
        surfaces: &SurfaceTable,
        path: &Path,
    ) -> Result<Self, AssetError> {
        let mut positions: Vec<Vec3> = Vec::new();
        let mut indices: Vec<[u32; 3]> = Vec::new();
        let mut tri_surface: Vec<u8> = Vec::new();
        let mut groups: Vec<SurfaceGroup> = Vec::new();
        let mut current = 0u8;
        let mut dropped_faces = 0u32;
        let mut face_scratch: Vec<u32> = Vec::with_capacity(8);

        for line in text.lines() {
            let line = line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let mut parts = line.split_whitespace();
            match parts.next() {
                Some("v") => {
                    let mut c = [0.0f32; 3];
                    for (i, slot) in c.iter_mut().enumerate() {
                        let token = parts.next().ok_or_else(|| AssetError::Parse {
                            path: path.to_path_buf(),
                            msg: format!("顶点缺分量: {line}"),
                        })?;
                        *slot = token.parse().map_err(|_| AssetError::Parse {
                            path: path.to_path_buf(),
                            msg: format!("顶点分量非法: {line}"),
                        })?;
                        let _ = i;
                    }
                    positions.push(Vec3::from(c));
                }
                Some("g") | Some("usemtl") => {
                    let name = parts.next().unwrap_or_default();
                    current = surfaces
                        .iter()
                        .find(|s| s.name.eq_ignore_ascii_case(name))
                        .map(|s| s.index)
                        .or_else(|| {
                            manifest
                                .collision_mesh
                                .as_ref()?
                                .groups
                                .iter()
                                .find(|g| g.name.eq_ignore_ascii_case(name))
                                .map(|g| g.surface_index)
                        })
                        .unwrap_or(0);
                    if !groups.iter().any(|g| g.surface_index == current) {
                        groups.push(SurfaceGroup {
                            name: surfaces.name(current).to_string(),
                            surface_index: current,
                            first_tri: indices.len() as u32,
                            triangles: 0,
                        });
                    }
                }
                Some("f") => {
                    face_scratch.clear();
                    for token in parts {
                        let head = token.split('/').next().unwrap_or(token);
                        let raw: i64 = match head.parse() {
                            Ok(v) => v,
                            Err(_) => {
                                dropped_faces += 1;
                                face_scratch.clear();
                                break;
                            }
                        };
                        let idx = if raw < 0 {
                            positions.len() as i64 + raw
                        } else {
                            raw - 1
                        };
                        if idx < 0 || idx as usize >= positions.len() {
                            dropped_faces += 1;
                            face_scratch.clear();
                            break;
                        }
                        face_scratch.push(idx as u32);
                    }
                    if face_scratch.len() < 3 {
                        continue;
                    }
                    for w in 1..face_scratch.len() - 1 {
                        let tri = [face_scratch[0], face_scratch[w], face_scratch[w + 1]];
                        if tri[0] == tri[1] || tri[1] == tri[2] || tri[0] == tri[2] {
                            dropped_faces += 1;
                            continue;
                        }
                        indices.push(tri);
                        tri_surface.push(current);
                        if let Some(g) = groups.iter_mut().find(|g| g.surface_index == current) {
                            g.triangles += 1;
                        } else {
                            groups.push(SurfaceGroup {
                                name: surfaces.name(current).to_string(),
                                surface_index: current,
                                first_tri: indices.len() as u32 - 1,
                                triangles: 1,
                            });
                        }
                    }
                }
                _ => {}
            }
        }

        if indices.is_empty() {
            return Err(AssetError::Parse {
                path: path.to_path_buf(),
                msg: "OBJ 里没有三角形".into(),
            });
        }

        // 让每个 group 的 first_tri 真正指向其首个三角形（上面是按首次出现顺序记的）
        groups.sort_by_key(|g| g.first_tri);
        for g in &mut groups {
            g.first_tri = tri_surface
                .iter()
                .position(|&s| s == g.surface_index)
                .unwrap_or(0) as u32;
        }

        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        for p in &positions {
            min = min.min(*p);
            max = max.max(*p);
        }

        Ok(Self {
            positions,
            indices,
            tri_surface,
            groups,
            dropped_faces,
            bounds: Bounds {
                min: min.to_array(),
                max: max.to_array(),
            },
        })
    }

    pub fn triangle(&self, i: u32) -> [Vec3; 3] {
        let [a, b, c] = self.indices[i as usize];
        [
            self.positions[a as usize],
            self.positions[b as usize],
            self.positions[c as usize],
        ]
    }

    /// Query chassis geometry only; response belongs to `sim`. Ground triangles
    /// are excluded before narrow phase as well as by the final contact normal:
    /// a road triangle edge must not masquerade as a horizontal chassis barrier.
    pub fn chassis_contacts(
        &self,
        bvh: &crate::geom::Bvh,
        surfaces: &SurfaceTable,
        chassis: &crate::sim::ChassisBox,
        out: &mut Vec<crate::sim::ChassisContact>,
    ) {
        use parry3d::{math::Pose3, query::contact, shape::Triangle};
        let cuboid = chassis.cuboid();
        let bounds = cuboid.aabb(&chassis.pose);
        let margin = Vec3::splat(chassis.prediction);
        let mut candidates = Vec::new();
        bvh.query_aabb(bounds.mins - margin, bounds.maxs + margin, &mut candidates);
        for i in candidates {
            let [a, b, c] = self.triangle(i);
            // Only explicitly designated wall materials block the chassis; steep
            // terrain/road-edge triangles remain suspension/road geometry.
            if !surfaces.get(self.tri_surface[i as usize]).wall {
                continue;
            }
            let face = (b - a).cross(c - a).normalize_or_zero();
            if face.length_squared() < 0.5 || face.y.abs() > 0.7 {
                continue;
            }
            if let Ok(Some(hit)) = contact(
                &chassis.pose,
                &cuboid,
                &Pose3::identity(),
                &Triangle::new(a, b, c),
                chassis.prediction,
            ) {
                // Parry normal1 points chassis -> triangle; response needs the reverse.
                let normal = -hit.normal1;
                if normal.y.abs() > 0.7 {
                    continue;
                }
                out.push(crate::sim::ChassisContact {
                    point: (hit.point1 + hit.point2) * 0.5,
                    normal,
                    penetration: -hit.dist,
                });
            }
        }
        crate::sim::reduce_chassis_contacts(out);
    }

    /// 每个路面的三角形数量，按索引升序。
    pub fn surface_counts(&self) -> Vec<(u8, u32)> {
        let mut counts = vec![
            0u32;
            self.tri_surface
                .iter()
                .copied()
                .max()
                .map_or(1, |m| m as usize + 1)
        ];
        for &s in &self.tri_surface {
            counts[s as usize] += 1;
        }
        counts
            .iter()
            .copied()
            .enumerate()
            .filter(|(_, c)| *c > 0)
            .map(|(i, c)| (i as u8, c))
            .collect()
    }
}
