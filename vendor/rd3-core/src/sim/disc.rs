//! Tire envelope. Each slice contributes at most once, regardless of mesh density.
use glam::Vec3;

const SLICES: [f32; 5] = [-0.4, -0.2, 0.0, 0.2, 0.4];

/// 同一 slice 内，路面比非路面低不超过此值时优先选路面。
///
/// 原始 collision.obj 中少量 GRASS 三角形会高于 TARMAC（实测最大约 0.37 m）。
/// 若只按 depth 取最高面，车轮会被草坪“垫起来”；这个容忍带让车在路面上
/// 忽略薄薄一层草皮，但真正爬上高草坡（差 >0.5 m）仍选草。
const SURFACE_PRIORITY_DEPTH_M: f32 = 0.5;

#[derive(Clone, Copy, Debug)]
pub struct DiscHit {
    pub point: Vec3,
    pub normal: Vec3,
    pub depth: f32,
    pub surface: u8,
    /// 该命中所在的圆盘截面索引（0..5）。
    pub slice: u8,
    /// 截面沿轮轴的偏移（m）；正方向为 `DiscPatch.axis`。
    pub offset_m: f32,
}

pub struct DiscPatch {
    center: Vec3,
    axis: Vec3,
    radius: f32,
    width: f32,
    samples: [Option<DiscHit>; 5],
    priorities: [u8; 5],
    pub(super) count: usize,
}

impl DiscPatch {
    pub fn new(center: Vec3, axis: Vec3, radius: f32, width: f32) -> Self {
        Self {
            center,
            axis: axis.normalize_or(Vec3::X),
            radius,
            width,
            samples: [None; 5],
            priorities: [0; 5],
            count: 5,
        }
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        let extent = Vec3::splat(self.radius) + self.axis.abs() * (self.width * 0.5);
        (self.center - extent, self.center + extent)
    }

    pub fn hits(&self) -> impl Iterator<Item = &DiscHit> {
        self.samples.iter().flatten()
    }

    fn slice(&self, i: usize) -> Vec3 {
        self.center + self.axis * (self.width * SLICES[i])
    }

    fn record(&mut self, i: usize, hit: DiscHit, priority: u8) {
        if hit.depth <= 0.0 {
            return;
        }
        let replace = match self.samples[i] {
            None => true,
            Some(old) => {
                let old_priority = self.priorities[i];
                if hit.depth > old.depth + SURFACE_PRIORITY_DEPTH_M {
                    true
                } else if hit.depth >= old.depth - SURFACE_PRIORITY_DEPTH_M {
                    priority > old_priority
                        || (priority == old_priority
                            && (hit.depth > old.depth
                                || (hit.depth == old.depth && hit.surface < old.surface)))
                } else {
                    false
                }
            }
        };
        if replace {
            self.samples[i] = Some(hit);
            self.priorities[i] = priority;
        }
    }

    // A plane's closest point *in the slice* is along its projected normal.
    fn plane(&mut self, i: usize, point: Vec3, normal: Vec3, surface: u8) {
        let c = self.slice(i);
        let radial = normal - self.axis * normal.dot(self.axis);
        let d = (c - point).dot(normal);
        if normal.y <= 0.5 || d < 0.0 || radial.length_squared() < 1e-6 {
            return;
        }
        let delta = radial * (d / radial.length_squared());
        self.record(
            i,
            DiscHit {
                point: c - delta,
                normal,
                depth: self.radius - delta.length(),
                surface,
                slice: i as u8,
                offset_m: self.width * SLICES[i],
            },
            0,
        );
    }

    pub fn ground(&mut self, height: f32, surface: u8) {
        for i in 0..5 {
            self.plane(i, Vec3::Y * height, Vec3::Y, surface);
        }
    }

    // Compatibility only for worlds that supply no mesh or analytical surface.
    pub(super) fn rays(&mut self, world: &(impl super::SurfaceProbe + ?Sized)) {
        self.count = 3;
        for i in [0, 2, 4] {
            if let Some(hit) = world.ray(self.slice(i), -Vec3::Y, self.radius * 2.0) {
                self.plane(i, hit.point, hit.normal.normalize_or_zero(), hit.surface);
            }
        }
    }

    pub fn triangle(&mut self, vertices: [Vec3; 3], surface: u8) {
        self.triangle_with_priority(vertices, surface, 0);
    }

    /// `priority` 高者优先；当前只给 on-road 面 1，非路面 0。
    pub fn triangle_with_priority(&mut self, vertices: [Vec3; 3], surface: u8, priority: u8) {
        let [a, b, c] = vertices;
        let mut face = (b - a).cross(c - a).normalize_or_zero();
        if face.y.abs() <= 0.5 {
            return;
        } // barriers belong to the chassis
        if face.y < 0.0 {
            face = -face;
        }
        // Work relative to the hub even on tracks far from the origin.
        let v = vertices.map(|p| p - self.center);
        let dist = v.map(|p| p.dot(self.axis));
        let tilt = face.dot(self.axis);
        let scale = (1.0 - tilt * tilt).max(0.0).sqrt();
        if scale < 1e-4 {
            return;
        }
        for (i, frac) in SLICES.iter().enumerate() {
            let offset = frac * self.width;
            let center = self.axis * offset;
            if (center - v[0]).dot(face) < 0.0 {
                continue;
            }
            let mut cuts = [Vec3::ZERO; 3];
            let mut n = 0;
            for j in 0..3 {
                let k = (j + 1) % 3;
                let d = dist[j] - offset;
                if d == 0.0 {
                    cuts[n] = v[j];
                } else if d * (dist[k] - offset) < 0.0 {
                    cuts[n] = v[j] + (v[k] - v[j]) * (d / (dist[j] - dist[k]));
                } else {
                    continue;
                }
                n += 1;
            }
            if n == 0 {
                continue;
            }
            let mut p = cuts[0];
            if n >= 2 {
                let edge = cuts[1] - p;
                let t = (center - p).dot(edge) / edge.length_squared().max(1e-15);
                p += edge * t.clamp(0.0, 1.0);
            }
            let radial = center - p;
            let d = radial.length();
            if d >= self.radius || d < 1e-6 {
                continue;
            }
            // Restore the axial component: flat faces stay vertical even with camber.
            // At a curb edge retain the radial fore/aft reaction.
            let normal = (radial * (scale / d) + self.axis * tilt).normalize_or(face);
            if normal.y > 0.5 {
                self.record(
                    i,
                    DiscHit {
                        point: self.center + p,
                        normal,
                        depth: self.radius - d,
                        surface,
                        slice: i as u8,
                        offset_m: self.width * SLICES[i],
                    },
                    priority,
                );
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    fn curb(z: f32) -> DiscPatch {
        let mut patch = DiscPatch::new(Vec3::Y * 0.33, Vec3::X, 0.33, 0.2);
        let tri = [
            Vec3::new(-1.0, 0.04, z),
            Vec3::new(1.0, 0.04, z),
            Vec3::new(0.0, 0.04, 1.0),
        ];
        patch.triangle(tri, 2);
        patch.triangle(tri, 2);
        patch
    }
    #[test]
    fn leading_edge_before_hub_and_no_double_count() {
        assert_eq!(curb(0.158).hits().count(), 0);
        let p = curb(0.157);
        assert_eq!(p.hits().count(), 5);
        assert!(p.hits().all(|h| h.normal.z < -0.4 && h.depth < 0.001));
    }
    #[test]
    fn surface_priority_ignores_thin_grass_over_tarmac() {
        let hit = |surface: u8, depth: f32| DiscHit {
            point: Vec3::ZERO,
            normal: Vec3::Y,
            depth,
            surface,
            slice: 0,
            offset_m: 0.0,
        };
        let mut p = DiscPatch::new(Vec3::Y * 0.33, Vec3::X, 0.33, 0.2);
        p.record(0, hit(0, 0.30), 1); // TARMAC (on-road)
        p.record(0, hit(2, 0.31), 0); // GRASS 高 0.1 m
        assert_eq!(p.samples[0].unwrap().surface, 0, "薄草皮不应盖过 TARMAC");

        let mut q = DiscPatch::new(Vec3::Y * 0.33, Vec3::X, 0.33, 0.2);
        q.record(0, hit(0, 0.30), 1);
        q.record(0, hit(2, 0.85), 0); // 草比路面高 0.5 m 以上
        assert_eq!(q.samples[0].unwrap().surface, 2, "高草坡应仍选草");
    }

    #[test]
    fn seam_and_camber_match_analytical_ground() {
        let mut patch = DiscPatch::new(Vec3::Y * 0.31, Vec3::new(1.0, 0.06, 0.0), 0.33, 0.2);
        let mut ground = DiscPatch::new(patch.center, patch.axis, 0.33, 0.2);
        ground.ground(0.0, 1);
        let a = Vec3::X + Vec3::Z;
        let b = Vec3::X - Vec3::Z;
        patch.triangle([a, b, -a], 1);
        patch.triangle([a, -b, -a], 1);
        assert_eq!(patch.hits().count(), 5);
        for (h, g) in patch.hits().zip(ground.hits()) {
            assert!((h.depth - g.depth).abs() < 1e-5);
            assert!(h.normal.distance(Vec3::Y) < 1e-5);
        }
    }
}
