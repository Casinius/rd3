//! 接触几何维度：轮胎包络与路面查询结果，以及载荷相关的接触印迹半长。
//!
//! # 接口契约
//! * [`DiscPatch`] 负责**几何查询**：输入一个轮心/轮轴/半径/宽度，由
//!   [`crate::sim::SurfaceProbe::wheel_contact`] 填充每个横向切片的候选接触；
//!   [`DiscPatch::hits`] 每个切片最多返回一个 [`DiscHit`]。
//! * [`ContactPatchGeometry::half_length_at`] 只负责把整轮法向载荷换算为接触印迹
//!   半长 `a(Fz)`；返回单位为米，夹在 `0.02..=0.60`。
//! * 几何层不做力、摩擦、松弛计算；接触力与摩擦各自消费 [`DiscHit`] / `a(Fz)`。
//!
//! Each slice contributes at most once, regardless of mesh density.
use glam::Vec3;

const SLICES: [f32; 5] = [-0.4, -0.2, 0.0, 0.2, 0.4];

/// 同一 slice 内，路面比非路面低不超过此值时优先选路面。
///
/// 原始 collision.obj 中少量 GRASS 三角形会高于 TARMAC（实测最大约 0.37 m）。
/// 若只按 depth 取最高面，车轮会被草坪“垫起来”；这个容忍带让车在路面上
/// 忽略薄薄一层草皮，但真正爬上高草坡（差 >0.5 m）仍选草。
const SURFACE_PRIORITY_DEPTH_M: f32 = 0.5;

/// 接触特征标签：区分胎面/胎肩接触与未来的端面/胎侧接触。
///
/// 当前几何只产生 [`ContactFeature::Tread`] 与 [`ContactFeature::Shoulder`]；
/// [`ContactFeature::EndCap`] 是占位，将来端面接触不得套用胎面刷子切向力。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum ContactFeature {
    /// 平直胎面区域。
    #[default]
    Tread,
    /// 圆角胎肩区域（仍属于 tread，可施加刷子切向力）。
    Shoulder,
    /// 端面/胎侧占位（当前不会产生；不施加胎面刷子摩擦）。
    EndCap,
}

/// 绕轮轴的轮胎包络（回转面）轮廓。
///
/// 半径只随横向（沿轮轴）偏移变化：
/// * `|offset| <= width/2 - shoulder_radius` 为平直胎面（可选抛物线冠面下降
///   `crown_drop_m`，默认 0）；
/// * 进入胎肩后用半径 `shoulder_radius_m` 的圆弧收拢，到 `|offset| = width/2`
///   处半径降为 `nominal - shoulder_radius`（再向外夹到同一值）；
/// * 当 `shoulder_radius_m == 0` 时恒返回名义半径，与旧薄圆盘几何逐位一致。
///
/// 所有非有限/越界输出都被夹成有限非负半径；`shoulder_radius_m` 夹到
/// `[0, min(width/2, radius)]`。冠面下降只在非零胎肩半径时启用，以保持
/// `shoulder_radius_m == 0` 的严格兼容契约。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TireEnvelopeProfile {
    /// 名义胎面滚动半径（m）。
    pub radius_m: f32,
    /// 轮胎全宽（m）。
    pub width_m: f32,
    /// 胎肩圆角半径（m）；0 表示平直胎面薄圆盘。
    pub shoulder_radius_m: f32,
    /// 胎面中心到胎肩起点的可选冠面半径下降（m，默认 0）。
    pub crown_drop_m: f32,
}

impl TireEnvelopeProfile {
    /// 构造轮廓；`shoulder_radius_m` 为 0 时保持旧平直圆盘。
    pub fn new(radius_m: f32, width_m: f32, shoulder_radius_m: f32) -> Self {
        Self {
            radius_m,
            width_m,
            shoulder_radius_m,
            crown_drop_m: 0.0,
        }
    }

    /// 设置可选的胎面冠面下降量（m）；负值/非有限值按 0 处理。
    pub fn with_crown_drop(mut self, crown_drop_m: f32) -> Self {
        self.crown_drop_m = if crown_drop_m.is_finite() {
            crown_drop_m.max(0.0)
        } else {
            0.0
        };
        self
    }

    /// 名义半径（夹成有限非负）。
    pub fn max_radius_m(&self) -> f32 {
        if self.radius_m.is_finite() {
            self.radius_m.max(0.0)
        } else {
            0.0
        }
    }

    /// 半胎宽（m）。
    pub fn half_width_m(&self) -> f32 {
        if self.width_m.is_finite() {
            self.width_m.abs() * 0.5
        } else {
            0.0
        }
    }

    fn clamped_shoulder_radius_m(&self, half_width: f32) -> f32 {
        if self.shoulder_radius_m.is_finite() {
            self.shoulder_radius_m
                .max(0.0)
                .min(half_width)
                .min(self.max_radius_m())
        } else {
            0.0
        }
    }

    /// 胎肩起点横向偏移（m）：`|offset|` 超过它即进入圆角胎肩。
    pub fn shoulder_start_m(&self) -> f32 {
        let half = self.half_width_m();
        let shoulder = self.clamped_shoulder_radius_m(half);
        (half - shoulder).max(0.0)
    }

    /// 给定横向偏移处的局部包络半径（m）。
    pub fn radius_at(&self, axial_offset: f32) -> f32 {
        let radius = self.max_radius_m();
        if radius <= 0.0 {
            return 0.0;
        }
        let half = self.half_width_m();
        let shoulder = self.clamped_shoulder_radius_m(half);
        if shoulder <= 0.0 {
            return radius;
        }
        let offset = if axial_offset.is_finite() {
            axial_offset.abs()
        } else {
            half
        };
        let tread_half = (half - shoulder).max(0.0);
        let crown = if self.crown_drop_m.is_finite() {
            self.crown_drop_m.max(0.0)
        } else {
            0.0
        }
        .min((radius - shoulder).max(0.0));
        if offset >= half {
            return ((radius - crown) - shoulder).max(0.0);
        }
        if offset <= tread_half {
            if tread_half <= 1e-9 {
                return radius;
            }
            let t = offset / tread_half;
            return (radius - crown * t * t).max(0.0);
        }
        let dx = (offset - tread_half).min(shoulder);
        let arc = (shoulder * shoulder - dx * dx).max(0.0).sqrt();
        ((radius - crown) - shoulder + arc).max(0.0)
    }

    /// 该横向偏移对应的接触特征。
    pub fn feature_at(&self, axial_offset: f32) -> ContactFeature {
        let shoulder = self.clamped_shoulder_radius_m(self.half_width_m());
        if shoulder > 0.0
            && axial_offset.is_finite()
            && axial_offset.abs() > self.shoulder_start_m()
        {
            ContactFeature::Shoulder
        } else {
            ContactFeature::Tread
        }
    }
}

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
    /// 接触特征（目前为 Tread / Shoulder；EndCap 为未来胎侧占位）。
    pub feature: ContactFeature,
}

pub struct DiscPatch {
    center: Vec3,
    axis: Vec3,
    profile: TireEnvelopeProfile,
    samples: [Option<DiscHit>; 5],
    priorities: [u8; 5],
    /// 每个横向采样 lane 的显式宽度权重，和为 1（默认 5 等宽 = 0.2）。
    weights: [f32; 5],
    pub(crate) count: usize,
}

impl DiscPatch {
    /// 旧接口：常半径薄圆盘（`shoulder_radius = 0`），行为与旧版完全一致。
    pub fn new(center: Vec3, axis: Vec3, radius: f32, width: f32) -> Self {
        Self::with_profile(center, axis, TireEnvelopeProfile::new(radius, width, 0.0))
    }

    /// 用回转面包络轮廓构造（圆角胎肩 + 可选冠面下降）。
    pub fn with_profile(center: Vec3, axis: Vec3, profile: TireEnvelopeProfile) -> Self {
        Self {
            center,
            axis: axis.normalize_or(Vec3::X),
            profile,
            samples: [None; 5],
            priorities: [0; 5],
            weights: [0.2; 5],
            count: 5,
        }
    }

    /// 便捷构造：指定半径、宽度与胎肩圆角半径。
    pub fn rounded(
        center: Vec3,
        axis: Vec3,
        radius: f32,
        width: f32,
        shoulder_radius_m: f32,
    ) -> Self {
        Self::with_profile(
            center,
            axis,
            TireEnvelopeProfile::new(radius, width, shoulder_radius_m),
        )
    }

    /// 替换包络轮廓（用于配置变更/测试）。
    pub fn set_profile(&mut self, profile: TireEnvelopeProfile) {
        self.profile = profile;
    }

    pub fn profile(&self) -> TireEnvelopeProfile {
        self.profile
    }

    /// 当前 lane 权重（和 = 1）。
    pub fn lane_weights(&self) -> [f32; 5] {
        self.weights
    }

    /// 设置显式 lane 宽度权重；会归一化到和为 1（非法输入回退等宽）。
    pub fn set_lane_weights(&mut self, weights: [f32; 5]) {
        let mut clean = [0.0f32; 5];
        let mut sum = 0.0f32;
        for (dst, src) in clean.iter_mut().zip(weights) {
            let w = if src.is_finite() && src > 0.0 {
                src
            } else {
                0.0
            };
            *dst = w;
            sum += w;
        }
        if sum > 0.0 {
            for w in clean.iter_mut() {
                *w /= sum;
            }
            self.weights = clean;
        } else {
            self.weights = [0.2; 5];
        }
    }

    /// 单个 lane 的权重。
    pub fn lane_weight(&self, lane: usize) -> f32 {
        self.weights.get(lane).copied().unwrap_or(0.0)
    }

    pub fn bounds(&self) -> (Vec3, Vec3) {
        let extent = Vec3::splat(self.profile.max_radius_m())
            + self.axis.abs() * self.profile.half_width_m();
        (self.center - extent, self.center + extent)
    }

    pub fn hits(&self) -> impl Iterator<Item = &DiscHit> {
        self.samples.iter().flatten()
    }

    /// 本次查询实际采样的横向切片数（网格/ray 回退可能小于 5）。
    pub fn sample_count(&self) -> usize {
        self.count
    }

    fn offset_m(&self, i: usize) -> f32 {
        self.profile.width_m * SLICES[i]
    }

    fn slice(&self, i: usize) -> Vec3 {
        self.center + self.axis * self.offset_m(i)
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
        let offset = self.offset_m(i);
        let delta = radial * (d / radial.length_squared());
        self.record(
            i,
            DiscHit {
                point: c - delta,
                normal,
                depth: self.profile.radius_at(offset) - delta.length(),
                surface,
                slice: i as u8,
                offset_m: offset,
                feature: self.profile.feature_at(offset),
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
    pub(crate) fn rays(&mut self, world: &(impl crate::sim::SurfaceProbe + ?Sized)) {
        self.count = 3;
        // 3 条射线只采样 0/2/4 lane；权重仍保持和为 1，总载荷等价旧 /3。
        self.weights = [0.0; 5];
        self.weights[0] = 1.0 / 3.0;
        self.weights[2] = 1.0 / 3.0;
        self.weights[4] = 1.0 / 3.0;
        let max_dist = self.profile.max_radius_m() * 2.0;
        for i in [0, 2, 4] {
            if let Some(hit) = world.ray(self.slice(i), -Vec3::Y, max_dist) {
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
            let offset = frac * self.profile.width_m;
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
            let local_radius = self.profile.radius_at(offset);
            if d >= local_radius || d < 1e-6 {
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
                        depth: local_radius - d,
                        surface,
                        slice: i as u8,
                        offset_m: offset,
                        feature: self.profile.feature_at(offset),
                    },
                    priority,
                );
            }
        }
    }
}

/// 接触几何的载荷缩放接口：名义印迹半长 + 名义载荷 → 当前载荷下半长。
///
/// 这是经验模型（非严格接触力学）：`a = a0·(Fz/Fz_nom)^0.25`，
/// 载荷比夹在 `0.25..=4`，输出夹在 `0.02..=0.60 m`。
#[derive(Clone, Copy, Debug)]
pub struct ContactPatchGeometry {
    /// 名义单轮载荷（N）。
    pub nominal_fz: f32,
    /// 名义载荷下的参考印迹半长 `a0`（m）。
    pub contact_half_length_m: f32,
}

impl ContactPatchGeometry {
    /// 由轮胎尺寸与名义载荷构造：`a0 ≈ 0.35·sqrt(width·2·radius)`。
    pub fn from_tire_dimensions(width_m: f32, radius_m: f32, nominal_fz: f32) -> Self {
        let nominal_fz = if nominal_fz.is_finite() && nominal_fz > 1.0 {
            nominal_fz
        } else {
            3500.0
        };
        let contact_half_length_m = (0.35 * (width_m * 2.0 * radius_m).sqrt()).clamp(0.03, 0.45);
        Self {
            nominal_fz,
            contact_half_length_m,
        }
    }

    /// 当前载荷下的接触印迹半长（m）。
    pub fn half_length_at(&self, fz: f32) -> f32 {
        let ratio = (fz.max(1.0) / self.nominal_fz.max(1.0)).clamp(0.25, 4.0);
        let scale = ratio.powf(0.25).clamp(0.5, 2.0);
        (self.contact_half_length_m * scale).clamp(0.02, 0.60)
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
            feature: ContactFeature::Tread,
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

    #[test]
    fn envelope_profile_zero_shoulder_is_constant_nominal() {
        let profile = TireEnvelopeProfile::new(0.33, 0.25, 0.0);
        for offset in [-0.5, -0.125, -0.1, 0.0, 0.1, 0.125, 0.5] {
            assert_eq!(profile.radius_at(offset), 0.33);
            assert_eq!(profile.feature_at(offset), ContactFeature::Tread);
        }
        // 冠面下降也不会在 shoulder=0 时破坏旧行为。
        let crowned = TireEnvelopeProfile::new(0.33, 0.25, 0.0).with_crown_drop(0.01);
        assert_eq!(crowned.radius_at(0.1), 0.33);
    }

    #[test]
    fn envelope_profile_rounded_shoulder_is_smooth_and_clamped() {
        let profile = TireEnvelopeProfile::new(0.33, 0.25, 0.05);
        // 平直胎面内恒为名义半径。
        for offset in [0.0, 0.04, 0.075] {
            assert!((profile.radius_at(offset) - 0.33).abs() < 1e-6);
            assert_eq!(profile.feature_at(offset), ContactFeature::Tread);
        }
        // 胎肩起点后半径单调下降，且在 x=half 处降为 R - shoulder。
        let start = profile.shoulder_start_m();
        assert!((start - 0.075).abs() < 1e-6);
        let at_edge = profile.radius_at(0.125);
        assert!((at_edge - (0.33 - 0.05)).abs() < 1e-5, "r={at_edge}");
        assert_eq!(profile.radius_at(0.20), at_edge, "超出半宽后应夹住");
        assert_eq!(profile.radius_at(f32::NAN), at_edge);
        assert_eq!(profile.feature_at(0.10), ContactFeature::Shoulder);
        let mut prev = profile.radius_at(start);
        for i in 1..=20 {
            let x = start + (0.125 - start) * i as f32 / 20.0;
            let r = profile.radius_at(x);
            assert!(r.is_finite() && r >= 0.0);
            assert!(r <= prev + 1e-6, "胎肩半径应单调不增: {prev} -> {r} @ {x}");
            prev = r;
        }
        // 非法/过大 shoulder 半径被夹到半宽，且结果非负有限。
        let extreme = TireEnvelopeProfile::new(0.33, 0.25, 10.0);
        for offset in [-0.2, -0.125, 0.0, 0.125, 0.2] {
            let r = extreme.radius_at(offset);
            assert!(r.is_finite() && r >= 0.0);
        }
    }
}
