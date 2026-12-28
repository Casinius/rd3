//! 法向接触合成：从几何命中和胎体垂向柔度得到各切片载荷与加权接触点。

use glam::Vec3;

use super::carcass::CarcassVertical;
use super::geometry::{ContactFeature, DiscPatch};

/// 一个接触切片在法向接触求解后的载荷与几何。
#[derive(Clone, Copy, Debug, Default)]
pub struct NormalContactSlice {
    pub load_n: f32,
    pub point: Vec3,
    pub normal: Vec3,
    pub surface: u8,
    pub offset_m: f32,
    /// 接触特征（Tread / Shoulder / 未来 EndCap）。
    pub feature: ContactFeature,
}

/// 一次法向接触合成的结果（未乘路面附着倍率、未查路面属性）。
#[derive(Clone, Copy, Debug)]
pub struct NormalContact {
    pub contact: bool,
    pub point: Vec3,
    pub normal: Vec3,
    pub load_n: f32,
    pub contact_samples: usize,
    pub tire_deflection_m: f32,
    pub slices: [NormalContactSlice; 5],
}

impl Default for NormalContact {
    fn default() -> Self {
        Self {
            contact: false,
            point: Vec3::ZERO,
            normal: Vec3::ZERO,
            load_n: 0.0,
            contact_samples: 0,
            tire_deflection_m: 0.0,
            slices: [NormalContactSlice::default(); 5],
        }
    }
}

/// 法向接触接口：把 DiscPatch 的几何命中通过胎体垂向柔度合成为接触力。
///
/// 契约：
/// * 每个 hit 使用 patch 的显式 lane 宽度权重 `f_i`（和 = 1），其
///   `deflection_share_m = depth · f_i` 无论载荷是否为 0 都累加到
///   `tire_deflection_m`；5 个等宽 lane（`f_i = 1/5`）与旧 `depth/sample_count`
///   逐位一致；
/// * 仅正载荷 hit 参与接触点/法向加权平均、切片记录与 `contact_samples`；
/// * `contact = load_n > 0`；无接触时 `point/normal` 保持零（`normal` 不回退 Y）。
pub fn resolve_normal_contact(
    patch: &DiscPatch,
    carcass: &CarcassVertical,
    velocity: Vec3,
) -> NormalContact {
    let mut out = NormalContact::default();
    for h in patch.hits() {
        let weight = patch.lane_weight(h.slice as usize);
        let slice = carcass.slice_load_weighted(h.depth, velocity.dot(h.normal), weight);
        out.tire_deflection_m += slice.deflection_share_m;
        if slice.load_n <= 0.0 {
            continue;
        }
        out.contact_samples += 1;
        out.point += h.point * slice.load_n;
        out.normal += h.normal * slice.load_n;
        out.load_n += slice.load_n;
        out.slices[h.slice as usize] = NormalContactSlice {
            load_n: slice.load_n,
            point: h.point,
            normal: h.normal,
            surface: h.surface,
            offset_m: h.offset_m,
            feature: h.feature,
        };
    }
    out.contact = out.load_n > 0.0;
    if !out.contact {
        return out;
    }
    out.point /= out.load_n;
    out.normal = out.normal.normalize_or(Vec3::Y);
    out
}
