//! 全周材料点轮胎：几何与胎体合成法向接触，SLS 胶料与摩擦界面求切向力。

use glam::Vec3;

use crate::tire_profile::TireProfile;

pub mod carcass;
pub mod contact;
pub mod friction;
pub mod geometry;
pub mod interface;
pub mod lagrangian;
pub mod load;
pub mod point;
pub mod rotation;
pub mod rubber;
pub mod sls;
pub mod tread;
pub mod types;

pub use carcass::{CarcassSliceLoad, CarcassVertical};
pub use contact::{NormalContact, NormalContactSlice, resolve_normal_contact};
pub use geometry::{ContactFeature, ContactPatchGeometry, DiscHit, DiscPatch, TireEnvelopeProfile};
pub use load::nominal_load_n;
pub use types::{TireForce, TireInput};

/// 整轮几何与材料标定；材料点历史由全周输运层持有。
#[derive(Debug, Clone, Copy)]
pub struct BrushTire {
    pub profile: TireProfile,
    /// 名义单轮载荷（N）。
    pub nominal_fz: f32,
    /// 名义载荷下的接触印迹半长（m）。
    pub contact_half_length_m: f32,
    pub material: sls::Material,
    geometry: ContactPatchGeometry,
}

impl BrushTire {
    pub fn new(profile: TireProfile, nominal_fz: f32) -> Self {
        let geometry = ContactPatchGeometry::from_tire_dimensions(
            profile.width_m,
            profile.radius_m,
            nominal_fz,
        );
        let nominal_fz = geometry.nominal_fz;
        let contact_half_length_m = geometry.contact_half_length_m;
        let reference = rubber::reference_stiffness(&profile, nominal_fz, contact_half_length_m);
        let material = sls::Material::calibrated(
            reference,
            contact_half_length_m.into(),
            sls::RHO,
            sls::TAU_S,
        );
        Self {
            profile,
            nominal_fz,
            contact_half_length_m,
            material,
            geometry,
        }
    }

    /// 当前载荷下的接触印迹半长（m）。
    pub fn contact_half_length_at(&self, fz: f32) -> f32 {
        self.geometry.half_length_at(fz)
    }

    /// 轮胎坐标系 → 世界坐标。`fwd`/`right` 必须已归一化。
    pub fn to_world(force: &TireForce, fwd: Vec3, right: Vec3) -> Vec3 {
        types::force_to_world(force, fwd, right)
    }
}

#[cfg(test)]
mod tests;
