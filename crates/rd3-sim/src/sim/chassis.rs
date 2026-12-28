//! Chassis geometry and deterministic sequential impulses. Parry only supplies geometry;
//! suspension, tire forces and rigid-body integration remain in `vehicle`.

use glam::Vec3;
use parry3d::{
    math::Pose3,
    query::{ContactManifold, details::contact_manifold_cuboid_cuboid},
    shape::Cuboid,
};

use super::{SurfaceProbe, Vehicle};

const ITERATIONS: usize = 8;
const FRICTION: f32 = 0.5;
const SLOP: f32 = 0.001;
const POSITION_BETA: f32 = 0.2;
const MAX_CORRECTION: f32 = 0.02;
pub const MAX_CHASSIS_CONTACTS: usize = 12;

#[derive(Debug, Clone, Copy)]
pub struct ChassisBox {
    pub pose: Pose3,
    pub half_extents: Vec3,
    /// Narrow-phase prediction distance, including motion during one substep.
    pub prediction: f32,
}

impl ChassisBox {
    pub fn cuboid(&self) -> Cuboid {
        Cuboid::new(self.half_extents)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct ChassisContact {
    pub point: Vec3,
    /// Unit world normal, from the other body/wall toward this chassis.
    pub normal: Vec3,
    /// `-Parry::dist`: positive penetration, negative speculative gap (metres).
    pub penetration: f32,
}

/// Merge coincident contacts, preserving the deepest one. Stable order and deepest-first
/// truncation keep mesh tessellation from multiplying impulses without bound.
pub fn reduce_chassis_contacts(contacts: &mut Vec<ChassisContact>) {
    contacts.retain(|c| {
        c.point.is_finite()
            && c.normal.is_finite()
            && c.penetration.is_finite()
            && (0.99..=1.01).contains(&c.normal.length_squared())
    });
    let mut kept = 0;
    for i in 0..contacts.len() {
        let c = contacts[i];
        if let Some(old) = contacts[..kept].iter_mut().find(|old| {
            old.point.distance_squared(c.point) < 0.05 * 0.05 && old.normal.dot(c.normal) > 0.99
        }) {
            if c.penetration > old.penetration {
                *old = c;
            }
        } else {
            contacts[kept] = c;
            kept += 1;
        }
    }
    contacts.truncate(kept);
    contacts.sort_by(|a, b| b.penetration.total_cmp(&a.penetration));
    contacts.truncate(MAX_CHASSIS_CONTACTS);
}

impl Vehicle {
    pub fn chassis_box(&self, dt: f32) -> ChassisBox {
        let p = self.params();
        let s = self.state();
        ChassisBox {
            pose: Pose3::from_parts(s.position + s.rotation * p.chassis_center_local, s.rotation),
            half_extents: p.chassis_half_extents,
            prediction: 0.02
                + dt * (s.velocity.length()
                    + s.angular_velocity.length() * p.chassis_half_extents.length()),
        }
    }

    fn inverse_inertia(&self, torque: Vec3) -> Vec3 {
        let r = self.state().rotation;
        r * ((r.inverse() * torque) / self.params().inertia.max(Vec3::splat(1.0)))
    }

    fn effective_mass(&self, point: Vec3, direction: Vec3) -> f32 {
        let arm = point - self.state().position;
        1.0 / self.params().mass_kg
            + direction.dot(self.inverse_inertia(arm.cross(direction)).cross(arm))
    }

    fn impulse(&mut self, point: Vec3, impulse: Vec3) {
        let dv = impulse / self.params().mass_kg;
        let dw = self.inverse_inertia((point - self.state().position).cross(impulse));
        let state = self.state_mut();
        state.velocity += dv;
        state.angular_velocity += dw;
    }

    pub(super) fn collide_world(&mut self, world: &dyn SurfaceProbe, dt: f32) {
        let mut contacts = std::mem::take(&mut self.chassis_contacts);
        contacts.clear();
        world.chassis_contacts(&self.chassis_box(dt), &mut contacts);
        reduce_chassis_contacts(&mut contacts);
        solve_contacts(self, None, &contacts, dt);
        self.chassis_contacts = contacts;
    }

    /// Solve one pair at the same 1 kHz cadence as vehicle integration. Normal is
    /// flipped because Parry's local_n1 points from shape 1 toward shape 2.
    pub fn collide_vehicle(&mut self, other: &mut Vehicle, dt: f32) {
        let a = self.chassis_box(dt);
        let b = other.chassis_box(dt);
        let prediction = a.prediction + b.prediction;
        let aa = a.cuboid().aabb(&a.pose);
        let ba = b.cuboid().aabb(&b.pose);
        if (aa.mins - Vec3::splat(prediction)).cmpgt(ba.maxs).any()
            || (aa.maxs + Vec3::splat(prediction)).cmplt(ba.mins).any()
        {
            return;
        }
        let mut manifold = ContactManifold::<(), ()>::new();
        contact_manifold_cuboid_cuboid(
            &a.pose.inv_mul(&b.pose),
            &a.cuboid(),
            &b.cuboid(),
            prediction,
            &mut manifold,
        );
        let normal = -(a.pose.rotation * manifold.local_n1);
        let mut contacts: Vec<_> = manifold
            .points
            .iter()
            .filter(|p| p.dist <= prediction)
            .map(|p| ChassisContact {
                point: (a.pose.transform_point(p.local_p1) + b.pose.transform_point(p.local_p2))
                    * 0.5,
                normal,
                penetration: -p.dist,
            })
            .collect();
        reduce_chassis_contacts(&mut contacts);
        solve_contacts(self, Some(other), &contacts, dt);
    }
}

/// Accumulated impulses are clamped, not each iteration's delta. Restitution is zero.
/// Penetration is handled by a separate bounded position projection, so a stationary
/// overlap gains no kinetic energy. Positive-distance contacts permit closing only
/// as fast as their remaining gap / dt (speculative contact).
fn solve_contacts(
    a: &mut Vehicle,
    mut b: Option<&mut Vehicle>,
    contacts: &[ChassisContact],
    dt: f32,
) {
    if contacts.is_empty() || !dt.is_finite() || dt <= 0.0 {
        return;
    }
    let mut normal_impulses = [0.0f32; MAX_CHASSIS_CONTACTS];
    let mut friction_impulses = [Vec3::ZERO; MAX_CHASSIS_CONTACTS];
    for _ in 0..ITERATIONS {
        for (i, c) in contacts.iter().enumerate() {
            let n = c.normal;
            let relative = |a: &Vehicle, b: Option<&Vehicle>| {
                a.point_velocity(c.point) - b.map_or(Vec3::ZERO, |b| b.point_velocity(c.point))
            };
            let k = a.effective_mass(c.point, n)
                + b.as_deref().map_or(0.0, |b| b.effective_mass(c.point, n));
            let target = c.penetration.min(0.0) / dt;
            let delta = (target - relative(a, b.as_deref()).dot(n)) / k.max(1e-8);
            let next = (normal_impulses[i] + delta).max(0.0);
            let impulse = n * (next - normal_impulses[i]);
            normal_impulses[i] = next;
            a.impulse(c.point, impulse);
            if let Some(b) = b.as_deref_mut() {
                b.impulse(c.point, -impulse);
            }

            let v = relative(a, b.as_deref());
            let tangent_v = v - n * v.dot(n);
            let t = tangent_v.normalize_or_zero();
            let kt = a.effective_mass(c.point, t)
                + b.as_deref().map_or(0.0, |b| b.effective_mass(c.point, t));
            let next = (friction_impulses[i] - t * (tangent_v.length() / kt.max(1e-8)))
                .clamp_length_max(FRICTION * normal_impulses[i]);
            let impulse = next - friction_impulses[i];
            friction_impulses[i] = next;
            a.impulse(c.point, impulse);
            if let Some(b) = b.as_deref_mut() {
                b.impulse(c.point, -impulse);
            }
        }
    }

    // Project each constraint once, accounting for earlier projections. Four coplanar
    // manifold points must not cause four times the positional correction.
    let mut correction = Vec3::ZERO;
    for c in contacts {
        let depth = (c.penetration - SLOP).max(0.0);
        let desired = (POSITION_BETA * depth).min(MAX_CORRECTION);
        let remaining = (desired - correction.dot(c.normal)).max(0.0);
        correction += c.normal * remaining;
    }
    correction = correction.clamp_length_max(MAX_CORRECTION);
    let inv_a = 1.0 / a.params().mass_kg;
    let inv_b = b.as_deref().map_or(0.0, |b| 1.0 / b.params().mass_kg);
    a.state_mut().position += correction * (inv_a / (inv_a + inv_b));
    if let Some(b) = b {
        b.state_mut().position -= correction * (inv_b / (inv_a + inv_b));
        b.update_derived();
    }
    a.update_derived();
}
