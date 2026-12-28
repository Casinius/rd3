//! Material coordinates of the rigid tread. The only wheel phase is supplied by the caller.
use glam::{Vec2, Vec3};
use std::{f32::consts::TAU, ops::Range};

pub const STANDARD: usize = 96;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct History {
    pub contact_s: f32,
    pub slip_m: f32,
    pub heat_j: f32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Basis {
    pub forward: Vec3,
    pub right: Vec3,
}

impl Default for Basis {
    fn default() -> Self {
        Self {
            forward: Vec3::Z,
            right: Vec3::X,
        }
    }
}

impl Basis {
    /// Closest in-plane rotation between frames. Do not shrink the stored spring when
    /// the road normal changes, nor reverse it when rolling direction changes.
    pub(super) fn rotation_from(self, old: Self) -> Vec2 {
        Vec2::new(
            self.forward.dot(old.forward) + self.right.dot(old.right),
            self.right.dot(old.forward) - self.forward.dot(old.right),
        )
        .normalize_or(Vec2::X)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GeometryError {
    Dimensions,
    Resolution,
    Sweep,
}

#[derive(Debug, Clone, Copy)]
pub struct Ring {
    pub radius: f32,
    pub sectors: usize,
    pub spacing: f32,
}

impl Ring {
    pub fn new(
        radius: f32,
        sectors: usize,
        shortest_half_length: f32,
    ) -> Result<Self, GeometryError> {
        if !radius.is_finite()
            || radius <= 0.
            || !shortest_half_length.is_finite()
            || shortest_half_length <= 0.
        {
            return Err(GeometryError::Dimensions);
        }
        let spacing = TAU * radius / sectors as f32;
        // At least two interior points even with one sector exactly on the boundary.
        if sectors > 65536 || sectors < 3 || shortest_half_length <= spacing {
            return Err(GeometryError::Resolution);
        }
        Ok(Self {
            radius,
            sectors,
            spacing,
        })
    }

    pub(super) fn id(self, index: i32) -> usize {
        index.rem_euclid(self.sectors as i32) as usize
    }

    pub(super) fn window(self, phase: f32, a: f32) -> Result<Window, GeometryError> {
        let center = phase * (self.sectors as f32 / TAU);
        let half = a / self.spacing;
        if !center.is_finite()
            || !half.is_finite()
            || center.abs() > 1e7
            || half <= 1.
            || 2. * half >= self.sectors as f32
        {
            return Err(GeometryError::Resolution);
        }
        let indices = (center - half).floor() as i32 + 1..(center + half).ceil() as i32;
        let mut window = Window {
            indices,
            center,
            half,
            sum: 0.,
        };
        for i in window.indices.clone() {
            window.sum += window.weight(i);
        }
        if window.sum <= 0. {
            return Err(GeometryError::Resolution);
        }
        Ok(window)
    }

    /// Event times on an *unwrapped* sweep. Only the final material lookup wraps.
    /// Crossing either edge changes the set used for pressure normalization.
    pub(super) fn sweep(
        self,
        phase: f32,
        delta: f32,
        a: f32,
        max_fraction: f32,
    ) -> Result<Sweep, GeometryError> {
        let start = self.window(phase, a)?;
        let travel = delta * (self.sectors as f32 / TAU);
        if !travel.is_finite()
            || travel.abs() > 4. * self.sectors as f32
            || !(1e-6..=1.).contains(&max_fraction)
        {
            return Err(GeometryError::Sweep);
        }
        let edge = |x: f32| {
            if travel > 0. {
                (x.floor() + 1. - x) / travel
            } else if travel < 0. {
                (x.ceil() - 1. - x) / travel
            } else {
                f32::INFINITY
            }
        };
        Ok(Sweep {
            t: 0.,
            next: [
                edge(start.center - start.half),
                edge(start.center + start.half),
            ],
            period: travel.abs().recip(),
            max_fraction,
        })
    }
}

pub(super) struct Sweep {
    t: f32,
    next: [f32; 2],
    period: f32,
    max_fraction: f32,
}
impl Iterator for Sweep {
    type Item = (f32, f32);
    fn next(&mut self) -> Option<Self::Item> {
        if self.t >= 1. {
            return None;
        }
        let t = self.t;
        for edge in &mut self.next {
            if *edge <= t + 1e-6 {
                *edge += self.period;
            }
        }
        self.t = (t + self.max_fraction)
            .min(self.next[0])
            .min(self.next[1])
            .min(1.);
        if 1. - self.t < 1e-6 {
            self.t = 1.;
        }
        Some((t, self.t))
    }
}

pub(super) struct Window {
    pub indices: Range<i32>,
    center: f32,
    half: f32,
    pub sum: f32,
}
impl Window {
    pub fn x(&self, index: i32, ring: Ring) -> f32 {
        (index as f32 - self.center) * ring.spacing
    }
    pub fn weight(&self, index: i32) -> f32 {
        let s = (index as f32 - self.center) / self.half;
        (1. - s * s).max(0.)
    }
    pub fn contains(&self, id: usize, ring: Ring) -> bool {
        ring.id(id as i32 - self.indices.start) < self.indices.len()
    }
}

/// Lane-local SoA. A lane shares one basis and contact center. No independent spin.
#[derive(Clone)]
pub(super) struct Hot {
    pub u: Vec<Vec2>,
    pub velocity: Vec<Vec2>,
    pub active: Vec<usize>,
    pub basis: Basis,
    pub center_angle: f32,
    pub area: f32,
}
impl Hot {
    fn new(n: usize) -> Self {
        Self {
            u: vec![Vec2::ZERO; n],
            velocity: vec![Vec2::ZERO; n],
            active: Vec::with_capacity(n),
            basis: Basis::default(),
            center_angle: 0.,
            area: 0.,
        }
    }
    pub fn clear(&mut self) {
        for id in self.active.drain(..) {
            self.u[id] = Vec2::ZERO;
            self.velocity[id] = Vec2::ZERO;
        }
        self.area = 0.;
    }
}

pub struct TreadState {
    pub ring: Ring,
    pub(super) lanes: [Hot; 5],
    history: [Vec<History>; 5],
}
impl TreadState {
    pub fn new(ring: Ring) -> Self {
        Self {
            ring,
            lanes: std::array::from_fn(|_| Hot::new(ring.sectors)),
            history: std::array::from_fn(|_| vec![History::default(); ring.sectors]),
        }
    }
    pub fn clear_contact(&mut self) {
        for lane in &mut self.lanes {
            lane.clear();
        }
    }
    pub fn active(&self, lane: usize) -> &[usize] {
        &self.lanes[lane].active
    }
    pub fn history(&self, lane: usize, sector: usize) -> History {
        self.history[lane][sector]
    }
    pub fn mean_deflection(&self, lane: usize) -> [f32; 2] {
        let l = &self.lanes[lane];
        let sum: Vec2 = l.active.iter().map(|&i| l.u[i]).sum();
        (sum / l.active.len().max(1) as f32).to_array()
    }
    pub(super) fn commit(&mut self, trials: &[Trial; 5]) {
        for (k, trial) in trials.iter().enumerate() {
            let dst = &mut self.lanes[k];
            dst.clear();
            dst.basis = trial.hot.basis;
            dst.center_angle = trial.hot.center_angle;
            dst.area = trial.hot.area;
            for &id in &trial.hot.active {
                dst.active.push(id);
                dst.u[id] = trial.hot.u[id];
                dst.velocity[id] = trial.hot.velocity[id];
            }
            for &id in &trial.touched {
                let delta = trial.delta[id];
                let h = &mut self.history[k][id];
                h.contact_s += delta.contact_s;
                h.heat_j += delta.heat_j;
                h.slip_m += delta.slip_m;
            }
        }
    }
}

/// Reusable sparse trial buffer. Never read the cumulative material history on a probe.
pub(super) struct Trial {
    pub hot: Hot,
    pub touched: Vec<usize>,
    delta: Vec<History>,
}
impl Trial {
    pub fn new(n: usize) -> Self {
        Self {
            hot: Hot::new(n),
            touched: Vec::with_capacity(n),
            delta: vec![History::default(); n],
        }
    }
    pub fn begin(&mut self, old: &Hot, basis: Basis) {
        self.hot.clear();
        for i in self.touched.drain(..) {
            self.delta[i] = History::default();
        }
        self.hot.basis = basis;
        self.hot.area = old.area;
        self.hot.center_angle = old.center_angle;
        let rotation = basis.rotation_from(old.basis);
        for &id in &old.active {
            self.hot.active.push(id);
            self.hot.u[id] = rotation.rotate(old.u[id]);
            self.hot.velocity[id] = rotation.rotate(old.velocity[id]);
        }
    }
    pub fn record(&mut self, id: usize, h: f32, slip: f32, heat: f32) {
        let d = &mut self.delta[id];
        if d.contact_s == 0. {
            self.touched.push(id);
        }
        d.contact_s += h;
        d.slip_m += slip;
        d.heat_j += heat;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn normalized_at_shortest_patch_and_wrap() {
        assert!(Ring::new(0.32, 16, 0.08).is_err());
        for n in [64, 96, 128, 192, 512] {
            let ring = Ring::new(0.32, n, 0.08).unwrap();
            for j in -32..32 {
                let phase = j as f32 * TAU / (32 * n) as f32;
                let w = ring.window(phase, 0.08).unwrap();
                let load: f32 = w.indices.clone().map(|i| 700. * w.weight(i) / w.sum).sum();
                assert!((load / 700. - 1.).abs() < 1e-5);
                assert!(w.indices.clone().all(|i| w.contains(ring.id(i), ring)));
            }
        }
    }
    #[test]
    fn swept_residence_both_directions() {
        let ring = Ring::new(0.32, 96, 0.08).unwrap();
        for angle in [-TAU, TAU] {
            let mut times = [0.; 96];
            for (l, r) in ring.sweep(-0.01, angle, 0.1, 1.).unwrap() {
                assert!(l < r);
                for i in ring
                    .window(-0.01 + angle * (l + r) * 0.5, 0.1)
                    .unwrap()
                    .indices
                {
                    times[ring.id(i)] += r - l;
                }
            }
            for t in times {
                assert!((t - 0.2 / (TAU * ring.radius)).abs() < 2e-6);
            }
        }
    }
}
