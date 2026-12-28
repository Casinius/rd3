//! Material coordinates of the rigid tread. The only wheel phase is supplied by the caller.
use super::sls::{Material, State};
use glam::{DVec2, Vec3};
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
    pub(super) fn rotation_from(self, old: Self) -> DVec2 {
        if self == old {
            return DVec2::X;
        }
        glam::Vec2::new(
            self.forward.dot(old.forward) + self.right.dot(old.right),
            self.right.dot(old.forward) - self.forward.dot(old.right),
        )
        .as_dvec2()
        .normalize_or(DVec2::X)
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
    /// Derivative of the parabolic pressure weight w.r.t. patch displacement (m).
    pub fn gradient(&self, index: i32, ring: Ring) -> f64 {
        2. * self.x(index, ring) as f64 / (self.half as f64 * ring.spacing as f64).powi(2)
    }
    pub fn contains(&self, id: usize, ring: Ring) -> bool {
        ring.id(id as i32 - self.indices.start) < self.indices.len()
    }
}

/// Off-patch state is stamped only on exit. Its energy is settled continuously
/// in the lane inventory, and only attributed to the ID on read or re-entry.
#[derive(Clone, Copy, Default)]
struct Free {
    u: DVec2,
    basis: Basis,
    exited: f64,
    area: f64,
    energy: f64,
}
impl Free {
    fn heat(self, now: f64, tau: f64) -> f64 {
        if self.energy == 0. {
            return 0.;
        }
        self.energy * -(-2. * (now - self.exited) / tau).exp_m1()
    }
}

#[derive(Clone)]
pub(super) struct Hot {
    u: Vec<DVec2>,
    q: Vec<DVec2>,
    free: Vec<Free>,
    pub active: Vec<usize>,
    pub basis: Basis,
    pub center_angle: f32,
    pub area: f64,
    pub time: f64,
    inventory: f64,
}
impl Hot {
    fn new(n: usize) -> Self {
        Self {
            u: vec![DVec2::ZERO; n],
            q: vec![DVec2::ZERO; n],
            free: vec![Free::default(); n],
            active: Vec::with_capacity(n),
            basis: Basis::default(),
            center_angle: 0.,
            area: 0.,
            time: 0.,
            inventory: 0.,
        }
    }
    #[inline]
    pub fn point(&self, id: usize) -> State {
        State {
            u: self.u[id],
            q: self.q[id],
        }
    }
    #[inline]
    pub fn set(&mut self, id: usize, s: State) {
        self.u[id] = s.u;
        self.q[id] = s.q;
    }
    fn contact_energy(&self, m: Material) -> f64 {
        self.active
            .iter()
            .map(|&id| m.energy(self.point(id)))
            .sum::<f64>()
            * self.area
    }
    pub fn energy(&self, m: Material) -> f64 {
        self.inventory + self.contact_energy(m)
    }
}

#[derive(Clone)]
pub struct TreadState {
    pub ring: Ring,
    pub(super) lanes: [Hot; 5],
    pub(super) material: Material,
    history: [Vec<History>; 5],
    /// Removed by explicit repositioning only, never a heat source.
    pub discarded_j: f64,
}
impl TreadState {
    pub(super) fn new(ring: Ring, material: Material) -> Self {
        Self {
            ring,
            material,
            lanes: std::array::from_fn(|_| Hot::new(ring.sectors)),
            history: std::array::from_fn(|_| vec![History::default(); ring.sectors]),
            discarded_j: 0.,
        }
    }
    pub(super) fn clear_contact(&mut self) -> f64 {
        let mut discarded = 0.;
        for (l, h) in self.lanes.iter_mut().zip(&mut self.history) {
            discarded += l.energy(self.material);
            for (f, entry) in l.free.iter_mut().zip(h) {
                entry.heat_j += f.heat(l.time, self.material.free_tau()) as f32;
                *f = Free::default();
            }
            l.u.fill(DVec2::ZERO);
            l.q.fill(DVec2::ZERO);
            l.active.clear();
            l.area = 0.;
            l.inventory = 0.;
            l.center_angle = 0.;
            l.basis = Basis::default();
        }
        self.discarded_j += discarded;
        discarded
    }
    pub fn active(&self, lane: usize) -> &[usize] {
        &self.lanes[lane].active
    }
    pub fn history(&self, lane: usize, sector: usize) -> History {
        let l = &self.lanes[lane];
        let mut h = self.history[lane][sector];
        h.heat_j += l.free[sector].heat(l.time, self.material.free_tau()) as f32;
        h
    }
    pub fn time_s(&self, lane: usize) -> f64 {
        self.lanes[lane].time
    }
    pub fn stored_j(&self) -> f64 {
        self.lanes.iter().map(|l| l.energy(self.material)).sum()
    }
    pub fn mean_deflection(&self, lane: usize) -> [f32; 2] {
        let l = &self.lanes[lane];
        let sum: DVec2 = l.active.iter().map(|&i| l.u[i]).sum();
        (sum / l.active.len().max(1) as f64).as_vec2().to_array()
    }
    pub(super) fn commit(&mut self, trials: &[Trial; 5]) {
        for (k, trial) in trials.iter().enumerate() {
            let dst = &mut self.lanes[k];
            let src = &trial.hot;
            dst.active.clone_from(&src.active);
            dst.basis = src.basis;
            dst.center_angle = src.center_angle;
            dst.area = src.area;
            dst.time = src.time;
            dst.inventory = src.inventory;
            for &id in &trial.touched {
                dst.set(id, src.point(id));
                dst.free[id] = src.free[id];
                let d = trial.delta[id];
                let h = &mut self.history[k][id];
                h.contact_s += d.contact_s;
                h.slip_m += d.slip_m;
                h.heat_j += d.heat_j;
            }
        }
    }
}

/// Sparse copy-on-first-touch. active alone is not the write set: it excludes
/// points that both entered and left during this candidate.
pub(super) struct Trial {
    pub hot: Hot,
    pub touched: Vec<usize>,
    seen: Vec<bool>,
    delta: Vec<History>,
    pub rates: Vec<State>,
    pub release: f64,
    pub heat: f64,
    pub geometry: f64,
    pub basis_work: f64,
}
impl Trial {
    pub fn new(n: usize) -> Self {
        Self {
            hot: Hot::new(n),
            touched: Vec::with_capacity(n),
            seen: vec![false; n],
            delta: vec![History::default(); n],
            rates: vec![State::default(); n],
            release: 0.,
            heat: 0.,
            geometry: 0.,
            basis_work: 0.,
        }
    }
    fn touch(&mut self, old: &Hot, id: usize) {
        if !self.seen[id] {
            self.seen[id] = true;
            self.touched.push(id);
            self.hot.free[id] = old.free[id];
            self.delta[id] = History::default();
        }
    }
    pub fn begin(&mut self, old: &Hot, basis: Basis, area: f64, m: Material) {
        for id in self.touched.drain(..) {
            self.seen[id] = false;
        }
        self.heat = 0.;
        self.release = 0.;
        self.geometry = 0.;
        self.basis_work = 0.;
        self.hot.time = old.time;
        self.hot.inventory = old.inventory;
        self.hot.active.clone_from(&old.active);
        self.hot.basis = basis;
        self.hot.center_angle = old.center_angle;
        self.hot.area = area;
        let rot = basis.rotation_from(old.basis);
        for &id in &old.active {
            self.touch(old, id);
            self.hot.u[id] = rot.rotate(old.u[id]);
            self.hot.q[id] = rot.rotate(old.q[id]);
        }
        if !old.active.is_empty() && (old.area != area || rot != DVec2::X) {
            let rotated = self.hot.contact_energy(m);
            let before_resize = rotated * old.area / area;
            self.geometry = rotated - before_resize;
            self.basis_work = before_resize - old.contact_energy(m);
        }
    }
    pub fn settle(&mut self, time: f64, m: Material) {
        let l = &mut self.hot;
        debug_assert!(time >= l.time);
        if l.inventory > 0. && time > l.time {
            let loss = l.inventory * -(-2. * (time - l.time) / m.free_tau()).exp_m1();
            l.inventory -= loss;
            self.heat += loss;
        }
        l.time = time;
    }
    fn exit(&mut self, id: usize, m: Material) {
        let l = &mut self.hot;
        let s = l.point(id);
        let free = m.unload(s);
        let energy = m.energy(free) * l.area;
        self.release += (m.energy(s) * l.area - energy).max(0.);
        l.inventory += energy;
        l.free[id] = Free {
            u: free.u,
            exited: l.time,
            area: l.area,
            energy,
            basis: l.basis,
        };
        l.set(id, State::default());
    }
    fn enter(&mut self, old: &Hot, id: usize, m: Material) {
        self.touch(old, id);
        let l = &mut self.hot;
        let f = std::mem::take(&mut l.free[id]);
        if f.energy == 0. {
            l.set(id, State::default());
            return;
        }
        let elapsed = l.time - f.exited;
        let decay = (-elapsed / m.free_tau()).exp();
        let remaining = f.energy * decay * decay;
        l.inventory = (l.inventory - remaining).max(0.);
        self.delta[id].heat_j += f.heat(l.time, m.free_tau()) as f32;
        let u = DVec2::select(
            m.k1.cmpgt(DVec2::ZERO),
            l.basis.rotation_from(f.basis).rotate(f.u * decay),
            DVec2::ZERO,
        );
        // Reconstruct, don't rotate q independently on re-entry: anisotropic
        // stiffness must not create traction on an unloaded point.
        let s = State { u, q: -m.k * u };
        let density = m.energy(s);
        self.basis_work += density * f.area - remaining;
        self.geometry += density * (l.area - f.area);
        l.set(id, s);
    }
    pub fn cover(
        &mut self,
        old: &Hot,
        window: Option<&Window>,
        ring: Ring,
        m: Material,
        time: f64,
    ) {
        self.settle(time, m);
        let Some(w) = window else {
            while let Some(id) = self.hot.active.pop() {
                self.exit(id, m);
            }
            return;
        };
        let start = ring.id(w.indices.start);
        let first = self.hot.active.first().copied().unwrap_or(0);
        let count = self.hot.active.len();
        if start == first && count == w.indices.len() {
            return;
        }
        for j in 0..count {
            let id = self.hot.active[j];
            if !w.contains(id, ring) {
                self.exit(id, m);
            }
        }
        self.hot.active.clear();
        for i in w.indices.clone() {
            let id = ring.id(i);
            if ring.id(id as i32 - first as i32) >= count {
                self.enter(old, id, m);
            }
            self.hot.active.push(id);
        }
    }
    pub fn record(&mut self, id: usize, h: f32, slip: f32, heat: f32) {
        let d = &mut self.delta[id];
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
    fn lazy_inventory_matches_eager_per_sector_recovery() {
        let ring = Ring::new(0.32, 96, 0.08).unwrap();
        let m = Material {
            k: DVec2::new(4e7, 8e7),
            k1: DVec2::new(1e7, 2e7),
            tau: 0.004,
        };
        let area = 0.001;
        let mut tread = TreadState::new(ring, m);
        let mut trials = std::array::from_fn(|_| Trial::new(96));
        let trial = &mut trials[0];
        let old = &tread.lanes[0];
        trial.begin(old, Basis::default(), area, m);

        // Eager reference: advance every free ID at every event, without exit timestamps.
        // For K1 = K/4, zero traction gives energy density 5 u.Ku/2 and tau_free = 5 ms.
        let energy = |u: DVec2| 2.5 * area * u.dot(m.k * u);
        let mut u = [DVec2::ZERO; 96];
        let mut loaded = [false; 96];
        let mut heat = [0_f64; 96];
        let mut release = 0.;
        let mut time = 0.;
        // Overlapping windows across the seam; ID 0 leaves and returns repeatedly
        // within a single candidate, with a different strain on each visit.
        for (step, phase) in [0., 0.15, 0.6, 0., -0.5, 0., 0.4, 0., 0.7]
            .into_iter()
            .enumerate()
        {
            let dt = 0.0001 * step as f64;
            time += dt;
            let window = ring.window(phase, 0.08).unwrap();
            trial.cover(old, Some(&window), ring, m, time);
            let mut inventory = 0.;
            for id in 0..96 {
                let inside = window.indices.clone().any(|i| ring.id(i) == id);
                if !loaded[id] {
                    let before = energy(u[id]);
                    u[id] *= (-dt / 0.005).exp();
                    heat[id] += before - energy(u[id]);
                }
                if inside && !loaded[id] {
                    let s = trial.hot.point(id);
                    assert!((s.u - u[id]).length() < 1e-15);
                    assert_eq!(s.q + m.k * s.u, DVec2::ZERO);
                    u[id] = DVec2::new(0.001 * (step + 1) as f64, -0.00001 * (id + 1) as f64);
                    trial.hot.set(
                        id,
                        State {
                            u: u[id],
                            q: DVec2::ZERO,
                        },
                    );
                } else if !inside {
                    if loaded[id] {
                        // A relaxed (q = 0) contact retains one fifth of its strain.
                        let before = 0.5 * area * u[id].dot(m.k * u[id]);
                        u[id] /= 5.;
                        release += before - energy(u[id]);
                    }
                    inventory += energy(u[id]);
                }
                loaded[id] = inside;
            }
            assert!((trial.hot.inventory - inventory).abs() < 1e-12);
            assert!((trial.heat - heat.iter().sum::<f64>()).abs() < 1e-12);
            assert!((trial.release - release).abs() < 1e-12);
        }
        tread.commit(&trials);
        for (id, expected) in heat.into_iter().enumerate() {
            let actual = tread.history(0, id).heat_j as f64;
            assert!((actual - expected).abs() <= 3e-7 * expected);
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
