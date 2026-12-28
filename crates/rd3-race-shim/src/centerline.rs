//! Closed, metre-based track reference extracted from the upward TARMAC triangle dual graph.
//!
//! Shared *indices*, never coordinate welding, define connectivity. A heading-ordered DFS
//! backtracks out of branches and keeps the longest fundamental cycle in the start component.
//! This is bounded O(T log T), unlike exhaustive longest-simple-cycle search. Short mesh-cell
//! loops are rejected by their spatial extent. Queries use a segment BVH, not a full scan.

use std::collections::{HashMap, VecDeque};

use glam::Vec3;

use rd3_vehicle_data::assets::TrackData;

#[derive(Debug, Clone)]
pub struct Centerline {
    /// Includes the repeated first point at the end; `s` has the same length.
    pub points: Vec<Vec3>,
    pub s: Vec<f32>,
    pub total_length_m: f32,
    /// Residual at the explicit, graph-validated closing point (not an open-path snap).
    pub closure_error_m: f32,
    pub walked_triangles: usize,
    /// Number of short out-and-back mesh branches removed from the selected cycle.
    pub pruned_spurs: usize,
    /// Conservative local half-width, measured against TARMAC boundaries.
    pub half_width_m: Vec<f32>,
    order: Vec<usize>,
    nodes: Vec<Node>,
}

#[derive(Debug, Clone)]
struct Node {
    min: Vec3,
    max: Vec3,
    range: std::ops::Range<usize>,
    children: Option<(usize, usize)>,
}

/// 局部投影可采信的最大距离（米）。
///
/// 赛道自身靠近时（发夹/平行路段）必须靠 hint 把投影钉在当前路段上，否则全局
/// 最近点会跳到另一段。超过这个距离就认为是真的离开了中心线（飞出赛道、被重置），
/// 这时才退回全局搜索。
const LOCAL_ACCEPT_M: f32 = 20.0;

impl Centerline {
    /// Build from a track and a position/heading selected by the existing spawn policy.
    pub fn build(track: &TrackData, start: Vec3, forward: Vec3) -> Result<Self, String> {
        Self::build_with_chassis(track, start, forward, 0.9)
    }

    /// Wall-aware build: exclude TARMAC triangles that come within the car's
    /// lateral skin of a wall, so the longest cycle cannot thread a bridge pier
    /// or a dead-end service road under the circuit.
    pub fn build_with_chassis(
        track: &TrackData,
        start: Vec3,
        forward: Vec3,
        chassis_half_width_m: f32,
    ) -> Result<Self, String> {
        let wall_clearance = (chassis_half_width_m * 1.5 + 1.2).clamp(1.8, 3.0);
        let mesh = &track.collision;
        let triangles: Vec<_> = mesh
            .indices
            .iter()
            .enumerate()
            .filter_map(|(i, ids)| {
                if !track.surfaces.is_track_surface(mesh.tri_surface[i]) {
                    return None;
                }
                let [a, b, c] = mesh.triangle(i as u32);
                let centroid = (a + b + c) / 3.0;
                // Collision OBJ uses clockwise winding. Reject walls, ceilings and degenerates.
                if (c - a).cross(b - a).normalize_or_zero().y <= 0.5 {
                    return None;
                }
                // Do not let the TARMAC dual graph thread through a wall/bridge pier.
                let near = [a, b, c, (a + b) * 0.5, (b + c) * 0.5, (c + a) * 0.5]
                    .into_iter()
                    .any(|p| has_wall_within(track, p, wall_clearance));
                if near || has_wall_within(track, centroid, wall_clearance) {
                    return None;
                }
                Some((*ids, centroid))
            })
            .collect();
        if triangles.len() < 6 {
            return Err("不足 6 个朝上的赛道表面三角形（track_surface）".into());
        }
        let centers: Vec<_> = triangles.iter().map(|t| t.1).collect();
        let start_tri = (0..centers.len())
            .min_by(|&a, &b| {
                centers[a]
                    .distance_squared(start)
                    .total_cmp(&centers[b].distance_squared(start))
            })
            .unwrap();
        let mut edges: HashMap<(u32, u32), Vec<usize>> = HashMap::new();
        for (i, (ids, _)) in triangles.iter().enumerate() {
            for k in 0..3 {
                let (a, b) = (ids[k], ids[(k + 1) % 3]);
                edges.entry((a.min(b), a.max(b))).or_default().push(i);
            }
        }
        let mut adj = vec![Vec::new(); triangles.len()];
        for ids in edges.values() {
            for &a in ids {
                for &b in ids {
                    if a != b && !adj[a].contains(&b) {
                        adj[a].push(b);
                    }
                }
            }
        }
        let cycle = longest_cycle(&centers, &adj, start_tri, forward)?;
        let walked = cycle.len();
        let raw: Vec<_> = cycle.iter().map(|&i| centers[i]).collect();
        let (raw, mut pruned_spurs, _) = prune_short_spurs(raw, 10.0);
        let mut line = Self::from_points(raw)?;
        // Regular arc-length spacing prevents tiny triangles from biasing the average.
        let count = (line.total_length_m / 3.0).ceil() as usize;
        let mut points: Vec<_> = (0..count)
            .map(|i| {
                line.point_at(i as f32 * line.total_length_m / count as f32)
                    .0
            })
            .collect();
        for _ in 0..2 {
            points = average_ring(&points, 2);
        }
        let road = |p: Vec3| {
            track
                .raycast(p + Vec3::Y * 4.0, Vec3::NEG_Y, 8.0)
                .filter(|h| track.surfaces.is_track_surface(h.surface))
        };
        let mut widths = vec![4.0; points.len()];
        let base = points.clone();
        for i in 0..points.len() {
            let n = points.len();
            let tangent = (base[(i + 3) % n] - base[(i + n - 3) % n]).normalize_or_zero();
            let right = Vec3::Y.cross(tangent).normalize_or_zero();
            let p = base[i];
            if road(p).is_none() {
                continue;
            }
            let extent = |sign: f32| {
                let mut inside = 0.0;
                let mut outside = 20.0;
                for j in 1..=20 {
                    if road(p + right * (sign * j as f32)).is_none() {
                        outside = j as f32;
                        break;
                    }
                    inside = j as f32;
                }
                for _ in 0..4 {
                    let mid = (inside + outside) * 0.5;
                    if road(p + right * (sign * mid)).is_some() {
                        inside = mid;
                    } else {
                        outside = mid;
                    }
                }
                inside
            };
            let (left, right_dist) = (extent(-1.0), extent(1.0));
            // Broad junctions have no unique centre: keep the route through them.
            if left + right_dist < 28.0 {
                let centered = p + right * ((right_dist - left) * 0.5);
                if let Some(h) = road(centered) {
                    points[i] = h.point;
                    widths[i] = ((left + right_dist) * 0.5 - 0.5).max(2.0);
                }
            }
        }
        let averaged = average_ring(&points, 2);
        for (p, candidate) in points.iter_mut().zip(averaged) {
            if let Some(h) = road(candidate) {
                *p = h.point;
            }
        }
        // After lane-centering, remove only tight out-and-back mesh excursions; a short
        // arc bound avoids confusing a real circuit hairpin with a folded branch.
        if std::env::var_os("RD3_DEBUG_CYCLES").is_some() {
            if let Some((i, _)) = points.iter().enumerate().min_by(|a, b| {
                a.1.distance_squared(Vec3::new(-767.0, 20.0, 131.5))
                    .total_cmp(&b.1.distance_squared(Vec3::new(-767.0, 20.0, 131.5)))
            }) {
                eprintln!(
                    "near branch {:?}",
                    &points[i.saturating_sub(4)..(i + 5).min(points.len())]
                );
            }
        }
        // 窗口从 12 m 放到 60 m：实测 s≈505..539 有一条 **34 m 长** 的出-回支路
        // （两端 x 差 0.06 m、弧长 34 m），12 m 窗口根本够不着它。
        // 判据仍是 chord < arc * 0.25，真实发夹的 chord/arc ≈ 0.64（chord≈2R、
        // arc≈πR），所以放宽窗口不会误删发夹。
        let (points, final_spurs, kept) = prune_short_spurs(points, 60.0);
        widths = kept.iter().map(|&i| widths[i]).collect();
        pruned_spurs += final_spurs;
        line = Self::from_points(points)?;
        // Orient and move the seam to the spawn, preserving the chosen start component.
        let near = (0..line.points.len() - 1)
            .min_by(|&a, &b| {
                line.points[a]
                    .distance_squared(start)
                    .total_cmp(&line.points[b].distance_squared(start))
            })
            .unwrap();
        let n = line.points.len() - 1;
        let reverse = (line.points[(near + 1) % n] - line.points[near]).dot(forward) < 0.0;
        let indices: Vec<_> = (0..n)
            .map(|i| {
                if reverse {
                    (near + n - i) % n
                } else {
                    (near + i) % n
                }
            })
            .collect();
        let oriented = indices.iter().map(|&i| line.points[i]).collect();
        let mut line = Self::from_points(oriented)?;
        line.half_width_m = indices.iter().map(|&i| widths[i]).collect();
        line.half_width_m.push(line.half_width_m[0]);
        line.walked_triangles = walked;
        line.pruned_spurs = pruned_spurs;
        Ok(line)
    }

    /// A closed polyline from unique points (or an already repeated endpoint).
    pub fn from_points(mut points: Vec<Vec3>) -> Result<Self, String> {
        if points.iter().any(|p| !p.is_finite()) {
            return Err("中心线含非有限坐标".into());
        }
        points.dedup_by(|a, b| a.distance_squared(*b) < 1e-8);
        if points.len() > 1 && points[0].distance_squared(*points.last().unwrap()) < 1e-8 {
            points.pop();
        }
        if points.len() < 3 {
            return Err("中心线至少需要 3 个不同的点".into());
        }
        points.push(points[0]);
        let mut s = vec![0.0];
        for pair in points.windows(2) {
            let length = pair[0].distance(pair[1]);
            if length < 1e-5 {
                return Err("中心线存在零长度分段".into());
            }
            s.push(s.last().unwrap() + length);
        }
        let total_length_m = *s.last().unwrap();
        let n = points.len();
        let mut line = Self {
            points,
            s,
            total_length_m,
            closure_error_m: 0.0,
            walked_triangles: 0,
            pruned_spurs: 0,
            half_width_m: vec![4.0; n],
            order: (0..n - 1).collect(),
            nodes: Vec::new(),
        };
        line.build_node(0, n - 1);
        Ok(line)
    }

    fn segment(&self, s: f32) -> (usize, f32) {
        let s = s.rem_euclid(self.total_length_m);
        let i = self
            .s
            .partition_point(|&v| v <= s)
            .saturating_sub(1)
            .min(self.points.len() - 2);
        (i, (s - self.s[i]) / (self.s[i + 1] - self.s[i]))
    }

    pub fn point_at(&self, s: f32) -> (Vec3, Vec3) {
        let (i, t) = self.segment(s);
        (
            self.points[i].lerp(self.points[i + 1], t),
            (self.points[i + 1] - self.points[i]).normalize(),
        )
    }

    pub fn half_width_at(&self, s: f32) -> f32 {
        let (i, t) = self.segment(s);
        self.half_width_m[i] * (1.0 - t) + self.half_width_m[i + 1] * t
    }

    /// Signed offset: positive to the right of the direction of travel, in horizontal metres.
    /// The BVH includes Y, so vertically separated roads do not alias in projection.
    pub fn nearest(&self, p: Vec3) -> (f32, f32, Vec3) {
        self.nearest_with_hint(p, None)
    }

    /// A hint establishes a tight initial bound; the BVH still guarantees a global nearest
    /// segment after a teleport. No frame needs a brute-force pass over the route.
    pub fn nearest_with_hint(&self, p: Vec3, hint: Option<f32>) -> (f32, f32, Vec3) {
        let mut best = (f32::INFINITY, 0usize, 0.0);
        if let Some(s) = hint {
            let (i, _) = self.segment(s);
            let n = self.points.len() - 1;
            for d in -12isize..=12 {
                self.test_segment(
                    (i as isize + d).rem_euclid(n as isize) as usize,
                    p,
                    &mut best,
                );
            }
            // **hint 必须在满足条件时生效**。原实现局部搜完又无条件跑全局 BVH，
            // 结果被全局最近点覆盖：赛道自身靠近时（发夹、平行路段）s 会跳到另一段，
            // 实测表现为 s 在 2400/4100 之间乱跳、圈数永远算不出来、还频繁触发重置。
            //
            // 局部结果落在路面附近（< `LOCAL_ACCEPT_M`）就采信它；只有真的离开
            // 这个范围（飞出去 / 被重置到别处）才退回全局搜索。
            if best.0 <= LOCAL_ACCEPT_M * LOCAL_ACCEPT_M {
                return self.finish_projection(p, best);
            }
            best = (f32::INFINITY, 0usize, 0.0);
        }
        self.nearest_node(0, p, &mut best);
        self.finish_projection(p, best)
    }

    /// 把 (平方距离, 线段索引, 段内参数) 换成 (弧长, 横向偏移, 切线)。
    fn finish_projection(&self, p: Vec3, best: (f32, usize, f32)) -> (f32, f32, Vec3) {
        let (_, i, t) = best;
        let tangent = (self.points[i + 1] - self.points[i]).normalize();
        let q = self.points[i].lerp(self.points[i + 1], t);
        let s = (self.s[i] + t * (self.s[i + 1] - self.s[i])).rem_euclid(self.total_length_m);
        (
            s,
            (p - q).dot(Vec3::Y.cross(tangent).normalize_or_zero()),
            tangent,
        )
    }

    fn test_segment(&self, i: usize, p: Vec3, best: &mut (f32, usize, f32)) {
        let d = self.points[i + 1] - self.points[i];
        let t = ((p - self.points[i]).dot(d) / d.length_squared()).clamp(0.0, 1.0);
        let dist = p.distance_squared(self.points[i] + d * t);
        if dist < best.0 {
            *best = (dist, i, t);
        }
    }

    fn nearest_node(&self, id: usize, p: Vec3, best: &mut (f32, usize, f32)) {
        let node = &self.nodes[id];
        if p.distance_squared(p.clamp(node.min, node.max)) > best.0 {
            return;
        }
        if let Some((a, b)) = node.children {
            let da = p.distance_squared(p.clamp(self.nodes[a].min, self.nodes[a].max));
            let db = p.distance_squared(p.clamp(self.nodes[b].min, self.nodes[b].max));
            let (first, second) = if da < db { (a, b) } else { (b, a) };
            self.nearest_node(first, p, best);
            self.nearest_node(second, p, best);
        } else {
            for &i in &self.order[node.range.clone()] {
                self.test_segment(i, p, best);
            }
        }
    }

    fn build_node(&mut self, lo: usize, hi: usize) -> usize {
        let mut min = Vec3::splat(f32::INFINITY);
        let mut max = Vec3::splat(f32::NEG_INFINITY);
        for &i in &self.order[lo..hi] {
            min = min.min(self.points[i]).min(self.points[i + 1]);
            max = max.max(self.points[i]).max(self.points[i + 1]);
        }
        let id = self.nodes.len();
        self.nodes.push(Node {
            min,
            max,
            range: lo..hi,
            children: None,
        });
        if hi - lo > 8 {
            let size = max - min;
            let axis = if size.x > size.z { 0 } else { 2 };
            let points = &self.points;
            self.order[lo..hi].sort_unstable_by(|&a, &b| {
                (points[a][axis] + points[a + 1][axis])
                    .total_cmp(&(points[b][axis] + points[b + 1][axis]))
            });
            let mid = (lo + hi) / 2;
            let a = self.build_node(lo, mid);
            let b = self.build_node(mid, hi);
            self.nodes[id].children = Some((a, b));
        }
        id
    }
}

fn average_ring(points: &[Vec3], radius: isize) -> Vec<Vec3> {
    let n = points.len() as isize;
    (0..n)
        .map(|i| {
            (-radius..=radius)
                .map(|d| points[(i + d).rem_euclid(n) as usize])
                .sum::<Vec3>()
                / (2 * radius + 1) as f32
        })
        .collect()
}

fn prune_short_spurs(mut points: Vec<Vec3>, max_arc_m: f32) -> (Vec<Vec3>, usize, Vec<usize>) {
    // A spur is a short route excursion whose endpoint returns close to its entry.
    // Unlike a tangent-angle heuristic, this preserves a real hairpin: its two legs are
    // separated by road width, so the endpoint displacement is not a small fraction of arc.
    let mut removed = 0;
    let mut kept: Vec<usize> = (0..points.len()).collect();
    loop {
        let n = points.len();
        if n < 6 {
            break;
        }
        let mut best: Option<(usize, usize, f32)> = None;
        for i in 0..n {
            let mut arc = 0.0;
            let mut j = i + 1;
            while j < i + n {
                arc += points[(j - 1) % n].distance(points[j % n]);
                if arc > max_arc_m {
                    break;
                }
                if j >= i + 2 {
                    let chord = points[i].distance(points[j % n]);
                    if chord < arc * 0.25
                        && best.map(|(_, _, old_arc)| arc > old_arc).unwrap_or(true)
                    {
                        best = Some((i, j % n, arc));
                    }
                }
                j += 1;
            }
        }
        let Some((i, end, arc)) = best else {
            break;
        };
        if std::env::var_os("RD3_DEBUG_CYCLES").is_some() {
            eprintln!(
                "spur arc={arc:.2} chord={:.2} from={:?} to={:?}",
                points[i].distance(points[end]),
                points[i],
                points[end]
            );
        }
        let mut keep = vec![true; n];
        let mut k = (i + 1) % n;
        while k != end {
            keep[k] = false;
            k = (k + 1) % n;
        }
        if keep.iter().filter(|&&v| v).count() < 3 {
            break;
        }
        let next: Vec<_> = points
            .into_iter()
            .zip(keep.iter().copied())
            .filter_map(|(p, keep)| keep.then_some(p))
            .collect();
        kept = kept
            .into_iter()
            .zip(keep)
            .filter_map(|(i, keep)| keep.then_some(i))
            .collect();
        points = next;
        removed += 1;
    }
    (points, removed, kept)
}

/// True if a wall surface is within `clearance` of `p`, sampled at body heights.
fn has_wall_within(track: &TrackData, p: Vec3, clearance: f32) -> bool {
    const DIRS: [Vec3; 8] = [
        Vec3::new(1.0, 0.0, 0.0),
        Vec3::new(-1.0, 0.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(0.0, 0.0, -1.0),
        Vec3::new(0.70710677, 0.0, 0.70710677),
        Vec3::new(-0.70710677, 0.0, 0.70710677),
        Vec3::new(0.70710677, 0.0, -0.70710677),
        Vec3::new(-0.70710677, 0.0, -0.70710677),
    ];
    for height in [0.25, 0.70, 1.15, 1.55] {
        let origin = p + Vec3::Y * height;
        for dir in DIRS {
            let Some(hit) = track.raycast(origin, dir, clearance) else {
                continue;
            };
            if track.surfaces.get(hit.surface).wall && hit.normal.y.abs() < 0.7 {
                return true;
            }
        }
    }
    false
}

fn longest_cycle(
    c: &[Vec3],
    adj: &[Vec<usize>],
    start: usize,
    forward: Vec3,
) -> Result<Vec<usize>, String> {
    let n = c.len();
    // Restrict to the spawn's shared-index component, then strip trees/dead ends (2-core).
    let mut live = vec![false; n];
    live[start] = true;
    let mut queue = VecDeque::from([start]);
    while let Some(a) = queue.pop_front() {
        for &b in &adj[a] {
            if !live[b] {
                live[b] = true;
                queue.push_back(b);
            }
        }
    }
    let mut degrees: Vec<_> = (0..n)
        .map(|i| adj[i].iter().filter(|&&j| live[j]).count())
        .collect();
    for i in 0..n {
        if live[i] && degrees[i] < 2 {
            queue.push_back(i);
        }
    }
    while let Some(a) = queue.pop_front() {
        if !live[a] {
            continue;
        }
        live[a] = false;
        for &b in &adj[a] {
            if live[b] {
                degrees[b] -= 1;
                if degrees[b] < 2 {
                    queue.push_back(b);
                }
            }
        }
    }
    let root = (0..n)
        .filter(|&i| live[i])
        .min_by(|&a, &b| {
            c[a].distance_squared(c[start])
                .total_cmp(&c[b].distance_squared(c[start]))
        })
        .ok_or("起跑赛道表面连通块没有闭环（共享顶点不连通或只有支路）")?;
    let min = (0..n)
        .filter(|&i| live[i])
        .fold(Vec3::splat(f32::INFINITY), |v, i| v.min(c[i]));
    let max = (0..n)
        .filter(|&i| live[i])
        .fold(Vec3::splat(f32::NEG_INFINITY), |v, i| v.max(c[i]));
    let min_cycle_length = (max - min).length() * 1.5;
    let mut seen = vec![false; n];
    let mut depth = vec![0usize; n];
    let mut parent = vec![usize::MAX; n];
    let mut distance = vec![0.0; n];
    let mut best = Vec::new();
    let mut best_len = 0.0;
    let mut best_reversals = usize::MAX;
    let mut stack = vec![(
        root,
        ordered_neighbors(root, forward, c, adj, &live),
        0usize,
    )];
    seen[root] = true;
    while let Some((a, neighbors, cursor)) = stack.last_mut() {
        let a = *a;
        if *cursor == neighbors.len() {
            stack.pop();
            continue;
        }
        let b = neighbors[*cursor];
        *cursor += 1;
        if b == parent[a] {
            continue;
        }
        if !seen[b] {
            seen[b] = true;
            parent[b] = a;
            depth[b] = depth[a] + 1;
            distance[b] = distance[a] + c[a].distance(c[b]);
            stack.push((b, ordered_neighbors(b, c[b] - c[a], c, adj, &live), 0));
        } else if depth[b] < depth[a] && depth[a] - depth[b] >= 5 {
            let length = distance[a] - distance[b] + c[a].distance(c[b]);
            if length >= min_cycle_length {
                let mut path = vec![a];
                let mut x = a;
                while x != b {
                    x = parent[x];
                    path.push(x);
                }
                let route: Vec<_> = path.iter().map(|&i| c[i]).collect();
                let reversals = smoothed_reversal_count(&route);
                // Keep nearly-longest circuit cycles, then choose the route with the fewest
                // genuine 20 m reversals. This avoids letting small mesh-cell cycles win.
                if best.is_empty()
                    || length > best_len * 1.05
                    || (length >= best_len * 0.95
                        && (reversals < best_reversals
                            || (reversals == best_reversals && length > best_len)))
                {
                    best = path;
                    best_len = length;
                    best_reversals = reversals;
                }
            }
        }
    }
    if best.len() < 6 {
        return Err("没有可用的赛道表面闭环（track_surface）".into());
    }
    Ok(best)
}

fn smoothed_reversal_count(points: &[Vec3]) -> usize {
    let n = points.len();
    if n < 3 {
        return usize::MAX;
    }
    let mut cumulative = vec![0.0; n + 1];
    for i in 0..n {
        cumulative[i + 1] = cumulative[i] + points[i].distance(points[(i + 1) % n]);
    }
    let total = cumulative[n];
    if total <= 1.0 {
        return usize::MAX;
    }
    let count = (total / 3.0).ceil() as usize;
    let mut ring: Vec<Vec3> = (0..count)
        .map(|i| {
            let s = i as f32 * total / count as f32;
            let seg = cumulative
                .partition_point(|&v| v <= s)
                .saturating_sub(1)
                .min(n - 1);
            let t = (s - cumulative[seg]) / (cumulative[seg + 1] - cumulative[seg]).max(1e-5);
            points[seg].lerp(points[(seg + 1) % n], t)
        })
        .collect();
    for _ in 0..2 {
        ring = average_ring(&ring, 2);
    }
    let m = ring.len();
    let mut arc = vec![0.0; m + 1];
    for i in 0..m {
        arc[i + 1] = arc[i] + ring[i].distance(ring[(i + 1) % m]);
    }
    let len = arc[m];
    let tangent = |s: f32| {
        let s = s.rem_euclid(len);
        let i = arc
            .partition_point(|&v| v <= s)
            .saturating_sub(1)
            .min(m - 1);
        (ring[(i + 1) % m] - ring[i]).normalize_or_zero()
    };
    let mut reversals = 0;
    let mut previous = None;
    let mut s = 0.0;
    while s < len {
        if tangent(s).dot(tangent(s + 20.0)) < -0.5
            && previous.map(|p: f32| s - p > 30.0).unwrap_or(true)
        {
            reversals += 1;
            previous = Some(s);
        }
        s += 4.0;
    }
    reversals
}

fn ordered_neighbors(
    a: usize,
    heading: Vec3,
    c: &[Vec3],
    adj: &[Vec<usize>],
    live: &[bool],
) -> Vec<usize> {
    let heading = heading.normalize_or_zero();
    let mut result: Vec<_> = adj[a].iter().copied().filter(|&b| live[b]).collect();
    result.sort_by(|&b, &d| {
        heading
            .dot((c[d] - c[a]).normalize_or_zero())
            .total_cmp(&heading.dot((c[b] - c[a]).normalize_or_zero()))
            .then(b.cmp(&d))
    });
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    fn square() -> Centerline {
        Centerline::from_points(vec![
            Vec3::ZERO,
            Vec3::Z * 10.0,
            Vec3::new(10.0, 0.0, 10.0),
            Vec3::X * 10.0,
        ])
        .unwrap()
    }
    #[test]
    fn length_projection_tangent_and_wrap() {
        let c = square();
        assert!((c.total_length_m - 40.0).abs() < 1e-5);
        assert_eq!(c.s, vec![0.0, 10.0, 20.0, 30.0, 40.0]);
        let (s, lateral, tangent) = c.nearest(Vec3::new(2.0, 1.0, 4.0));
        assert!((s - 4.0).abs() < 1e-5);
        assert!((lateral - 2.0).abs() < 1e-5);
        assert_eq!(tangent, Vec3::Z);
        assert_eq!(c.point_at(14.0), (Vec3::new(4.0, 0.0, 10.0), Vec3::X));
        assert_eq!(c.point_at(-5.0), c.point_at(35.0));
        assert_eq!(c.point_at(85.0), c.point_at(5.0));
        assert_eq!(c.point_at(40.0), c.point_at(0.0));
        assert_eq!(
            c.nearest_with_hint(Vec3::new(-3.0, 0.0, 4.0), Some(26.0)).1,
            -3.0
        );
    }
    #[test]
    fn branches_islands_and_small_cycles_do_not_replace_main_loop() {
        let c = vec![
            Vec3::ZERO,
            Vec3::Z * 10.0,
            Vec3::new(10.0, 0.0, 20.0),
            Vec3::new(20.0, 0.0, 10.0),
            Vec3::X * 20.0,
            Vec3::X * 10.0,
            Vec3::new(11.0, 0.0, 1.0),
            Vec3::new(11.0, 0.0, 2.0),
            Vec3::Z * -50.0,
            Vec3::splat(1000.0),
        ];
        let mut adj = vec![vec![]; c.len()];
        for (a, b) in [
            (0, 1),
            (1, 2),
            (2, 3),
            (3, 4),
            (4, 5),
            (5, 0),
            (5, 6),
            (6, 7),
            (7, 5),
            (0, 8),
        ] {
            adj[a].push(b);
            adj[b].push(a);
        }
        let ring = longest_cycle(&c, &adj, 8, Vec3::Z).unwrap();
        assert_eq!(ring.len(), 6);
        assert!(!ring.contains(&8) && !ring.contains(&9));
        assert!(longest_cycle(&c, &adj, 9, Vec3::Z).is_err());
    }
    #[test]
    fn prunes_short_out_and_back_but_keeps_wide_hairpin() {
        let branch = vec![
            Vec3::ZERO,
            Vec3::Z * 5.0,
            Vec3::new(0.2, 0.0, 1.0),
            Vec3::Z * 0.1,
            Vec3::X * 10.0,
            Vec3::X * 10.0 + Vec3::Z * 10.0,
        ];
        let (clean, removed, _) = prune_short_spurs(branch, 10.0);
        assert_eq!(removed, 1);
        assert!(clean.len() < 6);
        let hairpin = vec![
            Vec3::ZERO,
            Vec3::Z * 10.0,
            Vec3::new(8.0, 0.0, 12.0),
            Vec3::new(12.0, 0.0, 12.0),
            Vec3::X * 10.0,
            Vec3::X * 20.0,
        ];
        let (preserved, removed, _) = prune_short_spurs(hairpin.clone(), 10.0);
        assert_eq!(removed, 0);
        assert_eq!(preserved, hairpin);
    }
    #[test]
    fn invalid_points_fail_without_panicking() {
        assert!(Centerline::from_points(vec![]).is_err());
        assert!(Centerline::from_points(vec![Vec3::NAN; 3]).is_err());
    }
}
