//! 碰撞三角网的 BVH 与射线查询。
//!
//! Deterministic median BVH supplies wheel rays and chassis AABB candidates.
//! Parry performs chassis narrow-phase queries using the same glam coordinates.
//!
//! 建树是中位切分（不是 SAH）：确定性、无随机、O(n log n)。

use glam::Vec3;

/// 一次射线命中。
#[derive(Debug, Clone, Copy)]
pub struct Hit {
    /// 沿单位方向的距离。
    pub t: f32,
    pub point: Vec3,
    /// 已按射线来向翻转（保证 `normal.dot(dir) < 0`），便于直接当接触法线。
    pub normal: Vec3,
    /// 命中的三角形索引，用于查 `tri_surface[tri]`。
    pub tri: u32,
    /// 路面索引，由调用方填充（BVH 本身不知道路面）。
    pub surface: u8,
}

#[derive(Debug, Clone, Copy)]
struct Node {
    min: [f32; 3],
    max: [f32; 3],
    /// 内部节点：左右孩子下标；叶子：未使用。
    left: u32,
    right: u32,
    /// 大于 0 表示叶子，值为三角形个数。
    count: u32,
    /// 叶子的起始位置（指向 `order`）。
    start: u32,
}

const LEAF_SIZE: usize = 4;

pub struct Bvh {
    nodes: Vec<Node>,
    /// 三角形索引的排列，叶子区间 `[start, start+count)`。
    order: Vec<u32>,
    tri_count: u32,
}

impl Bvh {
    pub fn tri_count(&self) -> u32 {
        self.tri_count
    }

    pub fn node_count(&self) -> usize {
        self.nodes.len()
    }

    pub fn build(positions: &[Vec3], indices: &[[u32; 3]]) -> Self {
        let n = indices.len();
        let mut order: Vec<u32> = (0..n as u32).collect();
        let mut centroids: Vec<Vec3> = Vec::with_capacity(n);
        for tri in indices {
            let c = (positions[tri[0] as usize]
                + positions[tri[1] as usize]
                + positions[tri[2] as usize])
                / 3.0;
            centroids.push(c);
        }

        let mut bvh = Bvh {
            nodes: Vec::with_capacity(2 * n.max(1) / LEAF_SIZE + 8),
            order: Vec::new(),
            tri_count: n as u32,
        };

        if n > 0 {
            bvh.root_of(&mut order[..], 0, n, positions, indices, &centroids, 0);
        }
        bvh.order = order;
        bvh
    }

    #[allow(clippy::too_many_arguments)]
    fn root_of(
        &mut self,
        order: &mut [u32],
        lo: usize,
        hi: usize,
        positions: &[Vec3],
        indices: &[[u32; 3]],
        centroids: &[Vec3],
        depth: u32,
    ) -> u32 {
        let (mut cmin, mut cmax) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for &t in &order[lo..hi] {
            let c = centroids[t as usize];
            cmin = cmin.min(c);
            cmax = cmax.max(c);
        }
        let extent = cmax - cmin;
        let axis = if extent.x >= extent.y && extent.x >= extent.z {
            0
        } else if extent.y >= extent.z {
            1
        } else {
            2
        };

        let node_index = self.nodes.len() as u32;
        let count = hi - lo;
        if count <= LEAF_SIZE || depth >= 28 || extent[axis] <= 1e-6 {
            let (mut nmin, mut nmax) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
            for &t in &order[lo..hi] {
                let tri = indices[t as usize];
                for &vi in tri.iter() {
                    let p = positions[vi as usize];
                    nmin = nmin.min(p);
                    nmax = nmax.max(p);
                }
            }
            self.nodes.push(Node {
                min: nmin.to_array(),
                max: nmax.to_array(),
                left: 0,
                right: 0,
                count: count as u32,
                start: lo as u32,
            });
            return node_index;
        }

        // 中位切分：取该轴质心中位数
        let mid = lo + count / 2;
        order[lo..hi].select_nth_unstable_by(mid - lo, |&a, &b| {
            centroids[a as usize][axis].total_cmp(&centroids[b as usize][axis])
        });

        self.nodes.push(Node {
            min: [0.0; 3],
            max: [0.0; 3],
            left: 0,
            right: 0,
            count: 0,
            start: 0,
        });
        let left = self.root_of(order, lo, mid, positions, indices, centroids, depth + 1);
        let right = self.root_of(order, mid, hi, positions, indices, centroids, depth + 1);

        let (mut nmin, mut nmax) = (Vec3::splat(f32::INFINITY), Vec3::splat(f32::NEG_INFINITY));
        for child in [left, right] {
            let c = &self.nodes[child as usize];
            nmin = nmin.min(Vec3::from(c.min));
            nmax = nmax.max(Vec3::from(c.max));
        }
        self.nodes[node_index as usize] = Node {
            min: nmin.to_array(),
            max: nmax.to_array(),
            left,
            right,
            count: 0,
            start: 0,
        };
        node_index
    }

    /// Append candidate triangle indices overlapping an AABB (leaf bounds may
    /// conservatively include neighbours). Deterministic left-before-right DFS.
    pub fn query_aabb(&self, min: Vec3, max: Vec3, out: &mut Vec<u32>) {
        if self.nodes.is_empty() {
            return;
        }
        let mut stack = [0u32; 64];
        let mut count = 1;
        while count > 0 {
            count -= 1;
            let node = &self.nodes[stack[count] as usize];
            if Vec3::from(node.min).cmpgt(max).any() || Vec3::from(node.max).cmplt(min).any() {
                continue;
            }
            if node.count > 0 {
                let start = node.start as usize;
                out.extend_from_slice(&self.order[start..start + node.count as usize]);
            } else {
                stack[count] = node.right;
                stack[count + 1] = node.left;
                count += 2;
            }
        }
    }

    /// 最近命中。`dir` 必须已归一化。
    pub fn raycast(
        &self,
        positions: &[Vec3],
        indices: &[[u32; 3]],
        origin: Vec3,
        dir: Vec3,
        max_dist: f32,
    ) -> Option<Hit> {
        if self.nodes.is_empty() || max_dist <= 0.0 {
            return None;
        }
        let inv = Vec3::new(1.0 / dir.x, 1.0 / dir.y, 1.0 / dir.z);
        let mut best = Hit {
            t: max_dist,
            point: Vec3::ZERO,
            normal: Vec3::Y,
            tri: 0,
            surface: 0,
        };
        let mut found = false;

        let mut stack: [u32; 64] = [0; 64];
        let mut sp = 0usize;
        stack[sp] = 0;
        sp += 1;

        while sp > 0 {
            sp -= 1;
            let node = &self.nodes[stack[sp] as usize];
            if !aabb_hit(node.min, node.max, origin, inv, best.t) {
                continue;
            }
            if node.count > 0 {
                let start = node.start as usize;
                let end = start + node.count as usize;
                for &t in &self.order[start..end] {
                    let tri = indices[t as usize];
                    let (a, b, c) = (
                        positions[tri[0] as usize],
                        positions[tri[1] as usize],
                        positions[tri[2] as usize],
                    );
                    if let Some(hit) = ray_tri(origin, dir, a, b, c, best.t) {
                        best = Hit {
                            t: hit.0,
                            point: hit.1,
                            normal: hit.2,
                            tri: t,
                            surface: 0,
                        };
                        found = true;
                    }
                }
            } else if sp + 2 <= stack.len() {
                stack[sp] = node.left;
                stack[sp + 1] = node.right;
                sp += 2;
            }
        }

        found.then_some(best)
    }

    /// 包围盒与射线求交次数，用于自检/性能观察。
    pub fn stats(&self) -> (usize, u32) {
        (self.nodes.len(), self.tri_count)
    }
}

#[inline]
fn aabb_hit(min: [f32; 3], max: [f32; 3], o: Vec3, inv: Vec3, t_max: f32) -> bool {
    let t1 = (Vec3::from(min) - o) * inv;
    let t2 = (Vec3::from(max) - o) * inv;
    let tmin = t1.min(t2).max_element().max(0.0);
    let tmax = t1.max(t2).min_element().min(t_max);
    tmin <= tmax
}

/// Möller–Trumbore，双面。
#[inline]
fn ray_tri(o: Vec3, d: Vec3, a: Vec3, b: Vec3, c: Vec3, t_max: f32) -> Option<(f32, Vec3, Vec3)> {
    const EPS: f32 = 1e-7;
    let e1 = b - a;
    let e2 = c - a;
    let p = d.cross(e2);
    let det = e1.dot(p);
    if det.abs() < EPS {
        return None;
    }
    let inv = 1.0 / det;
    let tv = o - a;
    let u = tv.dot(p) * inv;
    if !(-EPS..=1.0 + EPS).contains(&u) {
        return None;
    }
    let q = tv.cross(e1);
    let v = d.dot(q) * inv;
    if v < -EPS || u + v > 1.0 + EPS {
        return None;
    }
    let t = e2.dot(q) * inv;
    if t <= EPS || t > t_max {
        return None;
    }
    let mut n = e1.cross(e2).normalize_or_zero();
    if n.dot(d) > 0.0 {
        n = -n;
    }
    Some((t, o + d * t, n))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn plane() -> (Vec<Vec3>, Vec<[u32; 3]>) {
        // 20x20 米平板，2x2 三角形，y=0
        let p = vec![
            Vec3::new(-10.0, 0.0, -10.0),
            Vec3::new(10.0, 0.0, -10.0),
            Vec3::new(10.0, 0.0, 10.0),
            Vec3::new(-10.0, 0.0, 10.0),
        ];
        let i = vec![[0, 1, 2], [0, 2, 3]];
        (p, i)
    }

    #[test]
    fn hits_plane_and_faces_ray() {
        let (p, i) = plane();
        let bvh = Bvh::build(&p, &i);
        let hit = bvh
            .raycast(&p, &i, Vec3::new(1.0, 5.0, 1.0), Vec3::NEG_Y, 100.0)
            .expect("should hit");
        assert!((hit.t - 5.0).abs() < 1e-4, "t={}", hit.t);
        assert!(hit.normal.y > 0.9, "normal 应朝上: {:?}", hit.normal);
    }

    #[test]
    fn misses_outside() {
        let (p, i) = plane();
        let bvh = Bvh::build(&p, &i);
        assert!(
            bvh.raycast(&p, &i, Vec3::new(50.0, 5.0, 0.0), Vec3::NEG_Y, 100.0)
                .is_none()
        );
    }

    #[test]
    fn agrees_with_bruteforce() {
        // 确定性伪随机：LCG
        let mut s: u64 = 0x2545_F491_4F6C_DD1D;
        let mut rnd = || {
            s = s
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((s >> 33) as f32 / (1u64 << 31) as f32) * 2.0 - 1.0
        };

        let n = 400;
        let mut positions = Vec::with_capacity(n * 3);
        for _ in 0..n * 3 {
            positions.push(Vec3::new(rnd() * 20.0, rnd() * 5.0, rnd() * 20.0));
        }
        let indices: Vec<[u32; 3]> = (0..n)
            .map(|k| [k as u32 * 3, k as u32 * 3 + 1, k as u32 * 3 + 2])
            .collect();
        let bvh = Bvh::build(&positions, &indices);

        for _ in 0..300 {
            let o = Vec3::new(rnd() * 30.0, 10.0 + rnd() * 5.0, rnd() * 30.0);
            let d = (Vec3::new(rnd(), -1.0 + rnd() * 0.2, rnd())).normalize();
            let fast = bvh.raycast(&positions, &indices, o, d, 100.0).map(|h| h.t);
            let mut slow = None::<f32>;
            for tri in &indices {
                let (a, b, c) = (
                    positions[tri[0] as usize],
                    positions[tri[1] as usize],
                    positions[tri[2] as usize],
                );
                if let Some((t, _, _)) = ray_tri(o, d, a, b, c, 100.0) {
                    slow = Some(slow.map_or(t, |s| s.min(t)));
                }
            }
            match (fast, slow) {
                (Some(f), Some(sl)) => assert!((f - sl).abs() < 1e-3, "bvh={f} brute={sl}"),
                (None, None) => {}
                (a, b) => panic!("不一致 bvh={a:?} brute={b:?}"),
            }
        }
    }
}
