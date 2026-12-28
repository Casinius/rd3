use glam::Vec3;

/// Existing wide-TARMAC / forward-clearance spawn policy, shared with headless validation.
pub fn find_track_start(
    track: &rd3_vehicle_data::assets::TrackData,
) -> Result<(Vec3, f32), String> {
    // 选起跑点：一块朝上的 TARMAC，且四周 6 m 内仍是柏油。
    // 只挑“朝上”不够——uk11/rai 的 TARMAC 只占 16%，随机一块边缘三角形
    // 一起步就冲出路面。`collision.obj` 是 clocksign 绕序，法线要取反。
    let is_tarmac_at = |p: glam::Vec3| -> bool {
        track
            .raycast(p + glam::Vec3::Y * 40.0, glam::Vec3::NEG_Y, 80.0)
            .map(|h| track.surfaces.is_track_surface(h.surface))
            .unwrap_or(false)
    };

    // 候选起跑点：一块朝上的 TARMAC，且四周 6 m 内仍是柏油。
    //
    // **不能只取第一个**：实测第一个候选常落在路面边缘，车头随便朝一个方向，
    // 直行 10 m 就出界（USD: 自动驾驶 25 m 冲到草地上卡在 0.1 km/h）。
    // 这里收集全部候选，再按"前方最远仍是柏油"打分挑最好的一个。
    let mut cands: Vec<(glam::Vec3, glam::Vec2)> = track
        .collision
        .tri_surface
        .iter()
        .enumerate()
        .filter_map(|(i, &s)| {
            if !track.surfaces.is_track_surface(s) {
                return None;
            }
            let [a, b, c] = track.collision.triangle(i as u32);
            let n = (c - a).cross(b - a).normalize_or_zero();
            if n.y <= 0.95 {
                return None;
            }
            let centroid = (a + b + c) / 3.0;
            let wide = [
                glam::Vec3::X * 6.0,
                glam::Vec3::NEG_X * 6.0,
                glam::Vec3::Z * 6.0,
                glam::Vec3::NEG_Z * 6.0,
            ]
            .iter()
            .all(|d| is_tarmac_at(centroid + *d));
            if !wide || !is_tarmac_at(centroid) {
                return None;
            }
            let dir = (b - a).normalize_or_zero();
            Some((centroid, glam::Vec2::new(dir.x, dir.z).normalize_or_zero()))
        })
        .collect();

    // 打分用的距离：赛道宽度级别的 10 m 到直线加速能跑完的 80 m。
    const PROBES: [f32; 6] = [10.0, 20.0, 30.0, 45.0, 60.0, 80.0];

    // 候选可能上千（tarmac 占 16%），全部 16 方向 × 6 距离扫一遍太慢。
    // 均匀抽样到最多 ~150 个，仍覆盖整条赛道。
    let stride = (cands.len() / 150).max(1);
    let mut best: Option<(glam::Vec3, f32, usize)> = None;
    for (centroid, base) in cands.drain(..).step_by(stride) {
        for k in 0..16 {
            let ang = k as f32 * std::f32::consts::TAU / 16.0;
            let d = glam::Vec2::new(
                base.x * ang.cos() - base.y * ang.sin(),
                base.x * ang.sin() + base.y * ang.cos(),
            );
            let score = PROBES
                .iter()
                .filter(|&&dist| is_tarmac_at(centroid + glam::Vec3::new(d.x, 0.0, d.y) * dist))
                .count();
            if best.map(|(_, _, b)| score > b).unwrap_or(true) {
                best = Some((centroid, d.y.atan2(d.x), score));
            }
        }
    }

    let start = best.map(|(c, yaw, _)| (c, yaw)).ok_or_else(|| {
        let mut names: Vec<&str> = track
            .collision
            .tri_surface
            .iter()
            .map(|&s| track.surfaces.name(s))
            .collect();
        names.sort_unstable();
        names.dedup();
        format!("找不到足够宽的赛道起跑点（track_surface 未命中）；现有路面: {names:?}")
    })?;

    Ok(start)
}
