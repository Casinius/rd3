//! 这些测试直接读真实资产（默认 `/home/cyan/rd3/decompiled`，可用 `RD3_ASSETS` 覆盖）。
//! 目的是守住“清单声明 = 磁盘现实”，而不是测实现细节。

use glam::Vec3;
use rd3_core::assets::AssetRoot;
use rd3_core::sim::SurfaceProbe;

fn root() -> AssetRoot {
    AssetRoot::from_env()
}

#[test]
fn manifest_matches_known_counts() {
    let top = root().top().expect("manifest.json");
    assert_eq!(top.counts.cars, 66);
    assert_eq!(top.counts.car_glbs, 97);
    assert_eq!(top.counts.tracks, 110);
    assert_eq!(top.counts.track_chunks, 6388);
    assert_eq!(top.tracks.len(), 110);
    assert!(top.tracks.iter().any(|t| t.track_key == "uk11/rai"));
}

#[test]
fn uk11_collision_matches_manifest() {
    let track = root().track("uk11/rai").expect("uk11/rai");
    let cm = track
        .manifest
        .collision_mesh
        .as_ref()
        .expect("collisionMesh");

    assert_eq!(track.collision.indices.len() as u64, cm.triangles);
    assert_eq!(track.collision.indices.len(), 29_326);
    assert_eq!(track.collision.positions.len(), 19_316);
    assert_eq!(
        track.collision.tri_surface.len(),
        track.collision.indices.len()
    );
    assert_eq!(track.collision.dropped_faces, 0);

    let mut names: Vec<&str> = track
        .collision
        .groups
        .iter()
        .map(|g| g.name.as_str())
        .collect();
    names.sort_unstable();
    assert_eq!(
        names,
        vec![
            "ARMCO",
            "CONCRETE",
            "DIRT",
            "GRASS",
            "GRAVEL_ROAD",
            "ROCK",
            "TARMAC",
            "TREE",
            "TYREWALL"
        ]
    );

    // TARMAC 必须是最多的柏油面（4668），GRASS 第二（15107 实际最多）
    let counts = track.collision.surface_counts();
    let get = |n: &str| {
        counts
            .iter()
            .find(|(i, _)| track.surfaces.name(*i) == n)
            .map(|(_, c)| *c)
            .unwrap_or(0)
    };
    assert_eq!(get("TARMAC"), 4668);
    assert_eq!(get("GRASS"), 15_107);
    assert_eq!(counts.iter().map(|(_, c)| *c).sum::<u32>(), 29_326);
}

#[test]
fn every_surface_group_is_hittable_from_outside() {
    let track = root().track("uk11/rai").expect("uk11/rai");
    for (idx, _) in track.collision.surface_counts() {
        let tri = track
            .collision
            .tri_surface
            .iter()
            .position(|&s| s == idx)
            .expect("该路面必然至少有一个三角形");
        let [a, b, c] = track.collision.triangle(tri as u32);
        let centroid = (a + b + c) / 3.0;
        // 不能用“从正上方往下打”：ARMCO/TYREWALL/TREE 是竖直或封闭几何，
        // 上方射线会先命中它们脚下的草地。沿几何法线从外侧 0.25 m 打进去才对。
        let n = (b - a).cross(c - a).normalize_or_zero();
        assert!(
            n.length() > 0.5,
            "退化三角形 {} @ {centroid:?}",
            track.surfaces.name(idx)
        );
        let hit = track
            .raycast(centroid + n * 0.25, -n, 2.0)
            .or_else(|| track.raycast(centroid - n * 0.25, n, 2.0))
            .unwrap_or_else(|| panic!("{} 沿法线打不到 @ {centroid:?}", track.surfaces.name(idx)));
        assert_eq!(
            track.surfaces.name(hit.surface),
            track.surfaces.name(idx),
            "命中了别的路面 @ {centroid:?}"
        );
    }
}

#[test]
fn probe_trait_reports_surface() {
    let track = root().track("uk11/rai").expect("uk11/rai");
    // 碰撞网格只覆盖可行驶/可撞区域，世界原点未必有地面；取一块 TARMAC 的中点打。
    let tri = track
        .collision
        .tri_surface
        .iter()
        .position(|&s| track.surfaces.name(s) == "TARMAC")
        .expect("uk11/rai 有 TARMAC");
    let [a, b, c] = track.collision.triangle(tri as u32);
    let centroid = (a + b + c) / 3.0;
    let hit = track
        .ray(centroid + Vec3::Y * 2.0, Vec3::NEG_Y, 10.0)
        .expect("TARMAC 上方应能打到地面");
    assert_eq!(track.surfaces.name(hit.surface), "TARMAC");
    assert!(hit.surface < track.surfaces.len() as u8);
    assert!(hit.normal.y > 0.0, "向下的射线应得到朝上的法线");
}

#[test]
fn car_data_parses_with_confidence_aware_fields() {
    let car = root().car("45gt").expect("45gt");
    let mech = car.active_mech();
    assert_eq!(mech.mass_kg, Some(890.0));
    assert_eq!(mech.drive_layout.as_deref(), Some("Rear"));
    assert!((mech.engine_max_speed_rad_s.unwrap() - 994.83).abs() < 1.0);
    assert_eq!(mech.gear_ratios().len(), 5, "槽位 6 为 0，应被丢弃");
    assert!(car.curve.is_some(), "engine-curves.json 里应有 45gt");
    assert!(
        mech.front_tire_width_m_candidate.is_some(),
        "45gt 该字段有值（0.0）"
    );
}

#[test]
fn surface_table_is_contiguous_and_named() {
    let s = root().surfaces().expect("surface-map.json");
    assert_eq!(s.len(), 42);
    assert_eq!(s.name(0), "TARMAC");
    assert_eq!(s.name(15), "SNOW");
    assert!(s.get(0).on_road);
    assert!(s.get(6).wall, "ARMCO 是墙");
}
