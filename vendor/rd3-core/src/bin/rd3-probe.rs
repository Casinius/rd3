//! `rd3-probe` — 无窗口自检工具。CI 与验证线程用这个，而不是跑图形。
//!
//! ```text
//! rd3-probe                 # 默认 uk11/rai
//! rd3-probe spa1/sun        # 指定赛道
//! rd3-probe --all           # 遍历全部 110 条变体，校验清单与 OBJ 一致
//! ```

use std::time::Instant;

use rd3_core::assets::AssetRoot;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let root = AssetRoot::from_env();
    println!("assets: {}", root.root().display());

    let top = match root.top() {
        Ok(t) => t,
        Err(e) => {
            eprintln!("读 manifest.json 失败: {e}");
            std::process::exit(2);
        }
    };
    println!(
        "top: cars={} carGlbs={} tracks={} chunks={} textures={}",
        top.counts.cars,
        top.counts.car_glbs,
        top.counts.tracks,
        top.counts.track_chunks,
        top.counts.track_textures
    );

    if args.iter().any(|a| a == "--all") {
        std::process::exit(verify_all(&root));
    }

    let key = args
        .iter()
        .find(|a| !a.starts_with('-'))
        .cloned()
        .unwrap_or_else(|| "uk11/rai".to_string());

    let t0 = Instant::now();
    let track = match root.track(&key) {
        Ok(t) => t,
        Err(e) => {
            eprintln!("装载赛道 {key} 失败: {e}");
            std::process::exit(2);
        }
    };
    let load_ms = t0.elapsed().as_secs_f64() * 1000.0;

    let m = &track.manifest;
    let resident: Vec<&str> = m.resident_chunks().map(|c| c.name.as_str()).collect();
    let streamed = m.streamed_chunks().count();
    println!(
        "track {key}: chunks={} (resident={:?}, streamed={}) tris={} glb={:.1} MB",
        m.chunks.len(),
        resident,
        streamed,
        m.counts.triangles,
        m.counts.bytes as f64 / 1e6
    );
    println!(
        "  collision: {} tris, {} verts, {} groups, dropped={}, load={:.1} ms",
        track.collision.indices.len(),
        track.collision.positions.len(),
        track.collision.groups.len(),
        track.collision.dropped_faces,
        load_ms
    );
    let (nodes, tris) = track.bvh.stats();
    println!("  bvh: {nodes} nodes for {tris} tris");

    let mut per_surface = String::new();
    for (idx, count) in track.collision.surface_counts() {
        if idx
            != track
                .collision
                .surface_counts()
                .first()
                .map(|x| x.0)
                .unwrap_or(255)
        {
            per_surface.push(' ');
        }
        per_surface.push_str(&format!("{}={count}", track.surfaces.name(idx)));
    }
    println!("  surfaces: {per_surface}");

    // 每条路面取一个代表三角形，沿法线从外侧打进去，验证 BVH + tri_surface 的对应关系。
    let mut checked = 0;
    let mut hits = 0;
    for (idx, _) in track.collision.surface_counts() {
        let tri = track
            .collision
            .tri_surface
            .iter()
            .position(|&s| s == idx)
            .expect("有计数的路面必然有三角形");
        let [a, b, c] = track.collision.triangle(tri as u32);
        let centroid = (a + b + c) / 3.0;
        // 沿几何法线从外侧打进去：墙（ARMCO/TYREWALL）是竖直的，从正上方打会先命中草地。
        let n = (b - a).cross(c - a).normalize_or_zero();
        checked += 1;
        let probe = track
            .raycast(centroid + n * 0.25, -n, 2.0)
            .or_else(|| track.raycast(centroid - n * 0.25, n, 2.0));
        match probe {
            Some(h) => {
                hits += 1;
                let got = track
                    .surfaces
                    .name(track.collision.tri_surface[h.tri as usize]);
                if got != track.surfaces.name(idx) {
                    println!(
                        "  ! 路面不一致：期望 {}，命中 {got} @ {:?}",
                        track.surfaces.name(idx),
                        centroid
                    );
                }
            }
            None => println!("  ! 未命中：{} @ {:?}", track.surfaces.name(idx), centroid),
        }
    }
    println!("  ray probes: {hits}/{checked} hit");

    let bad = check_counts(&root, &key);
    if bad.is_empty() {
        println!("  counts: OK");
    } else {
        for b in &bad {
            println!("  ! {b}");
        }
        std::process::exit(1);
    }
}

fn check_counts(root: &AssetRoot, key: &str) -> Vec<String> {
    let mut problems = Vec::new();
    let top = match root.top() {
        Ok(t) => t,
        Err(e) => return vec![format!("manifest: {e}")],
    };
    let Some(entry) = top.tracks.iter().find(|t| t.track_key == key) else {
        return vec![format!("清单里没有 {key}")];
    };
    let Ok(track) = root.track(key) else {
        return vec![format!("装载 {key} 失败")];
    };
    if let Some(cm) = &track.manifest.collision_mesh {
        if cm.triangles != track.collision.indices.len() as u64 {
            problems.push(format!(
                "collisionMesh.triangles={} 但 OBJ 里是 {}",
                cm.triangles,
                track.collision.indices.len()
            ));
        }
        let groups = cm.groups.len();
        if groups != track.collision.groups.len() {
            problems.push(format!(
                "collisionMesh.groups={groups} 但解析出 {}",
                track.collision.groups.len()
            ));
        }
    }
    if entry.chunks as usize != track.manifest.chunks.len() {
        problems.push(format!(
            "top.chunks={} 但赛道清单有 {}",
            entry.chunks,
            track.manifest.chunks.len()
        ));
    }
    problems
}

fn verify_all(root: &AssetRoot) -> i32 {
    let top = match root.top() {
        Ok(t) => t,
        Err(e) => {
            eprintln!("manifest: {e}");
            return 2;
        }
    };
    let t0 = Instant::now();
    let mut failures = 0;
    let mut total_tris = 0u64;
    for entry in &top.tracks {
        match root.track(&entry.track_key) {
            Ok(track) => {
                total_tris += track.collision.indices.len() as u64;
                let problems = check_counts(root, &entry.track_key);
                if !problems.is_empty() {
                    failures += 1;
                    eprintln!("{}: {}", entry.track_key, problems.join("; "));
                }
            }
            Err(e) => {
                failures += 1;
                eprintln!("{}: {e}", entry.track_key);
            }
        }
    }
    println!(
        "verify-all: {} tracks, {} collision tris, {:.1}s, {} failures",
        top.tracks.len(),
        total_tris,
        t0.elapsed().as_secs_f64(),
        failures
    );
    i32::from(failures > 0)
}
