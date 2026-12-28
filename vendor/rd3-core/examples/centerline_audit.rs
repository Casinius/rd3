//! 中心线审计：沿 s 每 2 m 采样，检查中心线点**正下方**是否有地面。
//!
//! `cargo run -j 2 -q -p rd3-core --example centerline_audit -- uk11/rai 0 600`
//!
//! 用来回答"自动驾驶沿中心线走却悬空/掉下去"是中心线走错段，还是碰撞网格有洞。
use glam::Vec3;
use rd3_core::{assets::AssetRoot, centerline::Centerline, racing::find_track_start};

fn main() {
    let mut args = std::env::args().skip(1);
    let track_key = args.next().unwrap_or_else(|| "uk11/rai".to_string());
    let from: f32 = args.next().and_then(|v| v.parse().ok()).unwrap_or(0.0);
    let to: f32 = args.next().and_then(|v| v.parse().ok()).unwrap_or(600.0);
    let step_m: f32 = args.next().and_then(|v| v.parse().ok()).unwrap_or(2.0);

    let root = AssetRoot::from_env();
    let track = root.track(&track_key).expect("track");
    let (start, yaw) = find_track_start(&track).expect("start");
    let line = Centerline::build(&track, start, glam::Quat::from_rotation_y(yaw) * Vec3::Z)
        .expect("centerline");
    println!(
        "centerline: points={} total={:.1} m closure={:.4} m",
        line.points.len(),
        line.total_length_m,
        line.closure_error_m
    );

    // 折返检测：每 4 m 取切线，与 20 m 后的切线反向即认为路径在此掉头。
    let total = line.total_length_m;
    let step = 4.0_f32;
    let mut reversals: Vec<f32> = Vec::new();
    let mut s_scan = 0.0_f32;
    while s_scan < total {
        let (_, t0) = line.point_at(s_scan);
        let (_, t1) = line.point_at((s_scan + 20.0) % total);
        if t0.dot(t1) < -0.5
            && reversals
                .last()
                .map(|x| (x - s_scan).abs() > 30.0)
                .unwrap_or(true)
        {
            reversals.push(s_scan);
        }
        s_scan += step;
    }
    println!(
        "折返点(20 m 后切线反向, 30 m 内去重) 共 {} 处: {:?}",
        reversals.len(),
        reversals
            .iter()
            .map(|v| (v / 10.0).round() * 10.0)
            .collect::<Vec<_>>()
    );

    // 自重叠检测：真正的闭环不会与自己在弧长上"远、空间上近"。
    // 出-回型赛道(如 uk11/rai)会在整段上自重叠。
    {
        let total = line.total_length_m;
        let n = (total / 2.0) as usize;
        let pts: Vec<(f32, Vec3)> = (0..n)
            .map(|i| {
                let s = i as f32 * total / n as f32;
                (s, line.point_at(s).0)
            })
            .collect();
        let mut overlap = 0usize;
        let mut examples = Vec::new();
        for i in 0..pts.len() {
            for j in (i + 1)..pts.len() {
                let ds = pts[j].0 - pts[i].0;
                let ds = ds.min(total - ds); // 环形距离
                if ds < 60.0 {
                    continue;
                }
                let d = glam::Vec2::new(pts[i].1.x - pts[j].1.x, pts[i].1.z - pts[j].1.z).length();
                if d < 4.0 {
                    overlap += 1;
                    if examples.len() < 6 {
                        examples.push((pts[i].0, pts[j].0, d));
                    }
                }
            }
        }
        println!(
            "自重叠采样点 {} 个(占比 {:.1}%)；示例(弧长a, 弧长b, 平面距离m): {:?}",
            overlap,
            overlap as f32 * 100.0 / pts.len() as f32,
            examples
                .iter()
                .map(|(a, b, d)| (
                    (a / 10.0).round() * 10.0,
                    (b / 10.0).round() * 10.0,
                    (d * 10.0).round() / 10.0
                ))
                .collect::<Vec<_>>()
        );
    }

    let mut gaps = 0usize;
    let mut worst = 0.0f32;
    let mut s = from;
    let mut prev_gap = false;
    while s <= to {
        let (p, _t) = line.point_at(s);
        let hit = track.raycast(p + Vec3::Y * 5.0, Vec3::NEG_Y, 40.0);
        let (dy, name) = match hit {
            Some(h) => (p.y - h.point.y, track.surfaces.name(h.surface).to_string()),
            None => (f32::NAN, "NONE".to_string()),
        };
        let bad = !dy.is_finite() || dy.abs() > 1.5;
        if bad && !prev_gap {
            println!("--- 悬空段开始 s={:.1} ---", s);
            gaps += 1;
        }
        if !bad && prev_gap {
            println!("--- 回到地面 s={:.1} ---", s);
        }
        prev_gap = bad;
        if dy.is_finite() {
            worst = worst.max(dy.abs());
        }
        println!(
            "s={:7.1} p=({:8.2},{:7.2},{:8.2}) surface={:8} dy={:6.2} m{}",
            s,
            p.x,
            p.y,
            p.z,
            name,
            dy,
            if bad { "   <== 悬空" } else { "" }
        );
        s += step_m;
    }
    println!("悬空段数(区间) {gaps}，最大高差 {worst:.2} m");
}
