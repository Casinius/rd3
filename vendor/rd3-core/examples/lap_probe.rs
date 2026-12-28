//! Reproducible real-asset acceptance without rendering. Same car and controller as the app.
//! cargo run -j 2 -p rd3-core --example lap_probe -- 400 [track]
//!
//! 驾驶循环（子步累积、自动驾驶、重置、计圈、覆盖率）全部在
//! [`rd3_core::racing::DriveSession`] 里，本示例只负责读资产、打印与写 CSV。
use glam::Vec3;
use rd3_core::{
    assets::AssetRoot,
    racing::{DriveMode, DriveSession, format_lap},
    sim::Vehicle,
};

fn main() {
    let seconds: usize = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(400);
    let root = AssetRoot::from_env();
    let track_key = std::env::args()
        .nth(2)
        .unwrap_or_else(|| "don1/rai".to_string());
    let track = root.track(&track_key).unwrap();
    let data = root.car("45gt").unwrap();
    let dims = root.body_dims("45gt").unwrap();
    let vehicle = rd3_core::support::vehicle_with_wheel_and_body(
        &data,
        root.wheel_geometry("45gt").unwrap(),
        dims.map(|d| d.0),
        root.axle_z_positions("45gt").unwrap(),
        dims,
    );

    let now = std::time::Instant::now();
    let mut session = DriveSession::start(vehicle, &track).expect("centerline");
    let start_ms = now.elapsed().as_secs_f64() * 1000.0;
    let state = session.vehicle().state();
    let forward = state.rotation * Vec3::Z;
    println!(
        "spawn: {:?} yaw={:.6}",
        state.position,
        forward.x.atan2(forward.z)
    );
    let total_length_m = {
        let line = session.line().expect("DriveSession::start 一定带中心线");
        println!(
            "centerline: points={} total_length_m={:.3} closure_error_m={:.6} walked_triangles={} pruned_spurs={} start_ms={:.2}",
            line.points.len(),
            line.total_length_m,
            line.closure_error_m,
            line.walked_triangles,
            line.pruned_spurs,
            start_ms
        );
        line.total_length_m
    };

    let mut csv = String::from("t,s,lateral,speed,target,x,y,z,tarmac,steer\n");
    const DT: f32 = 0.02;
    for frame in 0..seconds * 50 {
        let out = session.update(&track, DT, DriveMode::Autopilot);
        if out.reset {
            println!(
                "RESET t={:.2} s={:.1} lateral={:.1}",
                frame as f32 * DT,
                session.pilot().s,
                session.pilot().lateral_m
            );
        }
        if let Some(lap) = out.lap {
            println!(
                "圈 {} 完成: {}（最佳 {}）",
                lap.number,
                format_lap(lap.seconds),
                format_lap(lap.best_seconds)
            );
        }
        let state = out.state;
        // 覆盖率判据**保持原样**：四轮全在 TARMAC 才算在路上（不是放宽给自动驾驶用
        // 的"两轮"口径——那个只喂给 `Autopilot::update` 的 on_tarmac）。
        let road = state
            .wheels
            .iter()
            .all(|w| w.contact && track.surfaces.name(w.surface) == "TARMAC");

        if frame % 50 == 0 {
            let telemetry = session.telemetry();
            println!(
                "t={:.0} s={:.1}/{:.0} lat={:.2} v={:.1} target={:.1} {} 轮着地{} steer={:.3} coverage={:.3}% prog={:.1} valid={} resets={}",
                frame as f32 * DT,
                telemetry.progress_m,
                total_length_m,
                telemetry.lateral_m,
                state.speed_mps * 3.6,
                telemetry.target_speed_mps * 3.6,
                track.surfaces.name(state.surface),
                state.wheels.iter().filter(|w| w.contact).count(),
                out.input.steer,
                telemetry.coverage.tarmac_percent(),
                session.laps().progress_debug(),
                session.laps().valid_debug(),
                telemetry.coverage.resets
            );
        }
        if frame % 5 == 0 {
            let telemetry = session.telemetry();
            csv.push_str(&format!(
                "{},{},{},{},{},{},{},{},{},{}\n",
                frame as f32 * DT,
                telemetry.progress_m,
                telemetry.lateral_m,
                state.speed_mps,
                telemetry.target_speed_mps,
                state.position.x,
                state.position.y,
                state.position.z,
                road,
                out.input.steer
            ));
        }
    }
    std::fs::write("/tmp/lap-probe.csv", csv).unwrap();
    let coverage = session.coverage();
    println!(
        "FINAL laps={} tarmac={}/{} ({:.4}%) reset_frames={} resets={}",
        session.laps().completed_laps,
        coverage.tarmac_frames,
        coverage.frames,
        coverage.tarmac_percent(),
        coverage.reset_frames,
        coverage.resets
    );
}
