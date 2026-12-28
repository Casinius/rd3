//! 物理帧成本微基准：只装配 `RaceField` + 赛道，然后反复 `update(1/60)`。
//!
//! `cargo run --release -p rd3-core --example sim_bench -- don1/rai 600`
//!
//! 输出每次 update 的平均/中位/p95/p99 毫秒。用来判断"物理挪工作线程"值不值得：
//! 如果单帧只有零点几毫秒，挪线程换来的一帧输入延迟就是净亏。

use std::time::Instant;

use rd3_core::{
    assets::AssetRoot,
    racing::{DriveSession, DriverProfile, RaceConfig, RaceField, Racer},
    sim::VehicleInput,
};

fn main() {
    let track_key = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "don1/rai".to_string());
    let frames: usize = std::env::args()
        .nth(2)
        .and_then(|s| s.parse().ok())
        .unwrap_or(600);

    let t0 = Instant::now();
    let root = AssetRoot::from_env();
    let track = root.track(&track_key).expect("track");
    let data = root.car("45gt").expect("car");
    let dims = root.body_dims("45gt").ok().flatten();
    let wheel = root.wheel_geometry("45gt").ok().flatten();
    let axle_z = root.axle_z_positions("45gt").ok().flatten();
    println!("load: {:.1} ms", t0.elapsed().as_secs_f64() * 1e3);

    let seats = [
        ("A", 1.00_f32, 0.0_f32),
        ("B", 0.97, 0.5),
        ("C", 0.95, -0.5),
        ("D", 0.93, 0.3),
    ];
    let mut racers = Vec::new();
    let mut length_m = 0.0_f32;
    for (name, pace, offset) in seats {
        let vehicle = rd3_core::support::vehicle_with_wheel_and_body(
            &data,
            wheel,
            dims.map(|d| d.0),
            axle_z,
            dims,
        );
        let session = DriveSession::start(vehicle, &track).expect("centerline");
        length_m = session
            .line()
            .map(|line| line.total_length_m)
            .unwrap_or(length_m);
        racers.push(Racer::new(
            DriverProfile::new(name)
                .with_pace(pace)
                .with_line_offset(offset),
            session,
        ));
    }
    let mut field = RaceField::new(
        racers,
        RaceConfig {
            laps: 99,
            countdown_s: 0.0,
            grid_gap_m: 6.0,
            grid_lateral_m: 1.6,
            grid_columns: 2,
        },
        length_m,
        None,
    );

    // 预热：等倒计时结束、车动起来，避免把静止状态当成典型负载。
    let dt = 1.0 / 60.0;
    for _ in 0..120 {
        field.update(&track, dt, VehicleInput::default());
    }

    let mut samples = Vec::with_capacity(frames);
    for _ in 0..frames {
        let t = Instant::now();
        field.update(&track, dt, VehicleInput::default());
        samples.push(t.elapsed().as_secs_f64() * 1e3);
    }
    samples.sort_by(f64::total_cmp);
    let mean = samples.iter().sum::<f64>() / samples.len() as f64;
    let p = |q: f64| samples[((samples.len() as f64 - 1.0) * q) as usize];
    println!(
        "SLS-C-v1 update×{}: mean {:.3} ms  p50 {:.3}  p95 {:.3}  p99 {:.3}  max {:.3}  ({} 台车, 1 kHz 子步)",
        frames,
        mean,
        p(0.50),
        p(0.95),
        p(0.99),
        samples[samples.len() - 1],
        field.racers.len()
    );
    println!("→ 60 fps 预算 16.67 ms 的 {:.1}%", mean / 16.67 * 100.0);
}
