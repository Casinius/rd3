//! 无渲染多车比赛验收：4 台 45gt，不同 pace / 横向偏移，don1 跑两圈。
//!
//! cargo run -j 2 -q -p rd3-core --example race_probe -- 2 don1/rai
//!
//! 全部驾驶循环在 `DriveSession`，比赛规则在 `RaceField`；本示例只负责装配与打印。

use parry3d::query::{ContactManifold, details::contact_manifold_cuboid_cuboid};
use rd3_core::{
    assets::AssetRoot,
    racing::{DriveSession, DriverProfile, RaceConfig, RaceField, RacePhase, Racer, format_lap},
    sim::{SurfaceProbe, Vehicle, VehicleInput},
};

fn main() {
    let laps: u32 = std::env::args()
        .nth(1)
        .and_then(|s| s.parse().ok())
        .unwrap_or(2);
    let track_key = std::env::args()
        .nth(2)
        .unwrap_or_else(|| "don1/rai".to_string());
    let root = AssetRoot::from_env();
    let track = root.track(&track_key).expect("track");
    let data = root.car("45gt").expect("car");
    let dims = root.body_dims("45gt").ok().flatten();
    let wheel = root.wheel_geometry("45gt").ok().flatten();
    let axle_z = root.axle_z_positions("45gt").ok().flatten();

    let seats = [
        ("LEAD", 1.00_f32, 0.0_f32),
        ("FAST", 0.97, 0.5),
        ("MID", 0.95, -0.5),
        ("SLOW", 0.93, 0.3),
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
    println!(
        "track={track_key} length_m={length_m:.1} cars={}",
        racers.len()
    );

    let config = RaceConfig {
        laps,
        countdown_s: 3.0,
        grid_gap_m: 6.0,
        grid_lateral_m: 1.6,
        grid_columns: 2,
    };
    let mut field = RaceField::new(racers, config, length_m, None);
    let dt = 0.02_f32;
    let mut last_print = -10.0_f64;
    let mut finished = false;
    let mut resets = vec![0; field.racers.len()];
    let mut non_finite_frames = 0;
    let mut max_pair_overlap_m = 0.0_f32;
    let mut wall_contact_frames = 0;
    let mut max_wall_penetration_m = 0.0_f32;
    let mut wall_contacts = Vec::new();
    // 上限按“每圈 4 分钟 + 1 分钟”给足；正常 2 圈约 5 分钟。
    let max_seconds = (laps as f32 * 240.0 + 60.0) as usize;
    for frame in 0..max_seconds * 50 {
        let out = field.update(&track, dt, VehicleInput::default());
        for (i, racer) in field.racers.iter().enumerate() {
            let state = racer.state();
            if !state.position.is_finite()
                || !state.rotation.is_finite()
                || !state.velocity.is_finite()
                || !state.speed_mps.is_finite()
            {
                non_finite_frames += 1;
            }
            wall_contacts.clear();
            track.chassis_contacts(
                &racer.session.vehicle().chassis_box(0.0),
                &mut wall_contacts,
            );
            if wall_contacts.iter().any(|c| c.penetration > 0.0) {
                wall_contact_frames += 1;
                for contact in &wall_contacts {
                    max_wall_penetration_m = max_wall_penetration_m.max(contact.penetration);
                }
            }
            let count = racer.session.coverage().resets;
            if count != resets[i] {
                println!(
                    "RECOVER {} t={:.2} s={:.1} lat={:.2} v={:.1} target={:.1} offset={:.2} side={}",
                    racer.profile.name,
                    out.race_time_s,
                    racer.session.pilot().s,
                    racer.session.pilot().lateral_m,
                    state.speed_mps,
                    racer.session.pilot().target_speed_mps,
                    racer.session.pilot().target_offset_m,
                    racer.session.pilot().pass_side
                );
                resets[i] = count;
            }
            for other in field.racers.iter().skip(i + 1) {
                let a = racer.session.vehicle().chassis_box(0.0);
                let b = other.session.vehicle().chassis_box(0.0);
                let mut manifold = ContactManifold::<(), ()>::new();
                contact_manifold_cuboid_cuboid(
                    &a.pose.inv_mul(&b.pose),
                    &a.cuboid(),
                    &b.cuboid(),
                    0.0,
                    &mut manifold,
                );
                for point in &manifold.points {
                    max_pair_overlap_m = max_pair_overlap_m.max(-point.dist);
                }
            }
        }
        if out.race_time_s - last_print >= 5.0 {
            last_print = out.race_time_s;
            println!(
                "t={:6.1}s phase={:?} countdown={:.1}",
                out.race_time_s, out.phase, out.countdown_s
            );
            for s in &out.standings {
                println!(
                    "  #{} {:<5} laps={} gap={:7.1}m best={} last={} finished={}",
                    s.rank,
                    s.name,
                    s.laps,
                    s.gap_m,
                    s.best_lap_s
                        .map(format_lap)
                        .unwrap_or_else(|| "--:--.---".into()),
                    s.last_lap_s
                        .map(format_lap)
                        .unwrap_or_else(|| "--:--.---".into()),
                    s.finished
                );
            }
        }
        if out.phase == RacePhase::Finished {
            finished = true;
            println!(
                "FINISH t={:.1}s (sim_seconds={:.0})",
                out.race_time_s,
                frame as f32 * dt
            );
            for s in field.standings() {
                println!(
                    "  P{} {:<5} laps={} total={:.1}m best={} finished_at={:?}",
                    s.rank,
                    s.name,
                    s.laps,
                    s.total_m,
                    s.best_lap_s
                        .map(format_lap)
                        .unwrap_or_else(|| "--:--.---".into()),
                    s.finished_at_s.map(|t| format!("{t:.2}s"))
                );
            }
            for (i, r) in field.racers.iter().enumerate() {
                let c = r.session.coverage();
                println!(
                    "  car {} {}: resets={} tarmac={:.2}%",
                    i,
                    r.profile.name,
                    c.resets,
                    c.tarmac_percent()
                );
            }
            break;
        }
    }
    println!(
        "DIAGNOSTICS non_finite_frames={non_finite_frames} max_pair_penetration_m={max_pair_overlap_m:.4} wall_contact_frames={wall_contact_frames} max_wall_penetration_m={max_wall_penetration_m:.4}"
    );
    if !finished {
        println!("NOT FINISHED after {max_seconds}s");
        for s in field.standings() {
            println!(
                "  #{} {:<5} laps={} total={:.1}m best={}",
                s.rank,
                s.name,
                s.laps,
                s.total_m,
                s.best_lap_s
                    .map(format_lap)
                    .unwrap_or_else(|| "--:--.---".into())
            );
        }
    }
    assert!(finished, "race did not finish");
    assert_eq!(non_finite_frames, 0);
    assert!(
        max_pair_overlap_m < 0.05,
        "deep chassis overlap: {max_pair_overlap_m}"
    );
}
