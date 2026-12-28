//! 固定满舵实验：量实际转弯半径，与 `轴距 / tan(最大转角)` 的理论值对比。
//!
//! `cargo run -j 2 -q -p rd3-core --example steer_probe -- don1/rai`
//!
//! 目的：判断"满舵却压不住中心线"是
//!   1) 转向符号反了（yaw 方向与 steer 符号不符），
//!   2) 还是轮胎侧偏导致实际路径半径远大于几何半径（转向权限不足）。
use glam::Vec3;
use rd3_core::{
    assets::AssetRoot,
    racing::find_track_start,
    sim::{SUBSTEP_HZ, Vehicle, VehicleInput},
};

fn main() {
    let track_key = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "don1/rai".to_string());
    let root = AssetRoot::from_env();
    let track = root.track(&track_key).expect("track");
    let (start, yaw) = find_track_start(&track).expect("start");
    let car = root.car("45gt").expect("car");
    let dims = root.body_dims("45gt").ok().flatten();
    let base = rd3_core::support::vehicle_with_wheel_and_body(
        &car,
        root.wheel_geometry("45gt").ok().flatten(),
        dims.map(|d| d.0),
        root.axle_z_positions("45gt").ok().flatten(),
        dims,
    );
    let p = base.params();
    let theory_r = p.wheelbase_m / p.max_steer_rad.tan();
    println!(
        "轴距 {:.3} m，最大转角 {:.4} rad ({:.1}°)，几何转弯半径 {:.2} m",
        p.wheelbase_m,
        p.max_steer_rad,
        p.max_steer_rad.to_degrees(),
        theory_r
    );
    let dt = 1.0 / SUBSTEP_HZ as f32;

    for steer in [0.0_f32, 1.0, -1.0] {
        let mut v = {
            let car = root.car("45gt").unwrap();
            let dims = root.body_dims("45gt").ok().flatten();
            rd3_core::support::vehicle_with_wheel_and_body(
                &car,
                root.wheel_geometry("45gt").ok().flatten(),
                dims.map(|d| d.0),
                root.axle_z_positions("45gt").ok().flatten(),
                dims,
            )
        };
        v.place(start + Vec3::Y * 0.8, yaw);

        // 先用 60 km/h 的恒速跑 1.5 s 稳定（用油门/刹车把速度拉过去）
        let mut s_head = 0.0_f32;
        let mut prev = v.state().position;
        for _ in 0..(1.5 / dt) as usize {
            let sp = v.state().speed_mps;
            let input = VehicleInput {
                throttle: if sp < 16.7 { 1.0 } else { 0.0 },
                brake: if sp > 16.9 { 0.3 } else { 0.0 },
                steer: 0.0,
                ..Default::default()
            };
            v.step(&track, &input, dt);
        }
        // 然后固定满舵 3 s，累计弧长与航向变化
        let mut dist = 0.0_f32;
        let mut dtheta = 0.0_f32;
        prev = v.state().position;
        let mut prev_yaw = heading(v.state().rotation * Vec3::Z);
        let mut max_sp = 0.0_f32;
        for _ in 0..(3.0 / dt) as usize {
            let input = VehicleInput {
                throttle: 0.35,
                brake: 0.0,
                steer,
                ..Default::default()
            };
            v.step(&track, &input, dt);
            let pos = v.state().position;
            dist += (pos - prev).length();
            prev = pos;
            let yaw_now = heading(v.state().rotation * Vec3::Z);
            dtheta += wrap(yaw_now - prev_yaw);
            prev_yaw = yaw_now;
            max_sp = max_sp.max(v.state().speed_mps);
        }
        let _ = &mut s_head;
        let mean_speed = dist / 3.0;
        let radius = if dtheta.abs() > 1e-3 {
            dist / dtheta.abs()
        } else {
            f32::INFINITY
        };
        println!(
            "steer={:+.0}: 平均 {:.1} km/h(峰值 {:.1})，弧长 {:.1} m，航向变化 {:+.1}°，\
             实测半径 {:.2} m（理论 {:.2} m，比值 {:.2}）",
            steer,
            mean_speed * 3.6,
            max_sp * 3.6,
            dist,
            dtheta.to_degrees(),
            radius,
            theory_r,
            radius / theory_r
        );
    }
}

fn heading(f: Vec3) -> f32 {
    f.x.atan2(f.z)
}

fn wrap(mut a: f32) -> f32 {
    while a > std::f32::consts::PI {
        a -= std::f32::consts::TAU;
    }
    while a < -std::f32::consts::PI {
        a += std::f32::consts::TAU;
    }
    a
}
