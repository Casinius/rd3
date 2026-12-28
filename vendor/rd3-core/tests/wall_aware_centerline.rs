//! 回归：wall-aware 中心线必须绕过 don1 桥墩/下层死路。
//!
//! 旧中心线在 s≈356 会正撞 CONCRETE 墙：OBB 碰撞开启后车停在 356 m，
//! 无碰撞时只是穿墙。加入 TARMAC 贴墙三角形过滤后，45gt 应在 30 s 内
//! 明显越过这个位置且不触发重置。

use rd3_core::{
    assets::AssetRoot,
    racing::{DriveMode, DriveSession},
    sim::Vehicle,
};

#[test]
fn wall_aware_centerline_passes_the_old_bridge_pin() {
    let root = AssetRoot::from_env();
    let Ok(track) = root.track("don1/rai") else {
        return; // 没有资产的环境跳过（与现存资产测试一致）
    };
    let car = root.car("45gt").expect("45gt");
    let wheel = root.wheel_geometry("45gt").ok().flatten();
    let dims = root.body_dims("45gt").ok().flatten();
    let axle_z = root.axle_z_positions("45gt").ok().flatten();
    let mut vehicle = rd3_core::support::vehicle_with_wheel_and_body(
        &car,
        wheel,
        dims.map(|d| d.0),
        axle_z,
        dims,
    );
    // 自动驾驶循迹测试与 TC 默认值无关：显式开启 TC，保持原先的动力学工况。
    vehicle.set_traction_control(true);
    let mut session = DriveSession::start(vehicle, &track).expect("wall-aware centerline");

    for _ in 0..(30 * 50) {
        session.update(&track, 0.02, DriveMode::Autopilot);
    }

    assert!(
        session.progress_m() > 500.0,
        "30 s 后应越过旧桥墩（s≈356），实际 s={}",
        session.progress_m()
    );
    assert_eq!(
        session.coverage().resets,
        0,
        "wall-aware 中心线不应需要重置"
    );
    assert!(
        session.coverage().tarmac_percent() > 95.0,
        "应基本全程在 TARMAC 上，实际 {:.2}%",
        session.coverage().tarmac_percent()
    );
}
