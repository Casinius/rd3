//! Ackermann 转向几何：左右轮展开的对称性、均值保持与逆运算。
//!
//! 直接对 `CarParams::front_wheel_steer` / `steer_for_mean_angle` 做单元断言，
//! 不需要整车仿真。

use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::Vehicle;

fn params(car_id: &str) -> rd3_core::sim::CarParams {
    let car = CarData {
        car_id: car_id.into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                engine_idle_speed_rad_s: Some(100.0),
                engine_max_speed_rad_s: Some(700.0),
                drive_layout: Some("Rear".into()),
                front_spring_rate_n_per_mm: Some(60.0),
                rear_spring_rate_n_per_mm: Some(70.0),
                front_arb_stiffness: Some(2.0),
                rear_arb_stiffness: Some(2.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    rd3_core::support::vehicle(&car).params().clone()
}

fn mean_tan(fl: f32, fr: f32) -> f32 {
    0.5 * (fl.tan() + fr.tan())
}

#[test]
fn ackermann_keeps_mean_angle_and_bias_is_monotone() {
    let p = params("45gt");
    assert!(p.ackermann_factor > 0.0, "GT 车型应有非零 Ackermann 系数");
    for steer in [0.1f32, 0.3, 0.6, 0.9, 1.0] {
        let (fl, fr) = p.front_wheel_steer(steer);
        let mean = mean_tan(fl, fr).atan();
        let want = steer * p.max_steer_rad;
        assert!(
            (mean - want).abs() < 1e-4,
            "steer={steer}: tan 均值 {mean} 应等于 {want}"
        );
        // 右转（steer > 0）：FR 是内轮，转角更大。
        assert!(fr > fl, "右转时右前轮应为内轮，实际 FL={fl} FR={fr}");
    }
}

#[test]
fn ackermann_is_odd_in_steer() {
    let p = params("hc06");
    for steer in [0.05f32, 0.2, 0.55, 1.0] {
        let (fl_p, fr_p) = p.front_wheel_steer(steer);
        let (fl_n, fr_n) = p.front_wheel_steer(-steer);
        // 左转/右转为镜像：左转的 FL 对应右转的 FR（内/外互换），幅值相等、符号相反。
        assert!((fl_p + fr_n).abs() < 1e-6, "右转 FL 应等于左转 FR 的相反数");
        assert!((fr_p + fl_n).abs() < 1e-6, "右转 FR 应等于左转 FL 的相反数");
    }
}

#[test]
fn steer_for_mean_angle_inverts_front_wheel_steer() {
    let p = params("hs2k");
    for steer in [-1.0f32, -0.7, -0.3, 0.0, 0.4, 0.8, 1.0] {
        let (fl, fr) = p.front_wheel_steer(steer);
        let mean = mean_tan(fl, fr).atan();
        let back = p.steer_for_mean_angle(mean);
        assert!(
            (back - steer).abs() < 0.02,
            "反解 steer={steer} → mean={mean} → {back} 偏差过大"
        );
    }
}

#[test]
fn parallel_steering_is_recovered_when_ackermann_disabled() {
    let mut p = params("45gt");
    p.ackermann_factor = 0.0;
    for steer in [0.1f32, 0.5, 1.0] {
        let (fl, fr) = p.front_wheel_steer(steer);
        let want = steer * p.max_steer_rad;
        assert!((fl - want).abs() < 1e-6 && (fr - want).abs() < 1e-6);
    }
}
