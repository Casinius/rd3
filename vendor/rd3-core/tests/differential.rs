//! 差速器与传动耦合的整车级验收：开式差速器让低附着轮空转，
//! 扭矩仍左右相等；TC 关闭/开启的差异；四驱中央差速器的扭矩路径。

use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::geom::Hit;
use rd3_core::sim::{Differential, DiscPatch, SurfaceProbe, SurfaceProps, Vehicle, VehicleInput};

const DT: f32 = 0.001;

fn car(car_id: &str, layout: &str) -> CarData {
    CarData {
        car_id: car_id.into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                engine_idle_speed_rad_s: Some(100.0),
                engine_max_speed_rad_s: Some(700.0),
                drive_layout: Some(layout.into()),
                front_spring_rate_n_per_mm: Some(60.0),
                rear_spring_rate_n_per_mm: Some(70.0),
                front_arb_stiffness: Some(2.0),
                rear_arb_stiffness: Some(2.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

/// 世界左半边（x<0）正常柏油，右半边（x>0）低附着。右侧两根轮子
/// （FR、RR）踩在低附着面上；后驱车只有右后轮是驱动轮。
struct SplitSurface;

impl SurfaceProbe for SplitSurface {
    fn wheel_contact(&self, patch: &mut DiscPatch, _scratch: &mut Vec<u32>) {
        let (lo, hi) = patch.bounds();
        let x = 0.5 * (lo.x + hi.x);
        let surface = if x > 0.0 { 1 } else { 0 };
        patch.ground(0.0, surface);
    }
    fn ray(&self, origin: Vec3, dir: Vec3, _max_dist: f32) -> Option<Hit> {
        if dir.y >= -1e-6 {
            return None;
        }
        let t = origin.y / -dir.y;
        if t < 0.0 {
            return None;
        }
        let point = origin + dir * t;
        Some(Hit {
            t,
            point,
            normal: Vec3::Y,
            tri: 0,
            surface: if point.x > 0.0 { 1 } else { 0 },
        })
    }
    fn surface(&self, index: u8) -> SurfaceProps {
        if index == 1 {
            SurfaceProps {
                grip: 0.12,
                friction_multiple: 0.6,
                ..Default::default()
            }
        } else {
            SurfaceProps::default()
        }
    }
}

fn spawn(car_id: &str, layout: &str) -> Vehicle {
    let mut v = rd3_core::support::vehicle(&car(car_id, layout));
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    v
}

fn settle(v: &mut Vehicle, steps: usize) {
    for _ in 0..steps {
        v.step(&SplitSurface, &VehicleInput::default(), DT);
    }
}

#[test]
fn open_differential_spins_low_grip_wheel_with_equal_torque() {
    let mut v = spawn("45gt", "Rear");
    // 45gt 属于 GT 类，先验是 LSD；这里要检验的是开放式差速器本身。
    v.params_mut().axle_differential = Differential::Open;
    v.set_traction_control(false);
    settle(&mut v, 1500);
    let throttle = VehicleInput {
        throttle: 0.35,
        ..Default::default()
    };
    let mut max_tq_diff = 0.0f32;
    for _ in 0..1000 {
        v.step(&SplitSurface, &throttle, DT);
        let tq = v.drivetrain_diagnostics().wheel_torque_nm;
        max_tq_diff = max_tq_diff.max((tq[2] - tq[3]).abs());
    }
    assert!(
        max_tq_diff < 1.0,
        "开式差速器扭矩应始终左右相等: {max_tq_diff}"
    );
    let d = v.drivetrain_diagnostics();
    let st = v.state();
    // 开式差速器：左右后轮扭矩恒等（正扭矩驱动），前轮不驱动。
    assert!(
        d.wheel_torque_nm[2] > 50.0,
        "右后应仍有驱动力矩 {:?}",
        d.wheel_torque_nm
    );
    assert!(
        (d.wheel_torque_nm[2] - d.wheel_torque_nm[3]).abs() < 1.0,
        "开式差速器左右扭矩必须相等: {:?}",
        d.wheel_torque_nm
    );
    assert_eq!((d.wheel_torque_nm[0], d.wheel_torque_nm[1]), (0.0, 0.0));
    // 低附着轮（右后 = 3）明显空转：自转角速度与滑移率都远高于左后。
    assert!(
        st.wheels[3].spin_vel > st.wheels[2].spin_vel * 1.5 + 5.0,
        "右后应空转: spin={:?}",
        st.wheels.map(|w| w.spin_vel)
    );
    assert!(
        st.wheels[3].slip_ratio > st.wheels[2].slip_ratio + 0.1,
        "右后滑移率应更高: {:?}",
        st.wheels.map(|w| w.slip_ratio)
    );
    // 差速器壳转速 = 左右后轮平均，发动机转速随之升高。
    let reduction = 1.0 / v.params().gear_ratios[(st.gear.max(1) - 1) as usize];
    let mean_omega = (st.wheels[2].spin_vel + st.wheels[3].spin_vel) * 0.5;
    assert!(
        st.rpm
            > (mean_omega * reduction).clamp(v.params().idle_rad_s, v.params().redline_rad_s) * 0.5,
        "rpm 应跟随机壳转速: rpm={} mean*r={}",
        st.rpm,
        mean_omega * reduction
    );
    assert!(mean_omega > st.speed_mps / v.params().wheel_radius_avg() + 5.0);
}

#[test]
fn traction_control_suppresses_open_differential_wheelspin() {
    let run = |tc: bool| -> (f32, f32, f32, bool) {
        let mut v = spawn("45gt", "Rear");
        v.params_mut().axle_differential = Differential::Open;
        v.set_traction_control(tc);
        settle(&mut v, 1500);
        let throttle = VehicleInput {
            throttle: 0.35,
            ..Default::default()
        };
        let mut peak_slip = 0.0f32;
        let mut tc_min = 1.0f32;
        let mut torque_limited = false;
        for _ in 0..1000 {
            v.step(&SplitSurface, &throttle, DT);
            let st = v.state();
            peak_slip = peak_slip.max(st.wheels[3].slip_ratio.abs());
            let d = v.drivetrain_diagnostics();
            tc_min = tc_min.min(d.tc_applied);
            torque_limited |= d.torque_limited;
        }
        let st = v.state();
        (peak_slip, st.wheels[3].spin_vel, tc_min, torque_limited)
    };
    let off = run(false);
    let on = run(true);
    assert!(off.0 > 1.0, "TC 关闭时低附着轮应明显滑转: {}", off.0);
    assert!(
        on.0 < off.0 * 0.5 && on.1 < off.1 * 0.5,
        "TC 开启后滑移与空转应明显减小: off={off:?} on={on:?}"
    );
    // 修 surface_scale 后前馈限扭已按低附着侧 96% 附着把发动机扭矩充分压低，
    // 轮子在峰值滑移阈值内就能传动（peak_slip ~0.01 << slip_target），
    // 滑移率反馈可能不触发；只要前馈限扭（torque_limited）或反馈收油
    // 任一实际介入即可。旧断言 tc_min<0.99 是旧模型前馈未乘 surface_scale
    // 时的标定。
    assert!(
        on.2 < 0.99 || on.3,
        "TC 应实际介入: tc_min={}, torque_limited={}",
        on.2,
        on.3
    );
}

#[test]
fn awd_center_differential_sends_equal_torque_to_all_four_wheels() {
    let mut v = spawn("doff", "Four");
    v.params_mut().axle_differential = Differential::Open;
    v.params_mut().center_differential = Some(Differential::Open);
    v.set_traction_control(false);
    settle(&mut v, 1500);
    let throttle = VehicleInput {
        throttle: 0.35,
        ..Default::default()
    };
    for _ in 0..600 {
        v.step(&SplitSurface, &throttle, DT);
    }
    let d = v.drivetrain_diagnostics();
    let st = v.state();
    let tq = d.wheel_torque_nm;
    assert!(tq[0] > 10.0, "四驱应有驱动扭矩: {tq:?}");
    for i in 1..4 {
        assert!(
            (tq[i] - tq[0]).abs() < 1.0,
            "开放式中央+轮间差速器应四轮等扭矩: {tq:?}"
        );
    }
    // 右前（FR=1）、右后（RR=3）在低附着面：两轮都应空转得更快。
    assert!(
        st.wheels[1].spin_vel > st.wheels[0].spin_vel + 2.0,
        "右前低附着轮应空转: {:?}",
        st.wheels.map(|w| w.spin_vel)
    );
    assert!(
        st.wheels[3].spin_vel > st.wheels[2].spin_vel + 2.0,
        "右后低附着轮应空转: {:?}",
        st.wheels.map(|w| w.spin_vel)
    );
}

/// LSD 在低附着侧打滑时把扭矩移向高附着侧：低附着轮滑转明显小于开放式，
/// 车辆加速也更快；同时两边扭矩之和仍等于开式的总驱动扭矩。
#[test]
fn lsd_limits_low_grip_wheelspin() {
    let run = |diff: Differential| -> (f32, f32, f32, f32) {
        let mut v = spawn("hs2k", "Rear");
        v.params_mut().axle_differential = diff;
        v.set_traction_control(false);
        settle(&mut v, 1500);
        let throttle = VehicleInput {
            throttle: 0.35,
            ..Default::default()
        };
        let mut peak_slip = 0.0f32;
        let mut peak_spin = 0.0f32;
        // 扭矩守恒检查：任意子步的左右扭矩之和都应等于开式分配下的总扭矩（2×输入/2）。
        let mut tq_err = 0.0f32;
        for _ in 0..1000 {
            v.step(&SplitSurface, &throttle, DT);
            let st = v.state();
            peak_slip = peak_slip.max(st.wheels[3].slip_ratio.abs());
            peak_spin = peak_spin.max(st.wheels[3].spin_vel);
            let dt = v.drivetrain_diagnostics();
            let tq = dt.wheel_torque_nm;
            let sum = tq[2] + tq[3];
            // 开式总扭矩 = 输入扭矩 = engine_torque·reduction·eff
            let reduction = 1.0 / v.params().gear_ratios[(st.gear.max(1) - 1) as usize];
            let expected = dt.engine_torque_nm * reduction * 0.9;
            tq_err = tq_err.max((sum - expected).abs());
        }
        let st = v.state();
        let _ = v.drivetrain_diagnostics();
        (peak_slip, peak_spin, st.speed_mps, tq_err)
    };
    let open = run(Differential::Open);
    let lsd = run(Differential::LimitedSlip {
        lock_ratio: 0.4,
        preload_nm: 25.0,
    });
    println!("open={open:?} lsd={lsd:?}");
    assert!(
        lsd.0 < open.0 * 0.25,
        "LSD 应显著抑制低附着轮滑转: open={open:?} lsd={lsd:?}"
    );
    assert!(
        lsd.1 < open.1 * 0.5,
        "LSD 应显著抑制低附着轮空转: open={open:?} lsd={lsd:?}"
    );
    assert!(
        lsd.2 > open.2 + 0.1,
        "LSD 把扭矩移向高附着轮，车应跑得更快: open={open:?} lsd={lsd:?}"
    );
    assert!(lsd.3 < 1.0, "LSD 两侧扭矩之和应仍等于输入扭矩: lsd={lsd:?}");
}
