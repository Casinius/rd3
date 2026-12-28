//! 侧倾中心模型验收：几何载荷转移 + 弹性载荷转移的拆分。
//!
//! 物理约定：右转（steer>0）时轮胎对车的侧向力指向车身右侧（+X），
//! 外侧左轮（x<0）增加垂直载荷、内侧右轮减少；几何份额 `Fy*h_rc/t`
//! 不进入车身侧倾，弹性份额 `Fy*(h_cg-h_rc)/t` 由弹簧/防倾杆承担。
use glam::Vec3;
use rd3_core::{
    assets::{CarData, Mech, MechFile},
    sim::{FlatGround, Vehicle, VehicleInput},
};

const DT: f32 = 1.0 / 1000.0;
const GROUND: FlatGround = FlatGround {
    height: 0.0,
    surface: 0,
};

fn test_car(mass_kg: f32) -> CarData {
    CarData {
        car_id: "test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(mass_kg),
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
    }
}

/// 构造等轮距的测试车（前/后 half_track 都设为 0.8 m），并覆盖侧倾中心高度。
fn spawn_with_roll_center(mass_kg: f32, h_rc: f32) -> Vehicle {
    let mut v = rd3_core::support::vehicle(&test_car(mass_kg));
    {
        let p = v.params_mut();
        p.half_track_front_m = 0.8;
        p.half_track_rear_m = 0.8;
        p.roll_center_front = h_rc;
        p.roll_center_rear = h_rc;
        for (i, pos) in p.wheel_positions.iter_mut().enumerate() {
            pos.x = if i % 2 == 0 { -0.8 } else { 0.8 };
        }
        for axle in p.axles.iter_mut() {
            axle.linkage.half_track = 0.8;
        }
    }
    let cg = v.params().cg_height_m;
    v.place(Vec3::Y * cg, 0.0);
    for _ in 0..1500 {
        v.step(&GROUND, &VehicleInput::default(), DT);
    }
    v
}

struct TurnSample {
    lat_accel: f32,
    front_transfer: f32,
    rear_transfer: f32,
    roll_rad: f32,
}

/// 定速右转：P 油门维持目标车速，固定方向盘角；在最后 1000 步取平均。
fn steady_right_turn(v: &mut Vehicle, target_speed: f32, steer: f32) -> TurnSample {
    // 先给到目标速度，轮速同步，避免大滑移瞬态。
    let mut s = *v.state();
    s.velocity = Vec3::Z * target_speed;
    for i in 0..4 {
        let ri = v.params().wheel_radius(i);
        s.wheels[i].spin_vel = target_speed / ri;
    }
    *v.state_mut() = s;

    // 先跑 4500 步（4.5 s）进入稳态。
    for _ in 0..4500 {
        let speed = v.state().speed_mps;
        let throttle = ((target_speed - speed) * 0.8).clamp(0.0, 1.0);
        let input = VehicleInput {
            throttle,
            steer,
            ..Default::default()
        };
        v.step(&GROUND, &input, DT);
    }

    let mut lat_sum = 0.0f32;
    let mut front_sum = 0.0f32;
    let mut rear_sum = 0.0f32;
    let mut roll_sum = 0.0f32;
    const N: usize = 1000;
    for _ in 0..N {
        let speed = v.state().speed_mps;
        let throttle = ((target_speed - speed) * 0.8).clamp(0.0, 1.0);
        let input = VehicleInput {
            throttle,
            steer,
            ..Default::default()
        };
        let before = v.state().velocity;
        v.step(&GROUND, &input, DT);
        let after = v.state().velocity;
        let dv = (after - before) / DT;
        let right = v.state().rotation * Vec3::X;
        lat_sum += dv.dot(right);
        let w = v.state().wheels;
        front_sum += 0.5 * (w[0].load_n - w[1].load_n);
        rear_sum += 0.5 * (w[2].load_n - w[3].load_n);
        roll_sum += (right.y).clamp(-1.0, 1.0).asin();
    }
    let inv = 1.0 / N as f32;
    TurnSample {
        lat_accel: lat_sum * inv,
        front_transfer: front_sum * inv,
        rear_transfer: rear_sum * inv,
        roll_rad: roll_sum * inv,
    }
}

/// ① 稳态绕圈时前后轴总垂直载荷转移之和 ∝ m·a_y·h_cg / track，
/// 且与侧倾中心高度无关。
#[test]
fn total_lateral_load_transfer_matches_theory_and_is_independent_of_roll_center() {
    for h_rc in [0.0f32, 0.15] {
        let mut v = spawn_with_roll_center(1200.0, h_rc);
        let mass = v.params().mass_kg;
        let cg = v.params().cg_height_m;
        let track = 2.0 * v.params().half_track_front_m;
        let sample = steady_right_turn(&mut v, 18.0, 0.08);
        let total = sample.front_transfer + sample.rear_transfer;
        let theory = mass * sample.lat_accel * cg / track;
        println!(
            "h_rc={h_rc}: a_y={:.3} m/s² totalΔ={:.1} N theory={:.1} N (front={:.1} rear={:.1}) roll={:.4} rad",
            sample.lat_accel,
            total,
            theory,
            sample.front_transfer,
            sample.rear_transfer,
            sample.roll_rad
        );
        assert!(
            total.abs() > 100.0,
            "h_rc={h_rc} 没有产生可测的载荷转移: {total}"
        );
        assert!(
            (total - theory).abs() / theory.abs() < 0.15,
            "h_rc={h_rc}: 总载荷转移 {total:.1} N 偏离 m·a_y·h_cg/track={theory:.1} N"
        );
    }

    // 两个 h_rc 的载荷转移比例（相对于理论值）应接近 1，且彼此一致。
    let ratio_for = |h_rc: f32| {
        let mut v = spawn_with_roll_center(1200.0, h_rc);
        let mass = v.params().mass_kg;
        let cg = v.params().cg_height_m;
        let track = 2.0 * v.params().half_track_front_m;
        let s = steady_right_turn(&mut v, 18.0, 0.08);
        (s.front_transfer + s.rear_transfer) / (mass * s.lat_accel * cg / track)
    };
    let r0 = ratio_for(0.0);
    let r1 = ratio_for(0.15);
    assert!(
        (r0 - r1).abs() < 0.08,
        "总载荷转移不应随 h_rc 改变: ratio(h=0)={r0:.3}, ratio(h=0.15)={r1:.3}"
    );
}

/// ② h_rc > 0 时车身侧倾角明显小于 h_rc = 0（弹性侧倾 ∝ h_cg - h_rc）。
#[test]
fn roll_center_reduces_body_roll_angle() {
    let mut v0 = spawn_with_roll_center(1200.0, 0.0);
    let s0 = steady_right_turn(&mut v0, 18.0, 0.08);
    let mut v1 = spawn_with_roll_center(1200.0, 0.15);
    let s1 = steady_right_turn(&mut v1, 18.0, 0.08);
    println!(
        "roll angle: h_rc=0 → {:.4} rad, h_rc=0.15 → {:.4} rad (a_y {:.3}/{:.3})",
        s0.roll_rad, s1.roll_rad, s0.lat_accel, s1.lat_accel
    );
    assert!(
        s0.roll_rad.abs() > 0.002,
        "h_rc=0 时应观察到车身侧倾，实际 {}",
        s0.roll_rad
    );
    assert!(
        s1.roll_rad.abs() < s0.roll_rad.abs() * 0.9,
        "h_rc=0.15 的侧倾角 {:.4} 应明显小于 h_rc=0 的 {:.4}",
        s1.roll_rad,
        s0.roll_rad
    );
}

/// ③ 直线/静态轮载不变：侧倾中心在无侧向力时不产生任何左右载荷转移，
/// 静态载荷与 h_rc=0 时一致。
#[test]
fn straight_static_wheel_loads_are_unchanged_by_roll_center() {
    let v0 = spawn_with_roll_center(1200.0, 0.0);
    let v1 = spawn_with_roll_center(1200.0, 0.15);
    for i in 0..4 {
        let l0 = v0.state().wheels[i].load_n;
        let l1 = v1.state().wheels[i].load_n;
        assert!(
            (l0 - l1).abs() < l0.max(1.0) * 0.005,
            "静态轮载 {i} 随 h_rc 改变: {l0:.1} vs {l1:.1}"
        );
    }
    // 同轴左右静态载荷应相等（±2 N）。
    let w = v1.state().wheels;
    assert!(
        (w[0].load_n - w[1].load_n).abs() < 2.0 && (w[2].load_n - w[3].load_n).abs() < 2.0,
        "静态左右载荷不相等: FL={:.1} FR={:.1} RL={:.1} RR={:.1}",
        w[0].load_n,
        w[1].load_n,
        w[2].load_n,
        w[3].load_n
    );
    let total: f32 = w.iter().map(|x| x.load_n).sum();
    let weight = v1.params().mass_kg * 9.81;
    assert!(
        (total / weight - 1.0).abs() < 0.01,
        "静态总轮载 {total:.1} 应≈自重 {weight:.1}"
    );

    // 直线匀速（无转向、P 油门稳速）：左右轮载仍应基本相等，总轮载≈自重。
    let mut v = spawn_with_roll_center(1200.0, 0.15);
    let mut s = *v.state();
    s.velocity = Vec3::Z * 12.0;
    for i in 0..4 {
        let ri = v.params().wheel_radius(i);
        s.wheels[i].spin_vel = 12.0 / ri;
    }
    *v.state_mut() = s;
    for _ in 0..1000 {
        let speed = v.state().speed_mps;
        let throttle = ((12.0 - speed) * 0.8).clamp(0.0, 1.0);
        v.step(
            &GROUND,
            &VehicleInput {
                throttle,
                ..Default::default()
            },
            DT,
        );
    }
    let w = v.state().wheels;
    assert!(
        (w[0].load_n - w[1].load_n).abs() < 5.0 && (w[2].load_n - w[3].load_n).abs() < 5.0,
        "直线匀速左右轮载差过大: FL={:.1} FR={:.1} RL={:.1} RR={:.1}",
        w[0].load_n,
        w[1].load_n,
        w[2].load_n,
        w[3].load_n
    );
    let total: f32 = w.iter().map(|x| x.load_n).sum();
    assert!(
        (total / weight - 1.0).abs() < 0.02,
        "直线匀速总轮载 {total:.1} 应≈自重 {weight:.1}"
    );
}

/// ④ Heavy（mass>1800 kg, 侧倾中心 0.35/0.37）在转向时不数值发散。
#[test]
fn heavy_high_roll_center_remains_finite() {
    let mut v = spawn_with_roll_center(2000.0, 0.35);
    // 后轴用 Heavy 先验 rc+0.02。
    v.params_mut().roll_center_rear = 0.37;
    let mut s = *v.state();
    s.velocity = Vec3::Z * 15.0;
    for i in 0..4 {
        let ri = v.params().wheel_radius(i);
        s.wheels[i].spin_vel = 15.0 / ri;
    }
    *v.state_mut() = s;
    for _ in 0..4000 {
        let speed = v.state().speed_mps;
        let throttle = ((15.0 - speed) * 0.6).clamp(0.0, 1.0);
        v.step(
            &GROUND,
            &VehicleInput {
                throttle,
                steer: 0.06,
                ..Default::default()
            },
            DT,
        );
        let st = v.state();
        assert!(
            st.position.is_finite()
                && st.velocity.is_finite()
                && st.angular_velocity.is_finite()
                && st.rotation.is_finite(),
            "Heavy 状态发散"
        );
        assert!(
            st.wheels
                .iter()
                .all(|w| w.load_n.is_finite() && w.load_n >= 0.0),
            "Heavy 轮载异常: {:?}",
            st.wheels.map(|w| w.load_n)
        );
    }
    let total: f32 = v.state().wheels.iter().map(|w| w.load_n).sum();
    assert!(
        total.is_finite() && total > 0.2 * 2000.0 * 9.81 && total < 4.0 * 2000.0 * 9.81,
        "Heavy 总轮载异常: {total}"
    );
}

/// ⑤ 解析器派生的 Hardpoint 车：侧倾中心来自几何运动学，step 保持有限。
#[test]
fn resolver_derived_hardpoint_uses_geometric_roll_center() {
    use rd3_core::assets::{CarData, Mech, MechFile};
    let car = CarData {
        car_id: "unit_hardpoint".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let mut v = rd3_core::support::vehicle(&car);
    {
        let p = v.params();
        for a in 0..2 {
            let rc = p.axles[a].kinematics.roll_center_height();
            assert!(rc.is_finite() && rc.abs() <= 3.0);
            assert_eq!(p.roll_center(a * 2), rc);
            assert_eq!(p.roll_center(a * 2 + 1), rc);
        }
    }
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    let mut s = *v.state();
    s.velocity = Vec3::Z * 15.0;
    for i in 0..4 {
        let r = v.params().wheel_radius(i);
        s.wheels[i].spin_vel = 15.0 / r;
    }
    *v.state_mut() = s;
    for _ in 0..1000 {
        let speed = v.state().speed_mps;
        let throttle = ((15.0 - speed) * 0.6).clamp(0.0, 1.0);
        v.step(
            &GROUND,
            &VehicleInput {
                throttle,
                steer: 0.05,
                ..Default::default()
            },
            DT,
        );
        let st = v.state();
        assert!(
            st.position.is_finite()
                && st.velocity.is_finite()
                && st.angular_velocity.is_finite()
                && st.rotation.is_finite()
                && st
                    .wheels
                    .iter()
                    .all(|w| w.load_n.is_finite() && w.load_n >= 0.0)
        );
    }
}
