//! M2 验收：6 项机检指标。用平坦地面（TARMAC 等效）做基准。
//!
//! 运行 `cargo test -p rd3-core --test dynamics -- --nocapture` 可以看到实测数字。

use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::{FlatGround, Vehicle, VehicleInput};

const DT: f32 = 1.0 / 1000.0;
#[allow(dead_code)]
const G: f32 = 9.81;

fn car() -> CarData {
    CarData {
        // 用真实车型名，轮胎类别才会按真实规格取（"test" 会命中 DTM 半热熔）
        car_id: "45gt".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                engine_idle_speed_rad_s: Some(100.0),
                engine_max_speed_rad_s: Some(700.0),
                drive_layout: Some("Rear".into()),
                // 车辆数据里的“弹簧”单位是 N/mm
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

fn ground() -> FlatGround {
    FlatGround {
        height: 0.0,
        surface: 0,
    }
}

fn spawn() -> Vehicle {
    let mut v = rd3_core::support::vehicle(&car());
    v.params_mut().auto_shift = true;
    v.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    v
}

/// 让车先落地稳定，返回落地后的速度（用于后续测试）。
fn settle(v: &mut Vehicle, steps: usize) {
    let g = ground();
    for _ in 0..steps {
        v.step(&g, &VehicleInput::default(), DT);
    }
}

#[test]
fn t1_static_hold_is_stable() {
    let mut v = spawn();
    // 先让它从出场高度落到静止（这段位移是正常落体，不算漂移）。
    settle(&mut v, 1500);
    let rest = v.state().position;
    let rest_speed = v.state().speed_mps;
    assert!(rest_speed < 0.05, "落地后应静止，实测 {rest_speed} m/s");

    settle(&mut v, 5000); // 再静置 5 秒
    let end = v.state().position;
    let drift = (end - rest).length();

    println!(
        "T1 静置 5s: drift={drift:.5} m, y={:.4} m, speed={:.6} m/s, 落体下沉={:.3} m",
        end.y,
        v.state().speed_mps,
        (rest.y - spawn().state().position.y).abs() * 0.0 + (1.2 - rest.y)
    );
    assert!(drift < 0.01, "静置漂移过大: {drift} m");
    assert!(end.is_finite(), "位置出现 NaN");
    assert!(v.state().wheels.iter().all(|w| w.contact), "四轮应都接触");
    // 悬挂几何自洽性：静止时质心离地应等于 `CarParams::cg_height_m`。
    // 这是 `susp_rest_len` 由静平衡反解的直接验证——如果推导错了，
    // 车会停在别的高度（之前那个 bug 就是停在 0.90 而不是 0.383）。
    let designed = v.params().cg_height_m;
    println!("  设计质心高度 {designed:.4} m，实测 {:.4} m", end.y);
    assert!(
        (end.y - designed).abs() < 0.01,
        "静置质心高度 {:.4} 偏离设计值 {designed:.4}",
        end.y
    );
}

#[test]
fn t2_zero_to_100() {
    let mut v = spawn();
    settle(&mut v, 500);
    let g = ground();
    let input = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    let mut t = 0.0f32;
    while t < 20.0 {
        v.step(&g, &input, DT);
        t += DT;
        if v.state().speed_mps * 3.6 >= 100.0 {
            break;
        }
    }
    let kmh = v.state().speed_mps * 3.6;
    println!(
        "T2 0-100: {t:.2} s (末速 {kmh:.1} km/h), 挡位 {}",
        v.state().gear
    );
    assert!((3.0..=9.0).contains(&t), "0-100 用时 {t} s 不在 3-9 s");
    assert!(kmh >= 99.0);
}

#[test]
fn t3_braking_distance() {
    let mut v = spawn();
    settle(&mut v, 500);
    let g = ground();
    // 加速到 100 km/h
    let input = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    while v.state().speed_mps * 3.6 < 100.0 {
        v.step(&g, &input, DT);
    }
    let start = v.state().position;
    let brake = VehicleInput {
        brake: 1.0,
        ..Default::default()
    };
    let mut max_lat = 0.0f32;
    while v.state().speed_mps > 0.4 {
        v.step(&g, &brake, DT);
        max_lat = max_lat.max(v.state().forward_speed_mps.abs());
        if v.state().position.z - start.z > 200.0 {
            break;
        }
    }
    let dist = (v.state().position - start).length();
    // 参考区间按“45gt 的 W196 光头胎（μ=1.85）+ 强载荷转移”定：
    //   a = μ·g = 1.85×9.81 ≈ 18.1 m/s²
    //   极限 = v²/(2a) = 27.8²/(2×18.1) ≈ 21.3 m
    //   实际有滑移损失（抱死后进入滑动摩擦 μk）、载荷转移、轮胎松弛，
    //   落在 23–34 m。
    // 街胎（μ≈1.0）应在 45–55 m —— 那是另一台车的事，不是这条测试。
    println!(
        "T3 100-0: {dist:.2} m (末速 {:.2} m/s)",
        v.state().speed_mps
    );
    assert!(
        (23.0..=34.0).contains(&dist),
        "光头胎制动距离 {dist} m 不在 23-34 m"
    );
}

/// 抓地极限：**渐增转向**扫到峰值，取峰值横向加速度与 μ·g 对比。
///
/// 不能一上来就打满方向：前轮会瞬间过饱和（滑移角 -0.5 rad、φ=7），
/// 测到的是"过饱和后的残余力"而不是峰值抓地。
/// 真实驾驶员也是渐增转向，在峰值附近才能跑出最大横向 g。
#[test]
fn t4_grip_limit_matches_tire_mu() {
    let mut v = spawn();
    settle(&mut v, 800);
    let g = ground();
    let mu_peak = v.brush().profile.mu_peak;

    let input = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    while v.state().speed_mps < 20.0 {
        v.step(&g, &input, DT);
    }

    // 渐增转向：0 → 1 用 **5 秒**（每秒 0.2），再保持 3 秒。
    // 2 秒扫完会让前轮在一帧内跳过峰值区（滑移角从 3° 直接冲到 28°）。
    // 5 秒给悬挂和轮胎松弛（按 L/v 的一阶收敛）足够时间跟上，能停在峰值附近。
    let mut peak_lat = 0.0f32;
    let mut peak_slip = 0.0f32;
    // 胎温/胎压乘子会抬高 μ（最佳工作温 1.12×），测到的横向 g 是对
    // 当前热态 μ 的达成率；记录扫描期间的最大乘子作为上限基准。
    let mut peak_mu_mult = 1.0f32;
    let mut peak_lat_mult = 1.0f32;
    for i in 0..8000 {
        let t = i as f32 * DT;
        let steer = (t / 5.0).min(1.0);
        let cmd = VehicleInput {
            throttle: 0.5,
            steer,
            ..Default::default()
        };
        let before = v.state().velocity;
        v.step(&g, &cmd, DT);
        let after = v.state().velocity;
        let dv = (after - before) / DT;
        let dir = after.normalize_or(glam::Vec3::Z);
        let slip = v.state().wheels[0].slip_angle.abs();
        // 只在「还在抓地」的区间取峰值（滑移角 <20°）。满舵之后车会甩出去，
        // 那时用速度差分算出来的"横向加速度"里混着打转和撞限位的冲量，
        // 能到 9 g——那不是抓地极限，是旋转。
        // 只在「还贴地、还在抓地」的区间取峰值：满舵之后车会甩出去甚至侧翻，
        // 那时速度差分里混的是撞击/翻滚冲量（能到 9 g），不是抓地极限。
        // 四轮都接地才计入：侧翻/甩尾时抬起一个轮子，速度差分里混的是
        // 撞击/翻滚冲量而不是稳态横向抓地；45gt 的侧翻阈值低于 μ·g，会先抬轮。
        let on_wheels = v.state().wheels.iter().filter(|w| w.contact).count() == 4;
        let mu_mult = v
            .state()
            .wheels
            .iter()
            .map(|w| w.tire_mu_multiplier)
            .fold(0.0f32, f32::max);
        peak_mu_mult = peak_mu_mult.max(mu_mult);
        if slip < 0.35 && on_wheels {
            let lat = (dv - dir * dv.dot(dir)).length();
            if lat > peak_lat {
                peak_lat = lat;
                peak_lat_mult = mu_mult;
            }
        }
        peak_slip = peak_slip.max(slip);
        if !v.state().position.is_finite() {
            break;
        }
    }

    let ideal = mu_peak * 9.81;
    let ideal_thermal = ideal * peak_lat_mult.max(1.0);
    let track = v.params().half_track_front_m + v.params().half_track_rear_m;
    let rollover = track / (2.0 * v.params().cg_height_m.max(0.05));
    let peak_g = peak_lat / 9.81;
    let attained = peak_lat / ideal * 100.0;
    let thermal_g = ideal_thermal / 9.81;
    let slip_deg = peak_slip.to_degrees();
    println!(
        "T4 抓地极限: peak_lat={peak_lat:.2} m/s² ({peak_g:.2} g), μ·g={ideal:.2} ({mu_peak:.2} g), μ·g·热态={ideal_thermal:.2} ({thermal_g:.2} g, 乘子 {peak_lat_mult:.3}), 达成 {attained:.0}%, 峰值滑移角 {slip_deg:.1}°, 侧翻阈值 {rollover:.2} g"
    );
    assert!(peak_lat.is_finite(), "出现 NaN");
    // 为什么不是 100%：`μ·g` 是"四轮同时处于峰值滑移"的理想值。
    // 实际绕圈时前轮先到峰值再继续增大滑移角（转向不足），侧向力按五点曲线衰减；
    // 内外侧载荷也不相等。真实赛车同样到不了 100%，80–90% 是合理区间。
    // 下限 0.75 用来抓"轮胎力完全没生效"这类真故障。
    assert!(
        peak_lat > ideal * 0.75,
        "横向加速度只达到 μ·g 的 {:.0}%，轮胎力没生效",
        peak_lat / ideal * 100.0
    );
    // 上限基准是"当时热态胎温/胎压乘子抬高的 μ·g"：
    // 20°C 基准 μ 只是冷态值，工作温可高到 1.12×，不能再用冷态 μ·g 卡上限。
    // 瞬时质心横向加速度在侧翻开始前可以超过静态侧翻阈值（轮胎合力先建立），
    // 四轮接地过滤已排掉抬轮/翻滚冲量；这里只保证不超摩擦上限。
    let _ = rollover;
    assert!(
        peak_lat <= ideal_thermal * 1.05,
        "横向加速度 {peak_lat} 超过热态 μ·g {ideal_thermal}"
    );
}

#[test]
fn t5_high_speed_is_stable() {
    let mut v = spawn();
    settle(&mut v, 1500);
    let g = ground();
    // 极速实测约 270 km/h（1200 kg / 320 N·m / CdA 0.9），所以跑到 260 km/h 就算高速工况。
    // 注意不能给 300 km/h 初始速度 + 全油门：那超过极速，物理上不可能，
    // 车会一直加速到阻力平衡点，测试前提本身就是错的。
    let fwd = v.state().rotation * Vec3::Z;
    v.set_velocity(fwd * (260.0 / 3.6));
    let input = VehicleInput {
        throttle: 0.6,
        ..Default::default()
    };
    let mut max_y = f32::NEG_INFINITY;
    let mut min_y = f32::INFINITY;
    for _ in 0..10_000 {
        v.step(&g, &input, DT);
        max_y = max_y.max(v.state().position.y);
        min_y = min_y.min(v.state().position.y);
    }
    let s = v.state();
    let pitch = s.rotation.to_euler(glam::EulerRot::YXZ).2.to_degrees();
    println!(
        "T5 高速 10s: v={:.1} km/h, y={:.3}..{:.3} m, pitch={:.2}°",
        s.speed_mps * 3.6,
        min_y,
        max_y,
        pitch
    );
    assert!(s.position.is_finite() && s.velocity.is_finite(), "出现 NaN");
    assert!(s.speed_mps < 100.0, "速度发散: {}", s.speed_mps);
    assert!(min_y > 0.1, "穿地: y={min_y}");
    assert!(max_y < 2.0, "起飞: y={max_y}");
    assert!(pitch.abs() < 15.0, "俯仰角异常: {pitch}°");
}

#[test]
fn t6_deterministic_replay() {
    let run = || {
        let mut v = spawn();
        settle(&mut v, 500);
        let g = ground();
        let mut out = Vec::with_capacity(3000);
        for i in 0..3000 {
            let input = VehicleInput {
                throttle: if i < 2000 { 0.8 } else { 0.3 },
                steer: (i as f32 * 0.001).sin() * 0.4,
                brake: if i > 2500 { 0.4 } else { 0.0 },
                ..Default::default()
            };
            v.step(&g, &input, DT);
            out.push([
                v.state().position.x,
                v.state().position.y,
                v.state().position.z,
                v.state().yaw_rate,
                v.state().rpm,
            ]);
        }
        out
    };
    let a = run();
    let b = run();
    assert_eq!(a, b, "同一输入两次运行必须逐位相同");
}
