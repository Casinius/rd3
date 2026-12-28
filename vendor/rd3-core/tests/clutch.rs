//! 离合器纯组件测试（不接 Vehicle）：锁止刚性、滑摩方向/容量上限、
//! 执行器速率、怠速调节、限转因子、起步/换挡/刹停/倒挡指令、确定性与重置。

use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::clutch::{DEFAULT_ENGINE_INERTIA_KG_M2, REDLINE_SOFT_BAND_RAD_S};
use rd3_core::sim::{
    CarParams, Clutch, ClutchInput, ClutchSpec, ClutchState, engagement_command,
    engine_brake_torque, idle_governor_torque, redline_torque_factor,
};

fn spec() -> ClutchSpec {
    ClutchSpec::PRIOR
}

fn inp(engine_omega: f32, gearbox_omega: f32, torque: f32, cmd: f32, dt: f32) -> ClutchInput {
    ClutchInput {
        dt,
        engine_omega_rad_s: engine_omega,
        gearbox_omega_rad_s: gearbox_omega,
        engine_torque_nm: torque,
        engagement_command: cmd,
    }
}

fn car_with(engine_torque_nm: Option<f32>, idle: f32, redline: f32) -> CarParams {
    let car = CarData {
        car_id: "test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                engine_torque_nm,
                engine_idle_speed_rad_s: Some(idle),
                engine_max_speed_rad_s: Some(redline),
                drive_layout: Some("Rear".into()),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    rd3_core::support::params_from_car(&car)
}

#[test]
fn from_car_derives_capacity_and_idle_gain_from_existing_fields() {
    let params = car_with(Some(400.0), 120.0, 800.0);
    assert_eq!(params.peak_torque_nm, 400.0);
    let s = ClutchSpec::from_car(&params);
    assert_eq!(s.capacity_torque_nm, 400.0 * 1.6);
    assert_eq!(s.idle_gain_nm_per_rad_s, 400.0 / 120.0);
    assert_eq!(s.engine_inertia_kg_m2, DEFAULT_ENGINE_INERTIA_KG_M2);
    assert_eq!(s.kinetic_friction_ratio, 0.85);
    assert_eq!(s.slip_inertia_scale, 1.0);

    // 无引擎数据的兜底车（320 N·m / 100 rad/s）：与 PRIOR 同量级。
    let fallback = ClutchSpec::from_car(&car_with(None, 100.0, 700.0));
    assert_eq!(
        fallback.capacity_torque_nm,
        ClutchSpec::PRIOR.capacity_torque_nm
    );
    assert_eq!(
        fallback.idle_gain_nm_per_rad_s,
        ClutchSpec::PRIOR.idle_gain_nm_per_rad_s
    );
}

#[test]
fn locked_clutch_is_rigid_and_passes_all_engine_torque() {
    let s = spec();
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;
    // 速差在锁止带内（0.2 ≤ 0.5）且容量 512 ≥ |T_e| → 锁止。
    let out = c.step(inp(120.2, 120.0, 100.0, 1.0, 0.001));
    assert!(out.locked);
    assert_eq!(out.transmitted_torque_nm, 100.0);
    assert_eq!(out.engine_omega_rad_s, 120.0, "发动机被变速器输入轴钳住");
    assert_eq!(out.slip_omega_rad_s, 0.0);
    assert!(c.state.locked);
    assert_eq!(c.state.transmitted_torque_nm, 100.0);

    // 负扭矩（车轮反拖发动机）也能锁止：T_c = T_e < 0。
    let out = c.step(inp(119.8, 120.0, -40.0, 1.0, 0.001));
    assert!(out.locked);
    assert_eq!(out.transmitted_torque_nm, -40.0);
    assert_eq!(out.engine_omega_rad_s, 120.0);
}

#[test]
fn slipping_clutch_transmits_bounded_torque_in_slip_direction() {
    let s = spec();
    let cap = s.capacity_torque_nm * s.kinetic_friction_ratio;
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;

    // 正滑摩：发动机更快 → 正扭矩（发动机驱动变速器），上限 = 容量·动摩擦比。
    let out = c.step(inp(250.0, 100.0, 100.0, 1.0, 0.001));
    assert!(!out.locked);
    assert!(out.transmitted_torque_nm > 0.0);
    assert!(out.transmitted_torque_nm <= cap + 1e-3);
    assert!(
        (out.transmitted_torque_nm - cap).abs() < 1e-2,
        "大速差下到满动摩擦"
    );
    // 发动机被离合器反作用减速：(100 − 435.2)/0.08·0.001 ≈ −4.19 rad/s
    assert!(out.engine_omega_rad_s < 250.0);

    // 负滑摩：变速器更快（反拖）→ 负扭矩，容量上限相同。
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;
    let out = c.step(inp(100.0, 250.0, 100.0, 1.0, 0.001));
    assert!(!out.locked);
    assert!(out.transmitted_torque_nm < 0.0);
    assert!(out.transmitted_torque_nm.abs() <= cap + 1e-3);
    assert!(out.engine_omega_rad_s > 100.0, "反拖使发动机加速");

    // 负扭矩 + 正滑摩：发动机驱动扭矩为负（发动机制动），T_c 仍由速差定方向。
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;
    let out = c.step(inp(250.0, 100.0, -50.0, 1.0, 0.001));
    assert!(out.transmitted_torque_nm > 0.0);
    assert!(out.engine_omega_rad_s < 250.0);
}

#[test]
fn capacity_scales_with_engagement_and_governs_lock() {
    let s = spec();
    // 容量低（engagement=0.05 → 25.6 N·m）时，即使速差在带内也不能锁止 200 N·m。
    let mut c = Clutch::new(s);
    c.state.engagement = 0.05;
    let out = c.step(inp(100.2, 100.0, 200.0, 0.05, 0.001));
    assert!(!out.locked);
    assert!(out.transmitted_torque_nm.abs() <= 25.6 * s.kinetic_friction_ratio + 1e-3);
    assert!(
        out.engine_omega_rad_s > 100.2,
        "剩余 200 N·m 扭矩加速发动机"
    );

    // 完全分离（engagement=0）：不传扭矩、不锁止、发动机空转加速。
    let mut c = Clutch::new(s);
    let out = c.step(inp(100.0, 0.0, 200.0, 0.0, 0.001));
    assert_eq!(out.engagement, 0.0);
    assert_eq!(out.transmitted_torque_nm, 0.0);
    assert!(!out.locked);
    assert!((out.engine_omega_rad_s - (100.0 + 200.0 / 0.08 * 0.001)).abs() < 1e-3);
}

#[test]
fn small_slip_torque_is_smooth_and_bounded() {
    let s = spec();
    let cap = s.capacity_torque_nm * s.kinetic_friction_ratio;
    // 速差 0.25（在锁止带 0.5 内）但容量不足（|T_e|=600 > capacity）→ 走滑摩：
    // shape = 0.25/1.5，扭矩连续、不跳到满值。若直接判满值会在锁止带边界产生跳变。
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;
    let out = c.step(inp(100.25, 100.0, 600.0, 1.0, 0.001));
    assert!(!out.locked);
    let expected = cap * (0.25 / s.slip_smoothing_rad_s);
    assert!(
        (out.transmitted_torque_nm - expected).abs() < 1e-2,
        "{} vs {}",
        out.transmitted_torque_nm,
        expected
    );
    // 速差 3 rad/s（> smoothing）且发动机扭矩足够（沿滑摩方向 300 N·m）
    // 时不会在单步内跌入/穿越 gearbox 转速，输出满动摩擦。
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;
    let out = c.step(inp(103.0, 100.0, 300.0, 1.0, 0.001));
    assert!((out.transmitted_torque_nm - cap).abs() < 1e-2);
    assert!(out.transmitted_torque_nm.abs() <= cap + 1e-3);
    // 防穿越钳位：发动机扭矩为 0 且速差 3 rad/s 时，若给满动摩擦会单步跌落 5.4 rad/s
    // 直接穿过 gearbox 转速（振荡），因此扭矩被钳在 I·slip/dt = 240，发动机落到同步点。
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;
    let out = c.step(inp(103.0, 100.0, 0.0, 1.0, 0.001));
    assert!(!out.locked);
    assert!((out.transmitted_torque_nm - 0.08 * 3.0 / 0.001).abs() < 1e-2);
    assert!(
        (out.engine_omega_rad_s - 100.0).abs() < 1e-4,
        "钳位后落到 gearbox 转速"
    );
    // 下一子步（速差 0、容量足够）走刚性锁止，不再抖动。
    let next = c.step(inp(out.engine_omega_rad_s, 100.0, 0.0, 1.0, 0.001));
    assert!(next.locked);
    assert!(next.transmitted_torque_nm.is_finite());
}

#[test]
fn actuator_engagement_and_release_rates_are_respected() {
    let s = spec();
    let mut c = Clutch::new(s);
    // 接合速率 6/s：dt=0.01 → +0.06
    let out = c.step(inp(100.0, 0.0, 0.0, 1.0, 0.01));
    assert!((out.engagement - 0.06).abs() < 1e-6);
    // 分离速率 20/s：dt=0.01 → −0.2，夹回 0
    let out = c.step(inp(100.0, 0.0, 0.0, 0.0, 0.01));
    assert_eq!(out.engagement, 0.0);
    // 到达指令后不越过。
    c.state.engagement = 0.99;
    let out = c.step(inp(100.0, 0.0, 0.0, 1.0, 0.01));
    assert_eq!(out.engagement, 1.0);
    c.state.engagement = 0.02;
    let out = c.step(inp(100.0, 0.0, 0.0, 0.0, 0.01));
    assert_eq!(out.engagement, 0.0);
    // dt = 0：执行器不动。
    c.state.engagement = 0.5;
    let out = c.step(inp(100.0, 0.0, 0.0, 1.0, 0.0));
    assert_eq!(out.engagement, 0.5);
}

#[test]
fn dt_zero_does_not_integrate_engine_omega() {
    let s = spec();
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;
    let out = c.step(inp(200.0, 100.0, 300.0, 1.0, 0.0));
    assert_eq!(out.engine_omega_rad_s, 200.0);
    assert!(out.transmitted_torque_nm.is_finite());
    // dt = 0 的负/零 dt 也不产生 NaN（负 dt 按 0 处理）。
    let out = c.step(inp(200.0, 100.0, 300.0, 1.0, -0.001));
    assert_eq!(out.engine_omega_rad_s, 200.0);
    assert!(out.engine_omega_rad_s.is_finite());
}

#[test]
fn idle_governor_torque_behavior() {
    let s = spec();
    assert_eq!(idle_governor_torque(100.0, 100.0, 0.0, &s), 0.0);
    assert_eq!(idle_governor_torque(120.0, 100.0, 0.0, &s), 0.0);
    assert_eq!(idle_governor_torque(80.0, 100.0, 0.2, &s), 0.0);
    let low = idle_governor_torque(80.0, 100.0, 0.0, &s);
    let near = idle_governor_torque(99.0, 100.0, 0.0, &s);
    assert!((low - 20.0 * s.idle_gain_nm_per_rad_s).abs() < 1e-5);
    assert!(near > 0.0 && near < low);
    // 静止怠速自洽：怠速下垂 1 rad/s 的补偿 > 同转速发动机制动力。
    let brake = engine_brake_torque(320.0, 1.0, 100.0, 700.0, 0.0, &s);
    assert!(near > brake, "{near} vs {brake}");
}

#[test]
fn redline_torque_factor_soft_limit() {
    let redline = 700.0;
    let band = REDLINE_SOFT_BAND_RAD_S;
    assert_eq!(redline_torque_factor(0.0, redline, band), 1.0);
    assert_eq!(redline_torque_factor(redline - band, redline, band), 1.0);
    assert_eq!(redline_torque_factor(redline + band, redline, band), 0.0);
    assert_eq!(redline_torque_factor(2000.0, redline, band), 0.0);
    assert!((redline_torque_factor(redline, redline, band) - 0.5).abs() < 1e-5);
    // 单调下降且有界、无 NaN。
    let mut prev = 1.0;
    for i in 0..=200 {
        let omega = redline - band + 2.0 * band * (i as f32 / 200.0);
        let f = redline_torque_factor(omega, redline, band);
        assert!(f.is_finite());
        assert!((0.0..=1.0).contains(&f));
        assert!(f <= prev + 1e-6);
        prev = f;
    }
    // 极窄带宽也安全（不除 0）。
    let f = redline_torque_factor(redline, redline, 0.0);
    assert!(f.is_finite() && (0.0..=1.0).contains(&f));
}

#[test]
fn engine_brake_torque_uses_rpm_and_throttle() {
    let s = spec();
    assert_eq!(engine_brake_torque(320.0, 1.0, 0.0, 700.0, 0.0, &s), 0.0);
    assert_eq!(engine_brake_torque(320.0, 1.0, 400.0, 700.0, 1.0, &s), 0.0);
    let a = engine_brake_torque(320.0, 1.0, 200.0, 700.0, 0.0, &s);
    let b = engine_brake_torque(320.0, 1.0, 400.0, 700.0, 0.0, &s);
    let c = engine_brake_torque(320.0, 1.0, 700.0, 700.0, 0.0, &s);
    assert!(a > 0.0 && a < b && b < c);
    assert!((c - 320.0 * 0.06).abs() < 1e-4);
    // 油门 0.5 减半。
    assert!((engine_brake_torque(320.0, 1.0, 700.0, 700.0, 0.5, &s) - c * 0.5).abs() < 1e-3);
    // torque shape 线性缩放。
    assert!((engine_brake_torque(320.0, 0.5, 700.0, 700.0, 0.0, &s) - c * 0.5).abs() < 1e-3);
}

#[test]
fn engagement_command_all_regimes() {
    let s = spec();
    let (idle, redline) = (100.0, 700.0);

    // 换挡 → 分离。
    assert_eq!(
        engagement_command(1.0, true, 2, 30.0, 500.0, 400.0, idle, redline, &s),
        0.0
    );
    // 空档 → 分离。
    assert_eq!(
        engagement_command(1.0, false, 0, 30.0, 500.0, 400.0, idle, redline, &s),
        0.0
    );
    // 静止无油门 → 分离，防蠕动/熄火。
    assert_eq!(
        engagement_command(0.0, false, 1, 0.0, idle, 0.0, idle, redline, &s),
        0.0
    );
    assert_eq!(
        engagement_command(0.01, false, 1, 0.0, idle, 0.0, idle, redline, &s),
        0.0
    );
    // 静止轻油门 → 怠速先分离让发动机升入目标转速带（rf = 0.45·throttle）。
    assert_eq!(
        engagement_command(0.5, false, 1, 0.0, idle, 0.0, idle, redline, &s),
        0.0
    );
    // 到目标转速带后部分接合，且油门越大接合越多（不超过 1）。
    let eq = |t: f32| idle + 0.45 * t * (redline - idle);
    let l1 = engagement_command(0.1, false, 1, 0.0, eq(0.1), 0.0, idle, redline, &s);
    let l2 = engagement_command(0.5, false, 1, 0.0, eq(0.5), 0.0, idle, redline, &s);
    let l3 = engagement_command(1.0, false, 1, 0.0, eq(1.0), 0.0, idle, redline, &s);
    assert!(0.0 < l1 && l1 < l2 && l2 < l3 && l3 < 1.0);
    // 起步但输入轴已停转（gearbox ~0）：到目标转速带后也按起步处理。
    let stalled = engagement_command(0.3, false, 2, 8.0, eq(0.3), 10.0, idle, redline, &s);
    assert!(stalled > 0.0 && stalled < 1.0);
    // 行驶中踩油门 → 满接合。
    assert_eq!(
        engagement_command(0.5, false, 3, 20.0, 400.0, 350.0, idle, redline, &s),
        1.0
    );
    // 行驶中松油门 → 保持接合（发动机制动）。
    assert_eq!(
        engagement_command(0.0, false, 3, 20.0, 400.0, 350.0, idle, redline, &s),
        1.0
    );
    // 刹停过程：低速 + 输入轴已停转 + 发动机近怠速 → 自动分离。
    assert_eq!(
        engagement_command(0.0, false, 2, 0.2, idle * 1.05, 30.0, idle, redline, &s),
        0.0
    );
    // 倒挡：倒车时 forward_speed 为负，仍能起步与行驶接合。
    let rev_launch = engagement_command(0.5, false, -1, 0.0, eq(0.5), 0.0, idle, redline, &s);
    assert!(rev_launch > 0.0 && rev_launch < 1.0);
    assert_eq!(
        engagement_command(0.5, false, -1, -8.0, 300.0, 280.0, idle, redline, &s),
        1.0
    );
    assert_eq!(
        engagement_command(0.0, false, -1, -8.0, 300.0, 280.0, idle, redline, &s),
        1.0
    );
    // 倒挡刹停（车速接近 0、输入轴停转）→ 分离。
    assert_eq!(
        engagement_command(0.0, false, -1, -0.1, idle * 1.05, 20.0, idle, redline, &s),
        0.0
    );
}

#[test]
fn reset_and_deterministic_replay() {
    let s = spec();
    let mut a = Clutch::new(s);
    let mut b = Clutch::new(s);
    let make_input = |i: usize| -> ClutchInput {
        // 纯确定性输入序列：加速、锁止、滑摩、分离都覆盖到。
        let t = i as f32 * 0.001;
        let throttle = if (i / 150) % 2 == 0 { 0.7 } else { 0.0 };
        let cmd = if i % 400 < 300 { 1.0 } else { 0.0 };
        ClutchInput {
            dt: 0.001,
            engine_omega_rad_s: 100.0 + 250.0 * (0.003 * t).sin() + 0.5 * t,
            gearbox_omega_rad_s: 80.0 + 200.0 * (0.002 * t).cos(),
            engine_torque_nm: 300.0 * throttle,
            engagement_command: cmd,
        }
    };
    let mut history = Vec::with_capacity(1200);
    for i in 0..1200 {
        let input = make_input(i);
        let oa = a.step(input);
        let ob = b.step(input);
        assert_eq!(oa, ob, "两实例同输入应逐位一致（第 {i} 步）");
        assert!(oa.engine_omega_rad_s.is_finite());
        assert!(oa.transmitted_torque_nm.is_finite());
        history.push(oa);
    }
    // reset 回到默认状态。
    a.reset();
    assert_eq!(a.state, ClutchState::default());
    assert_eq!(a.state, Clutch::new(s).state);
    // 重置后重跑相同序列，逐位一致。
    for (i, expected) in history.iter().enumerate() {
        let oa = a.step(make_input(i));
        assert_eq!(oa, *expected, "重置后重放第 {i} 步不一致");
    }
}

#[test]
fn lock_and_release_across_structural_sequence() {
    // 结构性回放：先锁止，再分离（执行器下降），再滑摩，确认状态转换干净。
    let s = spec();
    let mut c = Clutch::new(s);
    c.state.engagement = 1.0;
    let idle = 100.0;
    let redline = 700.0;

    // 行驶中（lock 指令），速差带内 → 锁止。
    let cmd = engagement_command(0.4, false, 3, 20.0, 300.0, 300.0, idle, redline, &s);
    let out = c.step(inp(300.0, 300.0, 150.0, cmd, 0.001));
    assert_eq!(cmd, 1.0);
    assert!(out.locked);
    assert_eq!(out.transmitted_torque_nm, 150.0);

    // 换挡 → 分离指令；执行器以 release_rate 下降，但容量仍够（engagement 很高）
    // 且速差为 0 → 仍可锁止（静摩擦容量足够），注意 transmitted 仍为发动机扭矩。
    let cmd = engagement_command(0.4, true, 4, 20.0, 300.0, 300.0, idle, redline, &s);
    assert_eq!(cmd, 0.0);
    let out = c.step(inp(300.0, 300.0, 150.0, cmd, 0.001));
    assert!(out.engagement < 1.0);
    assert!(out.locked, "容量仍 ≥ |T_e| 时静摩擦可维持");

    // 持续分离到容量不足，同时速差拉开 → 进入滑摩。
    let mut stepped = 0;
    while c.state.engagement > 0.05 && stepped < 1000 {
        let out = c.step(inp(300.0, 250.0, 150.0, 0.0, 0.001));
        stepped += 1;
        if !out.locked {
            assert!(out.transmitted_torque_nm >= 0.0);
            assert!(
                out.transmitted_torque_nm
                    <= s.capacity_torque_nm * out.engagement * s.kinetic_friction_ratio + 1e-3
            );
            break;
        }
    }
    assert!(stepped < 1000, "分离过程应收敛");
    assert!(!c.state.locked);
}
