//! 整车级离合器集成测试（B1–B4）：把 `Drivetrain` 里的真实离合器两质量模型
//! 接到 `Vehicle::step` 上后的行为验收。
//!
//! 覆盖：起步全油门滑磨→锁止、换挡切断与重新接合、刹停自动分离怠速、
//! 倒挡、红线软限转无 NaN、两次运行确定性、`set_clutch_spec` 覆盖容量。

use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::{ClutchSpec, FlatGround, Vehicle, VehicleInput};

const DT: f32 = 0.001;

fn test_car(gears: [Option<f32>; 4]) -> CarData {
    CarData {
        car_id: "45gt".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                engine_idle_speed_rad_s: Some(100.0),
                engine_max_speed_rad_s: Some(700.0),
                engine_torque_nm: Some(320.0),
                drive_layout: Some("Rear".into()),
                front_spring_rate_n_per_mm: Some(60.0),
                rear_spring_rate_n_per_mm: Some(70.0),
                front_arb_stiffness: Some(2.0),
                rear_arb_stiffness: Some(2.0),
                gear_ratio_inverse_slot_1: gears[0],
                gear_ratio_inverse_slot_2: gears[1],
                gear_ratio_inverse_slot_3: gears[2],
                gear_ratio_inverse_slot_4: gears[3],
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

fn multi_gear() -> CarData {
    test_car([Some(0.09), Some(0.13), Some(0.19), None])
}

fn single_gear() -> CarData {
    test_car([Some(0.09), None, None, None])
}

fn ground() -> FlatGround {
    FlatGround {
        height: 0.0,
        surface: 0,
    }
}

fn spawn(car: &CarData) -> Vehicle {
    let mut v = rd3_core::support::vehicle(car);
    let h = v.params().cg_height_m + 0.02;
    v.place(Vec3::new(0.0, h, 0.0), 0.0);
    for _ in 0..1000 {
        v.step(&ground(), &VehicleInput::default(), DT);
    }
    v
}

#[test]
fn full_throttle_launch_slips_then_locks() {
    let g = ground();
    let mut v = spawn(&multi_gear());
    let full = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    let idle = v.params().idle_rad_s;
    let redline = v.params().redline_rad_s;

    let mut saw_slip = false;
    let mut saw_lock = false;
    let mut locked_step = None;
    for k in 0..4000 {
        v.step(&g, &full, DT);
        let d = v.drivetrain_diagnostics();
        assert!(d.engine_omega_rad_s.is_finite());
        assert!(d.indicated_engine_torque_nm.is_finite());
        assert!(d.engine_torque_nm.is_finite());
        assert!(d.clutch_engagement.is_finite());
        assert!(d.clutch_engagement >= 0.0 && d.clutch_engagement <= 1.0);
        let st = v.state();
        assert!(st.rpm >= idle - 1e-3 && st.rpm <= redline + 1e-3);
        // 起步阶段必须是滑摩（未锁止、有速差、接合量未满），不是一上来就锁死。
        if k < 200 && !d.clutch_locked && d.clutch_slip_rad_s.abs() > 5.0 {
            saw_slip = true;
            assert!(
                d.clutch_engagement < 1.0,
                "滑摩起步时接合量不应一开始就满: {}",
                d.clutch_engagement
            );
        }
        if d.clutch_locked && locked_step.is_none() {
            locked_step = Some(k);
            saw_lock = true;
            // 锁止时发动机与传动输入轴同速、传递扭矩 = 指示净扭矩。
            assert!(d.clutch_slip_rad_s.abs() < 1e-6);
            assert!((d.engine_torque_nm - d.indicated_engine_torque_nm).abs() < 1e-4);
        }
    }
    assert!(saw_slip, "全油门起步应有明显的滑动摩擦阶段");
    assert!(saw_lock, "全油门起步后应锁止（离合器容量 1.6·peak）");
    assert!(
        locked_step.unwrap() > 20,
        "应在发动机升转之后才锁止，实测第 {:?} 步",
        locked_step
    );
    let st = v.state();
    assert!(st.speed_mps > 5.0, "4 s 后应明显加速: {}", st.speed_mps);
    assert!(st.position.is_finite());
}

#[test]
fn upshift_requires_opt_in_at_redline() {
    let mut v = spawn(&multi_gear());
    let full = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    let g = ground();
    for _ in 0..8000 {
        v.step(&g, &full, DT);
        assert_eq!(v.state().gear, 1);
    }
    assert!(v.state().rpm > v.params().redline_rad_s * 0.985);

    v.params_mut().auto_shift = true;
    for _ in 0..500 {
        v.step(&g, &full, DT);
    }
    assert_eq!(v.state().gear, 2);
}

#[test]
fn shift_cuts_engagement_and_reengages_in_new_gear() {
    let g = ground();
    let mut v = spawn(&multi_gear());
    let full = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    // 先加速到 1 档中段（让离合器已锁止或稳定接合）。
    for _ in 0..1200 {
        v.step(&g, &full, DT);
    }
    let before = v.drivetrain_diagnostics();
    let gear_before = v.state().gear;
    assert_eq!(gear_before, 1);
    let eng_before = before.clutch_engagement;

    // 手动升挡。
    let up = VehicleInput {
        throttle: 1.0,
        shift_up: true,
        ..Default::default()
    };
    v.step(&g, &up, DT);
    let d_up = v.drivetrain_diagnostics();
    assert_eq!(v.state().gear, 2, "升挡后档位应立即切换");
    assert!(d_up.shifting, "应进入换挡计时窗口");
    assert!(d_up.shift_remaining_s > 0.0);

    // 换挡窗口内离合器指令为 0：接合量下降到 0，传递扭矩切断。
    let mut min_eng = d_up.clutch_engagement;
    let mut min_abs_tx = d_up.engine_torque_nm.abs();
    let mut steps = 0;
    while v.drivetrain_diagnostics().shifting && steps < 500 {
        v.step(&g, &full, DT);
        let d = v.drivetrain_diagnostics();
        steps += 1;
        if !d.shifting {
            break; // 这一子步已结束换挡窗口，油门恢复
        }
        min_eng = min_eng.min(d.clutch_engagement);
        min_abs_tx = min_abs_tx.min(d.engine_torque_nm.abs());
        assert_eq!(d.actual_throttle, 0.0, "换挡窗口内油门应切断");
    }
    assert!(!v.drivetrain_diagnostics().shifting, "换挡窗口应结束");
    assert!(
        min_eng < eng_before - 0.2,
        "换挡时接合量应明显下降: before={eng_before} min={min_eng}"
    );
    assert!(
        min_abs_tx < 1e-3,
        "换挡窗口内离合器应完全分离（传递扭矩归零）: min_abs_tx={min_abs_tx}"
    );

    // 换挡结束后在新档重新接合（离合器接合量回升并传递扭矩），
    // 随着车速上升输入轴追上目标转速后应锁止。
    let mut reengaged = false;
    let mut relocked = false;
    for _ in 0..5000 {
        v.step(&g, &full, DT);
        let d = v.drivetrain_diagnostics();
        if v.state().gear == 2 && d.clutch_engagement > 0.2 && d.engine_torque_nm > 10.0 {
            reengaged = true;
        }
        if d.clutch_locked && v.state().gear == 2 {
            relocked = true;
            break;
        }
    }
    assert!(reengaged, "新档应重新接合并传递扭矩");
    assert!(relocked, "新档随着车速上升应重新锁止");
    assert!(v.state().speed_mps > 5.0);
}

#[test]
fn braking_to_stop_disengages_and_holds_idle() {
    let g = ground();
    let mut v = spawn(&multi_gear());
    let full = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    for _ in 0..1500 {
        v.step(&g, &full, DT);
    }
    let brake = VehicleInput {
        brake: 1.0,
        ..Default::default()
    };
    let mut guard = 0;
    while v.state().speed_mps > 0.05 && guard < 20000 {
        v.step(&g, &brake, DT);
        guard += 1;
    }
    // 停稳后松刹车静置 1 s。
    for _ in 0..1000 {
        v.step(&g, &VehicleInput::default(), DT);
    }
    let d = v.drivetrain_diagnostics();
    let st = v.state();
    let idle = v.params().idle_rad_s;
    assert!(
        d.clutch_engagement < 0.05,
        "刹停后应自动分离: {}",
        d.clutch_engagement
    );
    assert!(!d.clutch_locked);
    assert!(
        (d.engine_omega_rad_s - idle).abs() < 15.0,
        "分离后发动机应回怠速: {} vs {}",
        d.engine_omega_rad_s,
        idle
    );
    assert!((st.rpm - idle).abs() < 1.0);
    assert!(
        d.engine_torque_nm.abs() < 1.0,
        "分离后不应有驱动扭矩传给车轮"
    );
    assert!(st.speed_mps < 0.05, "应保持静止: {}", st.speed_mps);
}

#[test]
fn reverse_gear_engages_and_drives_backwards() {
    let g = ground();
    let mut v = spawn(&multi_gear());
    let z0 = v.state().position.z;
    let down = VehicleInput {
        shift_down: true,
        ..Default::default()
    };
    v.step(&g, &down, DT);
    assert_eq!(v.state().gear, -1, "静止时降挡应进入倒挡");
    let rev = VehicleInput {
        throttle: 0.5,
        ..Default::default()
    };
    let mut locked_any = false;
    let mut lock_step = None;
    for k in 0..4500 {
        v.step(&g, &rev, DT);
        let d = v.drivetrain_diagnostics();
        assert!(d.engine_omega_rad_s.is_finite() && d.engine_torque_nm.is_finite());
        assert!(d.clutch_slip_rad_s.is_finite());
        if d.clutch_locked && lock_step.is_none() {
            locked_any = true;
            lock_step = Some(k);
        }
    }
    let st = v.state();
    assert_eq!(st.gear, -1);
    assert!(
        st.forward_speed_mps < -0.2,
        "倒挡应产生负前进速度: {}",
        st.forward_speed_mps
    );
    assert!(st.position.z < z0 - 0.1, "应沿 -Z 移动");
    assert!(
        locked_any,
        "倒挡起步后离合器应能锁止（lock_step={lock_step:?}）"
    );
}

#[test]
fn redline_soft_limit_is_finite_and_bounded() {
    let g = ground();
    // 单档测试车：禁用自动升挡，全油门把发动机推到红线。
    let mut v = spawn(&single_gear());
    let redline = v.params().redline_rad_s;
    let full = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    let mut max_omega = 0.0f32;
    for _ in 0..8000 {
        v.step(&g, &full, DT);
        let d = v.drivetrain_diagnostics();
        let st = v.state();
        assert!(d.engine_omega_rad_s.is_finite(), "红线附近出现 NaN");
        assert!(d.indicated_engine_torque_nm.is_finite());
        assert!(d.engine_torque_nm.is_finite());
        assert!(st.position.is_finite() && st.velocity.is_finite());
        assert!(st.rpm <= redline + 1e-3);
        max_omega = max_omega.max(d.engine_omega_rad_s);
    }
    let d = v.drivetrain_diagnostics();
    // 软限转带 [redline-50, redline+50]：发动机不应无限超过 redline + band。
    assert!(
        max_omega < redline + 150.0,
        "红线软限转未压住发动机: max_omega={max_omega} redline={redline}"
    );
    // 进入软限转后正扭矩应被削掉（indicated ≤ 0 附近）。
    assert!(
        d.indicated_engine_torque_nm < 120.0,
        "红线附近正驱动扭矩应被削减: {}",
        d.indicated_engine_torque_nm
    );
    assert!(v.state().speed_mps > 3.0, "车仍应正常行驶");
}

#[test]
fn deterministic_replay_with_clutch_is_bitwise_identical() {
    let run = || {
        let g = ground();
        let mut v = spawn(&multi_gear());
        let mut out = Vec::with_capacity(2500);
        for i in 0..2500 {
            let input = VehicleInput {
                throttle: if i < 1200 {
                    1.0
                } else if i < 1800 {
                    0.3
                } else {
                    0.0
                },
                steer: (i as f32 * 0.001).sin() * 0.3,
                brake: if i > 2000 { 0.4 } else { 0.0 },
                ..Default::default()
            };
            v.step(&g, &input, DT);
            let d = v.drivetrain_diagnostics();
            let s = v.state();
            out.push([
                s.position.x,
                s.position.y,
                s.position.z,
                s.yaw_rate,
                s.rpm,
                s.gear as f32,
                d.engine_omega_rad_s,
                d.engine_torque_nm,
                d.clutch_engagement,
                d.clutch_slip_rad_s,
            ]);
        }
        out
    };
    let a = run();
    let b = run();
    assert_eq!(a, b, "带离合/差速器状态的两次运行必须逐位一致");
}

#[test]
fn set_clutch_spec_override_caps_transmitted_torque() {
    let g = ground();
    let mut v = spawn(&multi_gear());
    let mut spec = ClutchSpec::PRIOR;
    spec.capacity_torque_nm = 5.0; // 极小容量：满油门时无法锁止/传大扭矩
    v.set_clutch_spec(spec);
    let full = VehicleInput {
        throttle: 1.0,
        ..Default::default()
    };
    for _ in 0..800 {
        v.step(&g, &full, DT);
        let d = v.drivetrain_diagnostics();
        assert!(
            d.engine_torque_nm.abs() <= 5.0 * 1.05,
            "传递扭矩不应超过设定的离合器容量: {}",
            d.engine_torque_nm
        );
        assert!(!d.clutch_locked, "容量 5 N·m 不足以在满油门锁止");
    }
    // 容量受限 → 车几乎不能加速（只靠 5 N·m 怠速/摩擦拖不动 1200 kg）。
    assert!(
        v.state().speed_mps < 1.0,
        "容量受限时不应明显加速: {}",
        v.state().speed_mps
    );
}
