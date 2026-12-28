//! 分布式 2D 接触印迹瞬态（Footprint slice）验收测试。
//!
//! 覆盖：稳态与解析 brush oracle 一致（fz/camber/组合滑移）、方向反转滞回、
//! 气动拖距衰减/反向、高速解析回退边界、600/1000 Hz 低速稳定性、隐式轮速。

use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::{
    BrushTire, FOOTPRINT_NX, FlatGround, FootprintInput, FootprintSliceState, SUBSTEP_HZ,
    TireInput, Vehicle, VehicleInput,
};
use rd3_core::tire_profile::build_profile;

const FZ: f32 = 3500.0;
const V_LONG: f32 = 10.0; // 2a/v ~ 26 ms >> 4 步，分布式分支完全激活

fn tire() -> BrushTire {
    BrushTire::new(build_profile("45gt", None), FZ)
}

fn fp_input(v_long: f32, v_lat: f32, ws: f32, fz: f32, camber: f32) -> FootprintInput {
    FootprintInput {
        v_long,
        v_lat,
        v_lat_grad: 0.0,
        wheel_surface_speed: ws,
        fz_total: fz,
        fz_slice: fz,
        surface_mu_scale: 1.0,
        camber_rad: camber,
    }
}

fn settle(
    t: &BrushTire,
    st: &mut FootprintSliceState,
    inp: FootprintInput,
    dt: f32,
    steps: usize,
) -> rd3_core::sim::TireForce {
    let mut last = Default::default();
    for _ in 0..steps {
        last = t.step_footprint_slice(st, inp, dt);
    }
    last
}

#[test]
fn footprint_steady_matches_analytic_oracle_across_load_camber_combined() {
    let t = tire();
    let dt = 1.0 / SUBSTEP_HZ;
    let cases = [
        (0.02f32, 0.0f32),
        (0.05, 0.0),
        (0.1, 0.0),
        (-0.05, 0.0),
        (0.0, 0.05),
        (0.0, 0.1),
        (0.0, -0.1),
        (0.05, 0.1),
        (-0.05, 0.08),
        (0.1, -0.1),
        (0.02, 0.02),
    ];
    for fz in [1500.0f32, FZ, 7000.0] {
        for camber in [-0.05f32, 0.0, 0.05] {
            for &(sx, sy) in cases.iter() {
                let ws = V_LONG * (1.0 + sx);
                let v_lat = -sy * V_LONG;
                let inp = fp_input(V_LONG, v_lat, ws, fz, camber);
                let mut st = FootprintSliceState::default();
                let got = settle(&t, &mut st, inp, dt, 800);
                let want = t.force_from_normalized_slip(sx, sy, fz, 1.0, camber);
                let tol_x = want.fx.abs().max(1.0) * 0.05;
                let tol_y = want.fy.abs().max(1.0) * 0.05;
                assert!(
                    (got.fx - want.fx).abs() <= tol_x,
                    "fz={fz} cam={camber} sx={sx} sy={sy}: fx {} vs oracle {}",
                    got.fx,
                    want.fx
                );
                assert!(
                    (got.fy - want.fy).abs() <= tol_y,
                    "fz={fz} cam={camber} sx={sx} sy={sy}: fy {} vs oracle {}",
                    got.fy,
                    want.fy
                );
                assert!(got.fx.is_finite() && got.fy.is_finite() && got.mz.is_finite());
                let mu = t.mu_for_load(fz);
                // 侧向上限最多 1.2×（lat_mu_scale × camber gain 的代码上限）。
                let r = (got.fx / (mu * fz)).hypot(got.fy / (mu * fz * 1.2));
                assert!(r <= 1.02, "fz={fz} cam={camber} sx={sx} sy={sy}: r={r}");
            }
        }
    }
}

#[test]
fn footprint_material_convection_follows_longitudinal_reference_speed() {
    let t = tire();
    let dt = 1e-4;
    let fz = 7000.0;
    let mut before = FootprintSliceState::default();
    for i in 0..FOOTPRINT_NX {
        // 小幅度线性侧向挠度（无侧滑速度源项），只用来追踪材料对流。
        before.u_lat[i] = 2e-5 * (i as f32 + 1.0);
    }

    // 原地空转：v_long=0、轮面速度 ws=10。归一化滑移与对流都以
    // |v_long| 为参考，v_long=0 时无印迹对流（只靠纵向源项）；
    // 侧向挠度分布不应被 ws 单独搬运。
    let mut spinning = before;
    let spin = fp_input(0.0, 0.0, 10.0, fz, 0.0);
    let _ = t.step_footprint_slice(&mut spinning, spin, dt);
    for i in 0..FOOTPRINT_NX {
        assert!(
            (spinning.u_lat[i] - before.u_lat[i]).abs() < 5e-8,
            "原地空转不应按 |ωR| 对流侧向材料: i={i} before={} after={}",
            before.u_lat[i],
            spinning.u_lat[i]
        );
    }

    // v_long=10、ws=0 锁死轮：参考速度为 |v_long|，印迹以该速度对流；
    // 前缘（y 小）应被新鲜材料替换，u_lat 减小（旧分布向下游移动）。
    let mut locked = before;
    let lock = fp_input(V_LONG, 0.0, 0.0, fz, 0.0);
    let _ = t.step_footprint_slice(&mut locked, lock, dt);
    assert!(
        locked.u_lat[0] < before.u_lat[0] - 5e-8,
        "|v_long| 对流应替换前缘侧向挠度: before={} after={}",
        before.u_lat[0],
        locked.u_lat[0]
    );
    assert!(locked.u_lat[0].is_finite() && locked.u_lat[FOOTPRINT_NX - 1].is_finite());
}

#[test]
fn footprint_low_mu_axis_preserves_other_axis_force() {
    let dt = 1.0 / SUBSTEP_HZ;
    let fz = 4000.0;
    // 极低 lat_mu 的 profile 下，纵向力不应被侧向 0 上限连带清零。
    let mut profile = build_profile("45gt", None);
    profile.lat_mu_scale = 0.0;
    let t0 = BrushTire::new(profile, FZ);
    let mut st = FootprintSliceState::default();
    // 纯纵滑 sx=0.2（ws=1.2·v_long），期望仍有明显 Fx。
    let inp = fp_input(V_LONG, 0.0, V_LONG * 1.2, fz, 0.0);
    let got = settle(&t0, &mut st, inp, dt, 500);
    assert!(
        got.fx.abs() > 50.0 && got.fx.is_finite(),
        "lat_mu=0 时纵向力不应清零: fx={}",
        got.fx
    );
    assert!(got.fy.abs() < 1e-3, "lat_mu=0 侧向力应为零: fy={}", got.fy);
    // 同样应接近解析 oracle 的纯纵向力。
    let want = t0.force_from_normalized_slip(0.2, 0.0, fz, 1.0, 0.0);
    assert!(
        (got.fx - want.fx).abs() <= want.fx.abs() * 0.08 + 2.0,
        "低 lat_mu 纯纵滑应与 oracle 一致: got={} want={}",
        got.fx,
        want.fx
    );
}

#[test]
fn force_oracle_camber_thrust_has_no_mz_and_reverse_flips_mz() {
    let t = tire();
    let fz = 4000.0;
    let pure_camber = t.force_from_normalized_slip(0.0, 0.0, fz, 1.0, 0.05);
    assert!(
        pure_camber.fy.abs() > 1.0,
        "纯 camber 应产生侧向力: fy={}",
        pure_camber.fy
    );
    assert!(
        pure_camber.mz.abs() < 1e-3,
        "纯 camber thrust 作用在接触中心，不应产生 Mz: mz={}",
        pure_camber.mz
    );
    // 含侧滑时 Mz 仍由侧滑力给出（不是把总 Fy 含 camber 带入拖距公式）；
    // camber thrust 可能触发最终椭圆裁剪并同比例缩放 Mz，这里只检查有限与符号。
    let no_camber = t.force_from_normalized_slip(0.0, 0.1, fz, 1.0, 0.0);
    let with_slip = t.force_from_normalized_slip(0.0, 0.1, fz, 1.0, 0.05);
    assert!(no_camber.mz.abs() > 1.0 && with_slip.mz.is_finite());
    assert!(
        with_slip.mz * no_camber.mz > 0.0,
        "camber thrust 不应让拖距力矩反号: with={} no_camber={}",
        with_slip.mz,
        no_camber.mz
    );
    // 分布式纯 camber 稳态 Mz 也应接近 0（camber thrust 在接触中心）。
    let dt = 1.0 / SUBSTEP_HZ;
    let mut st_c = FootprintSliceState::default();
    let cam_dist = settle(
        &t,
        &mut st_c,
        fp_input(V_LONG, 0.0, V_LONG, fz, 0.05),
        dt,
        400,
    );
    assert!(
        cam_dist.mz.abs() < 2.0,
        "分布式纯 camber 稳态 Mz 应接近 0: mz={}",
        cam_dist.mz
    );

    // 倒车：steady_force 的 Mz 应按车体坐标相对解析内部约定反号。
    let fwd = t.steady_force(TireInput {
        v_long: V_LONG,
        v_lat: -V_LONG * 0.1,
        wheel_surface_speed: V_LONG,
        fz,
        surface_mu_scale: 1.0,
        camber_rad: 0.0,
    });
    let rev = t.steady_force(TireInput {
        v_long: -V_LONG,
        v_lat: V_LONG * 0.1,
        wheel_surface_speed: -V_LONG,
        fz,
        surface_mu_scale: 1.0,
        camber_rad: 0.0,
    });
    assert!(fwd.fy.abs() > 1.0 && rev.fy.abs() > 1.0);
    assert!(
        fwd.mz * rev.mz > 0.0,
        "倒车 Mz 相对解析内部约定应反号（车体坐标符号与正向同惯用）: fwd={} rev={}",
        fwd.mz,
        rev.mz
    );

    // 分布式倒车稳态的 Mz 应与 steady_force 同号。
    let dt = 1.0 / SUBSTEP_HZ;
    let mut st = FootprintSliceState::default();
    let fwd_dist = settle(
        &t,
        &mut st,
        fp_input(V_LONG, -V_LONG * 0.02, V_LONG, fz, 0.0),
        dt,
        800,
    );
    let mut st_rev = FootprintSliceState::default();
    let rev_dist = settle(
        &t,
        &mut st_rev,
        fp_input(-V_LONG, V_LONG * 0.02, -V_LONG, fz, 0.0),
        dt,
        800,
    );
    assert!(
        fwd_dist.mz * rev_dist.mz > 0.0 && fwd_dist.mz.abs() > 1.0,
        "分布式倒车 Mz 应与正向同惯用符号且非零: fwd={} rev={}",
        fwd_dist.mz,
        rev_dist.mz
    );
    assert!(
        fwd_dist.mz.abs() > 1.0 && rev_dist.mz.abs() > 1.0,
        "分布式正/倒车 Mz 应非零: fwd={} rev={}",
        fwd_dist.mz,
        rev_dist.mz
    );
}

#[test]
fn footprint_direction_reversal_has_distributed_hysteresis_and_resticks() {
    let t = tire();
    let dt = 1.0 / SUBSTEP_HZ;
    let fz = 4000.0;
    let mut st = FootprintSliceState::default();
    // 正向侧滑 sy = -0.1（v_lat=+1）→ Fy<0
    let fwd = fp_input(V_LONG, 1.0, V_LONG, fz, 0.0);
    let a = settle(&t, &mut st, fwd, dt, 800);
    assert!(a.fy < 0.0, "初始侧向力应为负: {}", a.fy);
    assert!(st.u_lat.iter().all(|u| *u <= 1e-6));

    // 反向侧滑 sy=+0.1（v_lat=-1）。印迹材料尚未扫出，初始一阶仍有旧向力。
    let rev = fp_input(V_LONG, -1.0, V_LONG, fz, 0.0);
    let first = t.step_footprint_slice(&mut st, rev, dt);
    assert!(
        first.fy < 0.0 || first.fy.abs() < a.fy.abs() * 0.2,
        "反向后首步不应立即跳到新稳态: old={} first={}",
        a.fy,
        first.fy
    );
    // 几个子步后：前沿已重粘到新方向，尾部仍留旧向挠度 → 空间分布而非单一全局状态。
    for _ in 0..4 {
        t.step_footprint_slice(&mut st, rev, dt);
    }
    let has_neg = st.u_lat.iter().any(|u| *u < -1e-6);
    let has_pos = st.u_lat.iter().any(|u| *u > 1e-6);
    assert!(has_neg && has_pos, "反转瞬间印迹应同时存在新旧符号挠度");
    let mid = t.step_footprint_slice(&mut st, rev, dt);
    assert!(
        mid.fy > first.fy,
        "侧向力应逐步恢复/过零: first={} mid={}",
        first.fy,
        mid.fy
    );

    // 长时间后重新粘着并收敛到新稳态 oracle。
    let b = settle(&t, &mut st, rev, dt, 800);
    let want = t.force_from_normalized_slip(0.0, 0.1, fz, 1.0, 0.0);
    assert!(b.fy > 0.0 && (b.fy - want.fy).abs() < want.fy.abs() * 0.05 + 1.0);
    assert!(b.fy.is_finite() && b.mz.is_finite());
    // 没有残留旧全局状态：再保持反向 400 步不再漂移。
    let c = settle(&t, &mut st, rev, dt, 400);
    assert!((c.fy - b.fy).abs() < b.fy.abs() * 0.02 + 1.0);
}

#[test]
fn footprint_pneumatic_trail_decays_and_can_reverse() {
    let t = tire();
    let dt = 1.0 / SUBSTEP_HZ;
    let fz = 4000.0;
    let mut st = FootprintSliceState::default();
    let small = fp_input(V_LONG, -0.02 * V_LONG, V_LONG, fz, 0.0);
    let f_small = settle(&t, &mut st, small, dt, 800);
    assert!(f_small.fy > 0.0 && f_small.mz < 0.0, "{:?}", f_small);
    let trail_small = -f_small.mz / f_small.fy;
    assert!(trail_small > 0.001 && trail_small.is_finite());

    // 大侧滑：整条印迹近全滑移，压力分布对称 → 拖距衰减到接近 0。
    let mut st_deep = FootprintSliceState::default();
    let deep = fp_input(V_LONG, -0.8 * V_LONG, V_LONG, fz, 0.0);
    let f_deep = settle(&t, &mut st_deep, deep, dt, 800);
    assert!(
        f_deep.mz.abs() < f_small.mz.abs() * 0.05 + 1.0,
        "深层拖距应衰减: {} vs {}",
        f_deep.mz,
        f_small.mz
    );

    // 反转瞬态：新方向力已经建立时，旧印迹分布仍可让 Mz 与 Fy 同号（负拖距）。
    let mut st_rev = FootprintSliceState::default();
    let pos = fp_input(V_LONG, 0.5, V_LONG, fz, 0.0);
    for _ in 0..500 {
        t.step_footprint_slice(&mut st_rev, pos, dt);
    }
    let neg = fp_input(V_LONG, -0.5, V_LONG, fz, 0.0);
    let mut saw_negative_trail = false;
    for _ in 0..120 {
        let r = t.step_footprint_slice(&mut st_rev, neg, dt);
        if r.fy.abs() > 200.0 && r.mz * r.fy > 0.0 {
            saw_negative_trail = true;
            break;
        }
    }
    assert!(saw_negative_trail, "方向反转瞬态应出现拖距反号");
    // 倒转滚动方向（负 v_long）小侧滑：几何拖距相对 Fy 反向（带符号 trail_m<0）。
    let mut st_back = FootprintSliceState::default();
    let back = fp_input(-V_LONG, 0.02 * V_LONG, -V_LONG, fz, 0.0);
    let f_back = settle(&t, &mut st_back, back, dt, 800);
    assert!(f_back.fy.is_finite() && f_back.mz.is_finite());
    assert!(
        f_back.trail_m < 0.0,
        "倒车滚动方向应使带符号拖距反向: {:?}",
        f_back
    );
}

#[test]
fn footprint_stable_at_600_and_1000_hz_low_speed_and_standstill() {
    let t = tire();
    let fz = 4000.0;
    let mu = t.mu_for_load(fz);
    for dt in [1.0 / 1000.0f32, 1.0 / 600.0f32] {
        for (v_long, v_lat, ws) in [
            (0.0f32, 0.0f32, 0.0f32),
            (0.0, 0.0, 0.005),
            (0.001, 0.3, 0.003),
            (0.05, 0.3, 0.05),
            (0.5, 0.5, 0.5),
            (-0.5, -0.5, -0.5),
        ] {
            let inp = fp_input(v_long, v_lat, ws, fz, 0.0);
            let mut st = FootprintSliceState::default();
            let mut last = Default::default();
            for _ in 0..1500 {
                last = t.step_footprint_slice(&mut st, inp, dt);
                assert!(last.fx.is_finite() && last.fy.is_finite() && last.mz.is_finite());
            }
            let mag = last.fx.hypot(last.fy);
            assert!(
                mag <= mu * fz * 1.02 + 1.0,
                "dt={dt} v={v_long} lat={v_lat} ws={ws}: force {mag} exceeds friction {}",
                mu * fz
            );
            for i in 0..FOOTPRINT_NX {
                assert!(st.u_long[i].is_finite() && st.u_lat[i].is_finite());
            }
        }
    }
}

fn slick_vehicle() -> Vehicle {
    let car = CarData {
        car_id: "45gt".into(),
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
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);
    v
}

const GROUND: FlatGround = FlatGround {
    height: 0.0,
    surface: 0,
};

#[test]
fn vehicle_high_speed_fallback_continuous_and_matches_oracle() {
    for speed in [12.0f32, 25.0, 40.0, 55.0, 75.0] {
        let mut v = slick_vehicle();
        let angle = 3.0f32.to_radians();
        let mut s = *v.state();
        s.velocity = Vec3::new(speed * angle.tan(), 0.0, speed);
        for (i, w) in s.wheels.iter_mut().enumerate() {
            w.spin_vel = speed / v.params().wheel_radius(i);
        }
        for _ in 0..350 {
            *v.state_mut() = s;
            v.step(&GROUND, &Default::default(), 1.0 / SUBSTEP_HZ);
        }
        let w = v.state().wheels[0];
        assert!(w.force_lat_n.is_finite() && w.tire_mz_nm.is_finite());
        let inp = TireInput {
            v_long: speed,
            v_lat: speed * angle.tan(),
            wheel_surface_speed: speed,
            fz: w.load_n,
            surface_mu_scale: 1.0,
            camber_rad: 0.0,
        };
        let expected = v.brush().steady_force(inp).fy;
        assert!(
            (w.force_lat_n - expected).abs() <= expected.abs().max(1.0) * 0.10,
            "speed {speed}: vehicle Fy {} vs analytic {} (residence blend)",
            w.force_lat_n,
            expected
        );
    }
}

#[test]
fn vehicle_low_speed_stable_at_600_and_1000_hz_including_wheel_spin() {
    for dt in [1.0 / SUBSTEP_HZ, 1.0 / 600.0] {
        // 静态保持：零力、零状态、无 NaN。
        let mut v = slick_vehicle();
        for _ in 0..300 {
            v.step(&GROUND, &VehicleInput::default(), dt);
        }
        for _ in 0..600 {
            v.step(&GROUND, &VehicleInput::default(), dt);
            for w in v.state().wheels.iter() {
                assert!(w.spin_vel.is_finite());
                assert!(w.force_long_n.is_finite() && w.force_lat_n.is_finite());
                assert!(w.force_long_n.abs() < 1.0 && w.force_lat_n.abs() < 1.0);
            }
        }
        // 低速/制动/手刹：隐式轮速不 NaN、力有界。
        for (label, input) in [
            (
                "launch",
                VehicleInput {
                    throttle: 1.0,
                    ..Default::default()
                },
            ),
            (
                "brake",
                VehicleInput {
                    brake: 1.0,
                    ..Default::default()
                },
            ),
            (
                "handbrake",
                VehicleInput {
                    handbrake: 1.0,
                    ..Default::default()
                },
            ),
        ] {
            let mut vb = slick_vehicle();
            let mut sb = *vb.state();
            sb.velocity = Vec3::new(0.0, 0.0, 10.0);
            for (i, w) in sb.wheels.iter_mut().enumerate() {
                w.spin_vel = 10.0 / vb.params().wheel_radius(i);
            }
            *vb.state_mut() = sb;
            for _ in 0..400 {
                vb.step(&GROUND, &input, dt);
                for w in vb.state().wheels.iter() {
                    assert!(w.spin_vel.is_finite(), "dt={dt} {label}: spin NaN");
                    assert!(w.force_long_n.is_finite() && w.force_lat_n.is_finite());
                    let fmax = vb.brush().mu_for_load(w.load_n.max(1.0)) * w.load_n.max(1.0);
                    assert!(
                        w.force_long_n.abs() < fmax * 1.5 + 500.0,
                        "dt={dt} {label}: fx {} > {}",
                        w.force_long_n,
                        fmax
                    );
                }
            }
        }
    }
}

#[test]
fn footprint_coarse_step_cfl_substeps_match_fine_reference() {
    let t = tire();
    let fz = 4000.0;
    let v_long = 40.0f32;
    // 组合小滑移：sx=0.005, sy=0.005（v_lat = -sy·v_long），线性区对步长更敏感
    let inp = fp_input(v_long, -0.005 * v_long, 1.005 * v_long, fz, 0.0);

    // 细参考：dt=0.5 ms（对流每步 <0.35 网格单元）
    let mut fine = FootprintSliceState::default();
    let f_fine = settle(&t, &mut fine, inp, 1.0 / 2000.0, 2000);

    // 粗步：dt=5 ms（对流跨越整个印迹、约 13 个网格单元）→ 内部 CFL 自动子步
    let mut coarse = FootprintSliceState::default();
    let f_coarse = settle(&t, &mut coarse, inp, 1.0 / 200.0, 200);

    assert!(
        (f_coarse.fx - f_fine.fx).abs() <= f_fine.fx.abs() * 0.05 + 2.0,
        "coarse fx {} vs fine {}",
        f_coarse.fx,
        f_fine.fx
    );
    assert!(
        (f_coarse.fy - f_fine.fy).abs() <= f_fine.fy.abs() * 0.05 + 2.0,
        "coarse fy {} vs fine {}",
        f_coarse.fy,
        f_fine.fy
    );
}

#[test]
fn footprint_state_is_fixed_size_no_alloc_layout() {
    assert_eq!(
        core::mem::size_of::<FootprintSliceState>(),
        FOOTPRINT_NX * 2 * 4
    );
    assert!(FOOTPRINT_NX >= 8 && FOOTPRINT_NX <= 12);
}
