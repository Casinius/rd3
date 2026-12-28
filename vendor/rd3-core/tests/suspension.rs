//! Vertical dynamics and axle modes, independent of rendering.
use glam::Vec3;
use rd3_core::{
    assets::{AssetRoot, CarData, Mech, MechFile},
    geom::Hit,
    sim::{
        DiscPatch, FlatGround, SurfaceProbe, Vehicle, VehicleInput,
        suspension::{AxleKinematics, Geometry, SuspensionTier, spring::Linear},
    },
};
use std::{cell::Cell, sync::Arc};

const DT: f32 = 0.001;
const GROUND: FlatGround = FlatGround {
    height: 0.0,
    surface: 0,
};
fn vehicle() -> Vehicle {
    let car = CarData {
        car_id: "test".into(),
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

#[test]
fn known_honda_topology_overrides_class_prior() {
    for id in ["hs2k", "hnsx", "test"] {
        let car = CarData {
            car_id: id.into(),
            mech: MechFile {
                named: Mech {
                    mass_kg: Some(1300.0),
                    ..Default::default()
                },
            },
            sim_mech: None,
            curve: None,
        };
        let v = rd3_core::support::vehicle(&car);
        let kinds = v.params().axles.each_ref().map(|a| a.linkage.kind);
        if id == "test" {
            assert_eq!(kinds, [Geometry::MacPherson, Geometry::MultiLink]);
        } else {
            assert_eq!(kinds, [Geometry::DoubleWishbone; 2]);
        }
        // This patch corrects topology only, not a guessed motion ratio or rate.
        for a in &v.params().axles {
            assert_eq!(a.motion_ratio, 0.95);
            assert!(a.static_sag_m.is_finite() && a.static_sag_m > 0.0);
        }
    }
}

#[test]
fn hc06_keeps_macpherson_front_and_reverts_rear_to_double_wishbone() {
    // EP3（2001 Honda factbook）：前麦弗逊、后双叉臂。类别先验把 Touring
    // 后悬猜成多连杆，这里只纠正后悬。
    let car = CarData {
        car_id: "hc06".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1270.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let v = rd3_core::support::vehicle(&car);
    let kinds = v.params().axles.each_ref().map(|a| a.linkage.kind);
    assert_eq!(kinds, [Geometry::MacPherson, Geometry::DoubleWishbone]);
}

#[test]
fn doff_pajero_replaces_solid_axle_prior_with_independent() {
    // Pajero Evolution E-V55W（道版，gazoo 目录）：前双叉臂螺旋弹簧、
    // 后多连杆（双叉臂式）螺旋弹簧，四轮独立。Heavy 类的整体桥+板簧
    // 先验对它不成立；1970 kg 仍落 Heavy 类，验证覆盖压过类别。
    let car = CarData {
        car_id: "doff".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1970.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let v = rd3_core::support::vehicle(&car);
    let p = v.params();
    let kinds = p.axles.each_ref().map(|a| a.linkage.kind);
    assert_eq!(kinds, [Geometry::DoubleWishbone, Geometry::MultiLink]);
}

#[test]
fn jtra_msv3_multilink_overrides_class_prior() {
    // 350Z NISMO（Z33）：前后多连杆（Nissan 2007 press kit、Edmunds、
    // velocityjournal）。Touring 类的 MacPherson 前先验被拓扑覆盖压过；
    // 轴距/轮距走 vehicles.toml 的实测口径（见 tuning.rs 注释）。
    let car = CarData {
        car_id: "jtra".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1520.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let v = rd3_core::support::vehicle(&car);
    let p = v.params();
    let kinds = p.axles.each_ref().map(|a| a.linkage.kind);
    assert_eq!(kinds, [Geometry::MultiLink, Geometry::MultiLink]);
    assert!((p.wheel_positions[0].z - 1.3245).abs() < 1e-3);
    assert!((p.wheel_positions[2].z + 1.3245).abs() < 1e-3);
}

#[test]
fn axle_roll_heave_and_motion_ratio() {
    let mut v = vehicle();
    let a = v.suspension_mut(0);
    a.spring = Arc::new(Linear { rate: 40000.0 });
    a.motion_ratio = 0.5;
    // Pure spring-law check uses q=0.02 as a small displacement; normalize sag
    // so the physical travel limits (relative-static stops) contain q=0.02.
    a.static_sag_m = 0.0;
    let roll = [0.02, -0.02];
    let still = [0.0; 2];
    // `q` 从**完全伸展**量起，静平衡落在 `static_sag_m`：`forces()` 里弹簧
    // 独立托住簧上质量，不再叠加 `preload_n`（那是旧的"零行程即平衡"写法）。
    // `forces()` 里不再叠加 `preload_n`（弹簧自己托住簧上质量），
    // 所以 q=0.02 时的力就是弹簧力：mr·rate·(q·mr) = 0.5·40000·0.01 = 200。
    let base = a.forces(roll, still, 0.0);
    assert!((base[0] - 200.0).abs() < 0.01);
    let f = a.forces(roll, still, 10000.0);
    assert!((f[0] - base[0] - 400.0).abs() < 0.01);
    assert!((f[1] - base[1] + 400.0).abs() < 0.01);
    let heave = [0.02; 2];
    assert_eq!(a.forces(heave, still, 0.0), a.forces(heave, still, 10000.0));
    a.third = Some(Arc::new(Linear { rate: 20000.0 }));
    assert_eq!(a.forces(roll, still, 0.0), base);
    // 第三弹簧（heave）在 0.02 m 处再加 0.5·20000·0.02 = 200 N。
    assert!((a.forces(heave, still, 0.0)[0] - 400.0).abs() < 0.01);
}

struct LeftStep {
    queries: Cell<u32>,
    rays: Cell<u32>,
}
impl SurfaceProbe for LeftStep {
    fn ray(&self, _: Vec3, _: Vec3, _: f32) -> Option<Hit> {
        self.rays.set(self.rays.get() + 1);
        None
    }
    fn wheel_contact(&self, patch: &mut DiscPatch, _: &mut Vec<u32>) {
        self.queries.set(self.queries.get() + 1);
        patch.ground(0.0, 0);
        patch.triangle(
            [
                Vec3::new(-2.0, 0.04, 0.0),
                Vec3::new(0.0, 0.04, 0.0),
                Vec3::new(-0.8, 0.04, 4.0),
            ],
            1,
        );
    }
}

#[test]
fn step_loads_hub_before_body_without_wheel_rays() {
    let mut v = vehicle();
    let step = LeftStep {
        queries: Cell::new(0),
        rays: Cell::new(0),
    };
    v.step(&step, &Default::default(), DT);
    assert_eq!((step.queries.get(), step.rays.get()), (4, 1));
    let [l, r, ..] = v.state().wheels;
    assert_eq!(l.surface, 1);
    assert_eq!(l.contact_samples, 5);
    assert!(l.load_n > r.load_n * 2.0);
    assert!((l.suspension_force_n - r.suspension_force_n).abs() < 0.1);
    // 压缩量以**静态下沉位**为基准：上台阶的左轮比静止多压一点，右轮不动。
    let sag = v.params().axles[0].static_sag_m;
    assert!(l.travel_vel_mps > 0.0);
    assert!(l.compression_m > sag && l.compression_m < sag + 0.005);
    assert!((r.compression_m - sag).abs() < 1e-5);
    v.step(&step, &Default::default(), DT);
    assert!(v.state().wheels[0].suspension_force_n > l.suspension_force_n);
}

#[test]
fn droop_never_pulls_on_ground_and_landing_respects_limits() {
    let mut v = vehicle();
    v.place(Vec3::Y * 1.5, 0.0);
    for step in 1..=3500 {
        v.step(&GROUND, &Default::default(), DT);
        for (i, w) in v.state().wheels.iter().enumerate() {
            let (lo, hi) = v.params().axles[i / 2].limits();
            assert!((lo..=hi).contains(&w.compression_m));
            assert!(w.load_n >= 0.0);
            if step <= 300 {
                assert!(!w.contact && w.load_n == 0.0 && w.force_long_n == 0.0);
            }
        }
        if step == 300 {
            // 腾空时悬挂越过静平衡向**伸展**方向走，即压缩量小于静态下沉量。
            assert!(
                v.state()
                    .wheels
                    .iter()
                    .enumerate()
                    .all(|(i, w)| { w.compression_m < v.params().axles[i / 2].static_sag_m })
            );
            assert!((v.state().velocity.y + 9.81 * 0.3).abs() < 0.01);
        }
    }
    assert!((v.state().position.y - v.params().cg_height_m).abs() < 0.002);
}

#[test]
fn fleet_static_corner_weights_with_asymmetric_axles() {
    let root = AssetRoot::from_env();
    for entry in root.top().unwrap().cars {
        let id = &entry.car_id;
        let car = root.car(id).unwrap();
        let wheel = root.wheel_geometry(id).unwrap();
        let mut v = rd3_core::support::vehicle_with_wheel_and_body(
            &car,
            wheel,
            None,
            Some((1.2, -1.5)),
            None,
        );
        let mass = v.params().mass_kg;
        let height = v.params().cg_height_m;
        v.place(Vec3::Y * height, 0.0);
        if id == "goka" {
            assert_eq!(v.params().axles[0].linkage.kind, Geometry::Rigid);
        }
        for _ in 0..500 {
            v.step(&GROUND, &Default::default(), DT);
        }
        // 期望前轴载荷占比由质心纵向位置决定：
        // share = (cg_z - rear_z) / (front_z - rear_z)。无原型配重数据时
        // cg_z=0，退化为原来的 1.5/2.7。
        let p = v.params();
        let front_z = p.wheel_positions[0].z;
        let rear_z = p.wheel_positions[2].z;
        let front_share = ((p.cg_z_m - rear_z) / (front_z - rear_z)).clamp(0.0, 1.0);
        let rear_share = 1.0 - front_share;
        for (i, w) in v.state().wheels.iter().enumerate() {
            let share = if i < 2 { front_share } else { rear_share };
            let target = mass * 9.81 * share / 2.0;
            assert!(
                (w.load_n / target - 1.0).abs() < 0.02,
                "{id} wheel {i}: {} vs {target}",
                w.load_n
            );
            // 静平衡压缩量 ≤ 解析 sag：方程式车的第三弹簧也帮忙托车，
            // 所以实际压得比 sag 浅一点（渐进弹簧同理）。
            let sag = p.axles[i / 2].static_sag_m;
            // 刚性轴（卡丁）没有弹簧，垂直柔度全在轮胎里，下沉量恒为 0。
            let rigid = p.axles[i / 2].linkage.kind == Geometry::Rigid;
            assert!(
                (rigid && w.compression_m.abs() < 1e-4)
                    || (!rigid && w.compression_m > 0.0 && w.compression_m <= sag + 0.002),
                "{id} wheel {i}: 压缩 {} 应在 (0, sag={sag}] 之间",
                w.compression_m
            );
        }
    }
}

#[test]
fn camber_gain_prior_is_topology_based_and_compression_adds_negative_camber() {
    let car = CarData {
        car_id: "test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                front_static_camber_rad: Some(-0.15),
                rear_static_camber_rad: Some(-0.18),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let v = rd3_core::support::vehicle(&car);
    let p = v.params();
    assert!(
        (p.camber_gain(0) - 0.80).abs() < 1e-6,
        "GT 双叉臂前轴 camber gain 应≈0.80，实际 {}",
        p.camber_gain(0)
    );
    assert!(
        (p.camber_gain(2) - 0.80 * 0.9).abs() < 1e-6,
        "后轴应保留 0.9 倍：{}",
        p.camber_gain(2)
    );
    // 资产占位 -0.15/-0.18 仍钳在物理区间 -0.052..0.017。
    assert!((p.camber_front_rad + 0.052).abs() < 1e-6);
    assert!((p.camber_rear_rad + 0.052).abs() < 1e-6);

    // 静态负 camber 两侧一致；压缩 0.04 m 后两侧都更负（顶部朝内）。
    let link = p.axles[0].linkage;
    let camber_rad = |tilt: f32, wheel: usize| -tilt * if wheel % 2 == 1 { 1.0 } else { -1.0 };
    for side in [-1.0f32, 1.0f32] {
        let wheel = if side < 0.0 { 0 } else { 1 };
        let ride = link.pose(side, 0.0, 0.0);
        let comp = link.pose(side, 0.04, 0.04);
        let c0 = camber_rad(ride.tilt, wheel);
        let c1 = camber_rad(comp.tilt, wheel);
        assert!(
            (c0 - p.camber_front_rad).abs() < 1e-5,
            "静态外倾符号/大小不对: left/right wheel {wheel} c0={c0}"
        );
        assert!(
            (c1 - c0 + 0.80 * 0.04).abs() < 0.006,
            "压缩后外倾补偿应≈-0.032 rad，实际变化 {}",
            c1 - c0
        );
    }

    // Touring：前麦弗逊 0.55、后多连杆 0.70×0.9；Heavy 整体桥为 0。
    let touring = CarData {
        car_id: "test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1400.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let vt = rd3_core::support::vehicle(&touring);
    assert!((vt.params().camber_gain(0) - 0.55).abs() < 1e-6);
    assert!((vt.params().camber_gain(2) - 0.70 * 0.9).abs() < 1e-6);

    let heavy = CarData {
        car_id: "test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(2000.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    };
    let vh = rd3_core::support::vehicle(&heavy);
    assert_eq!(vh.params().camber_gain(0), 0.0);
    assert_eq!(vh.params().camber_gain(2), 0.0);
}

#[test]
fn rigid_tier_has_no_travel_or_spring_force_but_drives_on_tires() {
    let car = CarData {
        car_id: "test".into(),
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
        let p = v.params_mut();
        let sag_f = p.axles[0].static_sag_m;
        let sag_r = p.axles[1].static_sag_m;
        for axle in p.axles.iter_mut() {
            axle.kinematics = AxleKinematics::rigid(axle.linkage.camber);
            axle.static_sag_m = 0.0;
            axle.static_damper_deflection_m = 0.0;
            axle.third = None;
        }
        // 去掉原线性化弹簧的自由长度余量：刚性轮固定在与原静态位相同的车身高度上。
        for i in 0..4 {
            p.susp_rest_len[i] -= if i < 2 { sag_f } else { sag_r };
        }
    }
    activate(&mut v);
    v.place(Vec3::Y * v.params().cg_height_m, 0.0);

    // 直接检查 Axle：无行程、无弹簧力。
    for axle in &v.params().axles {
        assert_eq!(axle.limits(), (0.0, 0.0));
        assert_eq!(axle.forces([0.06, -0.04], [0.3, -0.2], 8000.0), [0.0; 2]);
    }

    let mut moved = false;
    for step in 0..2500 {
        let input = VehicleInput {
            throttle: 0.5,
            ..Default::default()
        };
        v.step(&GROUND, &input, DT);
        for w in v.state().wheels.iter() {
            assert_eq!(w.compression_m, 0.0, "rigid tier must not travel");
            assert_eq!(w.hub_offset_m, Vec3::ZERO);
            assert!(w.load_n >= 0.0 && w.load_n.is_finite());
        }
        if step == 100 {
            // 轮胎垂向柔度仍支撑车身：四轮接地且载荷非零。
            assert!(
                v.state()
                    .wheels
                    .iter()
                    .all(|w| w.contact && w.load_n > 100.0)
            );
        }
        if v.state().speed_mps > 2.0 {
            moved = true;
        }
    }
    assert!(
        moved,
        "rigid-tier car should still accelerate via tire contact"
    );
}

#[test]
fn resolver_derived_hardpoint_car_steps_and_rides_on_geometric_kinematics() {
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
    let p = v.params();
    for (axis, axle) in p.axles.iter().enumerate() {
        assert_eq!(axle.tier(), SuspensionTier::Hardpoint, "axle {axis}");
        assert!(matches!(axle.kinematics, AxleKinematics::Hardpoint(_)));
        assert!(axle.degraded_reason.is_none());
        assert!(axle.static_sag_m > 0.0);
        let static_force = axle.forces([axle.static_sag_m; 2], [0.0; 2], 0.0);
        assert!(static_force[0].is_finite());
        assert!(
            (static_force[0] / axle.preload_n - 1.0).abs() < 0.02,
            "axle {axis} static force {} vs preload {}",
            static_force[0],
            axle.preload_n
        );
        // 运动比确实随行程变化（不是常量占位）。
        let mr0 = axle.kinematics.motion_ratio(0.0);
        let mrs = [
            axle.kinematics.motion_ratio(-0.02),
            axle.kinematics.motion_ratio(0.0),
            axle.kinematics.motion_ratio(0.02),
        ];
        assert!(mrs.iter().all(|m| m.is_finite() && *m > 0.0));
        assert!(
            (mrs[2] - mrs[0]).abs() > 1e-4,
            "motion ratio should vary: {mrs:?} mr0={mr0}"
        );
        // 限位与表格范围一致且默认车辆不越表。
        let (lo, hi) = axle.limits();
        let (rlo, rhi) = axle.travel_limits_rel_static();
        assert!((lo - (axle.static_sag_m + rlo)).abs() < 1e-5);
        assert!((hi - (axle.static_sag_m + rhi)).abs() < 1e-5);
    }
    assert!(
        p.camber_front_rad.abs() < 1e-4,
        "hardpoint design camber comes from geometry"
    );
    assert!(p.camber_rear_rad.abs() < 1e-4);
    assert!(p.camber_gain(0).is_finite());
    assert!(p.camber_gain(2).is_finite());
    assert!(p.bump_steer_per_m.is_finite());
    for a in 0..2 {
        assert_eq!(
            p.roll_center(a * 2),
            p.axles[a].kinematics.roll_center_height()
        );
    }
    let height = v.params().cg_height_m;
    let mass = v.params().mass_kg;
    v.place(Vec3::Y * height, 0.0);
    v.state_mut().gear = 1;
    for step in 0..1500 {
        let input = VehicleInput {
            throttle: if step > 500 { 0.35 } else { 0.0 },
            ..Default::default()
        };
        v.step(&GROUND, &input, DT);
        let st = v.state();
        assert!(
            st.position.is_finite()
                && st.velocity.is_finite()
                && st.angular_velocity.is_finite()
                && st.rotation.is_finite(),
            "hardpoint vehicle state diverged at step {step}"
        );
        assert!(st.wheels.iter().all(|w| {
            w.compression_m.is_finite()
                && w.hub_offset_m.is_finite()
                && w.load_n.is_finite()
                && w.load_n >= 0.0
        }));
    }
    let st = v.state();
    assert!(st.wheels.iter().all(|w| w.contact && w.load_n > 100.0));
    let total: f32 = st.wheels.iter().map(|w| w.load_n).sum();
    assert!(
        (total / (mass * 9.81) - 1.0).abs() < 0.03,
        "total load {total} vs weight {}",
        mass * 9.81
    );
    assert!(
        st.speed_mps > 1.0,
        "hardpoint car should drive, speed={}",
        st.speed_mps
    );
}

#[test]
fn resolver_derived_rigid_tier_car_has_no_travel_and_steps() {
    let car = CarData {
        car_id: "unit_rigid".into(),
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
    for axle in &v.params().axles {
        assert_eq!(axle.tier(), SuspensionTier::Rigid);
        assert!(axle.is_rigid());
        assert!(matches!(axle.kinematics, AxleKinematics::Rigid(_)));
        assert_eq!(axle.static_sag_m, 0.0);
        assert_eq!(axle.static_damper_deflection_m, 0.0);
        assert_eq!(axle.limits(), (0.0, 0.0));
        assert_eq!(axle.motion_ratio_at(0.03), 0.0);
        assert!(axle.third.is_none());
        assert_eq!(axle.forces([0.05, -0.05], [0.2, -0.1], 5000.0), [0.0; 2]);
    }
    assert_eq!(v.params().roll_center(0), 0.0);
    assert_eq!(v.params().roll_center(2), 0.0);
    let height = v.params().cg_height_m;
    v.place(Vec3::Y * height, 0.0);
    v.state_mut().gear = 1;
    let mut moved = false;
    for step in 0..2200 {
        let input = VehicleInput {
            throttle: if step > 300 { 0.4 } else { 0.0 },
            ..Default::default()
        };
        v.step(&GROUND, &input, DT);
        for w in v.state().wheels.iter() {
            assert_eq!(w.compression_m, 0.0, "rigid tier must not travel");
            assert_eq!(w.hub_offset_m, Vec3::ZERO);
            assert!(w.load_n.is_finite() && w.load_n >= 0.0);
        }
        if step == 200 {
            assert!(
                v.state()
                    .wheels
                    .iter()
                    .all(|w| w.contact && w.load_n > 100.0)
            );
        }
        if v.state().speed_mps > 2.0 {
            moved = true;
        }
    }
    let total: f32 = v.state().wheels.iter().map(|w| w.load_n).sum();
    let weight = v.params().mass_kg * 9.81;
    assert!(
        (total / weight - 1.0).abs() < 0.05,
        "rigid total load {total} vs weight {weight}"
    );
    assert!(
        moved,
        "rigid tier resolver car should accelerate via tire contact"
    );
}

/// 测试用初始激活：把车放到地面并预置车轮滚动（避免离合器起步耗时）。
fn activate(v: &mut Vehicle) {
    let mut s = *v.state();
    s.gear = 1;
    *v.state_mut() = s;
}
