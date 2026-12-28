use std::path::{Path, PathBuf};

use rd3_sim::sim::{Differential, DriveLayout, GRAVITY};
use rd3_vehicle_data::pack::{PackError, PackRoot};
use rd3_vehicle_data::tire_profile::TireClass;
use rd3_vehicle_data::tuning::{CarClass, FieldSource};

fn demo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../packs/demo")
}

fn demo_car_toml() -> String {
    std::fs::read_to_string(demo_root().join("cars/demo_gt/car.toml")).unwrap()
}

const PACK_TOML: &str = r#"
schema_version = 1
id = "t"
name = "Test Pack"

[[cars]]
id = "c"

[[tracks]]
id = "k"
"#;

fn temp_pack(name: &str, car_toml: &str) -> PathBuf {
    let root = std::env::temp_dir().join(format!("rd3-pack-test-{}-{name}", std::process::id()));
    let _ = std::fs::remove_dir_all(&root);
    std::fs::create_dir_all(root.join("cars/c")).unwrap();
    std::fs::write(root.join("pack.toml"), PACK_TOML).unwrap();
    std::fs::write(root.join("cars/c/car.toml"), car_toml).unwrap();
    root
}

#[test]
fn demo_pack_loads_car_and_track() {
    let root = demo_root();
    assert!(PackRoot::is_pack(&root));
    let pack = PackRoot::open(&root).unwrap();
    assert_eq!(pack.meta().0, "demo");
    assert_eq!(pack.meta().1, "RD3 Demo Pack");
    assert_eq!(pack.car_ids().collect::<Vec<_>>(), ["demo_gt"]);
    assert_eq!(pack.track_ids().collect::<Vec<_>>(), ["demo_ring"]);
    let view = pack.manifest_view();
    assert_eq!(view.schema_version, 1);
    assert_eq!(view.car_ids, ["demo_gt"]);
    assert_eq!(view.track_ids, ["demo_ring"]);

    let tuning = pack.car_tuning("demo_gt").unwrap();
    assert_eq!(tuning.car_id, "demo_gt");
    assert_eq!(tuning.class, CarClass::GT);
    assert_eq!(tuning.mass_kg, 1320.0);
    assert_eq!(tuning.axle_front_z_m, Some(1.325));
    assert_eq!(tuning.axle_rear_z_m, Some(-1.325));
    assert!(tuning.front.spring_n_per_m > 0.0 && tuning.front.spring_n_per_m.is_finite());
    assert!(tuning.rear.spring_n_per_m > 0.0 && tuning.rear.spring_n_per_m.is_finite());
    assert_eq!(tuning.provenance.spring_and_arb, FieldSource::Derived);
    assert_eq!(tuning.provenance.cog_height, FieldSource::Override);

    let (spec, profile) = pack.car_spec("demo_gt").unwrap();
    assert_eq!(spec.mass_kg, 1320.0);
    assert_eq!(spec.drive, DriveLayout::Rear);
    assert!(!spec.auto_shift);
    let expected_gears: Vec<f32> = [3.2f32, 2.1, 1.55, 1.2, 0.97, 0.82]
        .iter()
        .map(|r| 1.0 / r)
        .collect();
    for (got, want) in spec.gear_ratios.iter().zip(expected_gears.iter()) {
        assert!((got - want).abs() < 1e-5, "{got} vs {want}");
    }
    assert!((spec.reverse_ratio_inverse - 1.0 / 3.4).abs() < 1e-5);
    assert!((spec.max_steer_rad - 32f32.to_radians()).abs() < 1e-5);
    assert!((spec.ackermann_factor - 0.55).abs() < 1e-5);
    assert!(matches!(
        spec.axle_differential,
        Differential::LimitedSlip { lock_ratio, preload_nm }
            if (lock_ratio - 0.45).abs() < 1e-5 && (preload_nm - 30.0).abs() < 1e-5
    ));
    assert_eq!(spec.center_differential, None);
    assert!((spec.cg_z_m - 0.10).abs() < 1e-5);
    assert!((spec.max_steer_rad - 32f32.to_radians()).abs() < 1e-5);
    assert!((spec.downforce_front_n - 1200.0).abs() < 1e-2);
    assert!((spec.downforce_rear_n - 1800.0).abs() < 1e-2);
    assert!((spec.peak_torque_nm - 480.0).abs() < 1e-3);
    let max_shape = spec.torque_shape.iter().copied().fold(0.0f32, f32::max);
    assert!(
        (max_shape - 1.0).abs() < 1e-4,
        "torque shape max {max_shape}"
    );
    assert_eq!(profile.class, TireClass::SemiSlick);
    assert!((profile.mu_peak - 1.45).abs() < 1e-4);
    assert_eq!(profile.spec_note, "neutral pack tire (semi_slick)");
    assert_eq!(
        profile.provenance.class,
        rd3_vehicle_data::tire_profile::TireSource::Spec
    );
    assert_eq!(
        profile.provenance.shape,
        rd3_vehicle_data::tire_profile::TireSource::Class
    );

    let vehicle = pack.car("demo_gt").unwrap();
    assert_eq!(vehicle.params().mass_kg, 1320.0);

    let track = pack.track("demo_ring").unwrap();
    assert_eq!(track.key, "demo_ring");
    let (spawn, yaw) = track.spawn.unwrap();
    assert!((spawn - glam::Vec3::new(20.0, 0.0, 0.0)).length() < 1e-4);
    assert!(yaw.abs() < 1e-6);
    let line = track.centerline.as_ref().unwrap();
    assert_eq!(line.len(), 24);
    assert!((line[0] - glam::Vec3::new(20.0, 0.0, 0.0)).length() < 1e-2);
    assert_eq!(track.centerline_half_width_m, Some(5.0));
    assert_eq!(track.surfaces.len(), 1);
    assert_eq!(track.surfaces.track_surface_names(), vec!["asphalt"]);
    assert!(!track.collision.indices.is_empty());
    let (height, surface) = track.ground_at(glam::Vec3::new(20.0, 0.0, 0.0)).unwrap();
    assert!(height.abs() < 1e-4);
    assert_eq!(surface, 0);
    assert_eq!(track.surface_name(0), "asphalt");
}

#[test]
fn drivetrain_can_opt_into_auto_shift() {
    let car = demo_car_toml().replace("[drivetrain]", "[drivetrain]\nauto_shift = true");
    let root = temp_pack("auto_shift", &car);
    let pack = PackRoot::open(&root).unwrap();
    assert!(pack.car("c").unwrap().params().auto_shift);
}

#[test]
fn downforce_is_scaled_when_over_cap() {
    let root = temp_pack(
        "downforce",
        &demo_car_toml().replace(
            "downforce_front_n = 1200.0\ndownforce_rear_n = 1800.0",
            "downforce_front_n = 20000.0\ndownforce_rear_n = 30000.0",
        ),
    );
    let pack = PackRoot::open(&root).unwrap();
    let (spec, _) = pack.car_spec("c").unwrap();
    let cap = 1.5 * 1320.0 * GRAVITY;
    assert!((spec.downforce_max_n - cap).abs() < 1e-2);
    let total = spec.downforce_front_n + spec.downforce_rear_n;
    assert!((total - cap).abs() < 1e-1, "total {total} cap {cap}");
    assert!(
        (spec.downforce_front_n / total - 0.4).abs() < 1e-4,
        "front balance {}",
        spec.downforce_front_n / total
    );
}

#[test]
fn torque_curve_is_normalized_and_overrides_are_marked() {
    let car = demo_car_toml()
        .replace(
            "peak_torque_nm = 480.0",
            "peak_torque_nm = 500.0\ntorque_curve = [100.0, 200.0, 50.0]",
        )
        .replace(
            "class = \"semi_slick\"",
            "class = \"slick\"\nmu_peak = 1.95\nspec_note = \"custom\"",
        );

    let root = temp_pack("curve", &car);
    let pack = PackRoot::open(&root).unwrap();
    let (spec, profile) = pack.car_spec("c").unwrap();
    assert_eq!(spec.torque_shape, vec![0.5, 1.0, 0.25]);
    assert_eq!(spec.peak_torque_nm, 500.0);
    assert_eq!(profile.class, TireClass::Slick);
    assert!((profile.mu_peak - 1.95).abs() < 1e-5);
    assert_eq!(profile.spec_note, "custom");
    assert_eq!(
        profile.provenance.class,
        rd3_vehicle_data::tire_profile::TireSource::Spec
    );
    assert_eq!(
        profile.provenance.shape,
        rd3_vehicle_data::tire_profile::TireSource::Spec
    );
}

#[test]
fn wide_tire_and_extended_ranges_are_accepted() {
    let car = demo_car_toml()
        .replace("wheel_width_front_m = 0.26", "wheel_width_front_m = 1.16")
        .replace("wheel_width_rear_m = 0.30", "wheel_width_rear_m = 1.16")
        .replace("idle_rpm = 900.0", "idle_rpm = 3500.0")
        .replace("redline_rpm = 7200.0", "redline_rpm = 15480.0")
        .replace(
            "gear_ratios = [3.20, 2.10, 1.55, 1.20, 0.97, 0.82]",
            "gear_ratios = [37.037]",
        )
        .replace("reverse_ratio = 3.40", "reverse_ratio = 37.037")
        .replace(
            "[tire]\nclass = \"semi_slick\"",
            "[tire]\nclass = \"semi_slick\"\nwidth_m = 1.16",
        );

    let root = temp_pack("wide", &car);
    let pack = PackRoot::open(&root).unwrap();
    let (spec, profile) = pack.car_spec("c").unwrap();
    assert!((spec.idle_rad_s - 3500.0 * std::f32::consts::TAU / 60.0).abs() < 1e-2);
    assert!((spec.redline_rad_s - 15480.0 * std::f32::consts::TAU / 60.0).abs() < 1e-2);
    assert!((spec.gear_ratios[0] - 1.0 / 37.037).abs() < 1e-5);
    assert!((spec.reverse_ratio_inverse - 1.0 / 37.037).abs() < 1e-5);
    assert!((profile.width_m - 1.16).abs() < 1e-5);
    assert_eq!(
        profile.provenance.shape,
        rd3_vehicle_data::tire_profile::TireSource::Spec
    );
}

#[test]
fn rd3_powertrains_match_their_torque_and_power_targets() {
    use rd3_sim::sim::drivetrain::torque_shape_at;
    let pack = PackRoot::open(demo_root().with_file_name("rd3")).unwrap();
    // Full throttle before the soft limiter, clutch and driveline losses.
    for (ids, layout, torque, peak_rpm, kw) in [
        ("gara", DriveLayout::All, 510.0, 3500.0, 213.3),
        ("4wdr", DriveLayout::All, 363.0, 3200.0, 206.0),
        ("gnra sech", DriveLayout::All, 460.0, 3500.0, 202.0),
        ("doff", DriveLayout::All, 348.0, 3000.0, 206.0),
        ("pada", DriveLayout::All, 363.0, 4000.0, 200.0),
        ("hira", DriveLayout::All, 550.0, 5500.0, 353.0),
        ("hc06 typr typ2", DriveLayout::Front, 202.0, 7000.0, 158.0),
        ("msv0 rccu", DriveLayout::Front, 220.0, 5250.0, 139.7),
        ("mgra", DriveLayout::Front, 186.0, 7000.0, 160.0),
    ] {
        for id in ids.split_whitespace() {
            let (s, _) = pack.car_spec(id).unwrap();
            assert_eq!(s.drive, layout, "{id}");
            let at = |w| {
                s.peak_torque_nm
                    * torque_shape_at(&s.torque_shape, w, s.idle_rad_s, s.redline_rad_s)
            };
            assert!(
                (at(peak_rpm * std::f32::consts::TAU / 60.0) - torque).abs() < 1.0,
                "{id}"
            );
            let power = (0..=1000)
                .map(|i| {
                    let w = s.idle_rad_s + (s.redline_rad_s - s.idle_rad_s) * i as f32 / 1000.0;
                    at(w) * w / 1000.0
                })
                .fold(0.0, f32::max);
            assert!((power - kw).abs() < 1.0, "{id}: {power} kW");
        }
    }
}

#[test]
fn rd3_22b_bias_and_front_override_reach_the_wheels() {
    let pack = PackRoot::open(demo_root().with_file_name("rd3")).unwrap();
    let (s, _) = pack.car_spec("4wdr").unwrap();
    assert!((s.gear_ratios[0].recip() - 3.083 * 4.444).abs() < 1e-4);
    assert!((s.reverse_ratio_inverse.recip() - 3.416 * 4.444).abs() < 1e-4);
    let mut drivetrain = rd3_sim::sim::Drivetrain::new(&s);
    drivetrain.engine_torque_nm = 300.0;
    drivetrain.reduction = 4.0;
    drivetrain.set_last_dt(0.001);
    let omega = [10.0, 30.0, 30.0, 50.0];
    assert!((drivetrain.driveline_omega(&s, &omega) - 33.0).abs() < 1e-4);
    let input = drivetrain.axle_input_torque_nm();
    let [fl, fr, rl, rr] = drivetrain.wheel_torques_nm(&s, &[10.0, 30.0, 10.0, 30.0]);
    assert!((fl + fr - input * 0.35).abs() < 1e-3);
    assert!((rl + rr - input * 0.65).abs() < 1e-3);
    assert_eq!(fl, fr, "open front");
    assert!(rl > rr, "rear LSD transfers torque to the slower wheel");
    let [fl, fr, rl, rr] = drivetrain.wheel_torques_nm(&s, &omega);
    assert!(
        fl + fr > input * 0.35,
        "slipping rear sends more torque forward"
    );
    assert!((fl + fr + rl + rr - input).abs() < 1e-3);
}

#[test]
fn validations_report_errors() {
    let pack = PackRoot::open(demo_root()).unwrap();
    assert!(matches!(
        pack.car("missing"),
        Err(PackError::CarNotFound { .. })
    ));
    assert!(matches!(
        pack.track("missing"),
        Err(PackError::TrackNotFound { .. })
    ));

    // 单字段非法：质量
    let root = temp_pack(
        "bad-mass",
        &demo_car_toml().replace("mass_kg = 1320.0", "mass_kg = 20.0"),
    );
    let pack = PackRoot::open(&root).unwrap();
    let err = pack.car_spec("c").unwrap_err();
    assert!(err.to_string().contains("mass_kg"), "{err}");

    // 未知字段
    let root = temp_pack(
        "unknown",
        &demo_car_toml().replace("name = \"Demo GT\"", "name = \"Demo GT\"\ntypo_field = 1"),
    );
    let err = PackRoot::open(&root).unwrap().car_spec("c").unwrap_err();
    assert!(matches!(err, PackError::Toml { .. }), "{err}");

    // 档位越界
    let root = temp_pack(
        "gear",
        &demo_car_toml().replace(
            "gear_ratios = [3.20, 2.10, 1.55, 1.20, 0.97, 0.82]",
            "gear_ratios = [0.1]",
        ),
    );
    let err = PackRoot::open(&root).unwrap().car_spec("c").unwrap_err();
    assert!(err.to_string().contains("gear_ratios"), "{err}");

    // 非四驱却设置中央差速器
    let root = temp_pack(
        "center",
        &demo_car_toml().replace(
            "differential = { kind = \"lsd\", lock_ratio = 0.45, preload_nm = 30.0 }",
            "differential = { kind = \"lsd\", lock_ratio = 0.45, preload_nm = 30.0 }\ncenter_differential = { kind = \"locked\" }",
        ),
    );
    let err = PackRoot::open(&root).unwrap().car_spec("c").unwrap_err();
    assert!(err.to_string().contains("center_differential"), "{err}");

    let root = temp_pack(
        "front-diff",
        &demo_car_toml().replace(
            "[drivetrain]",
            "[drivetrain]\nfront_differential = { kind = \"open\" }",
        ),
    );
    let err = PackRoot::open(&root).unwrap().car_spec("c").unwrap_err();
    assert!(err.to_string().contains("front_differential"), "{err}");

    // 质心在前后轴之外
    let root = temp_pack(
        "cg",
        &demo_car_toml().replace("cg_z_m = 0.10", "cg_z_m = 5.0"),
    );
    let err = PackRoot::open(&root).unwrap().car_spec("c").unwrap_err();
    assert!(err.to_string().contains("cg_z_m"), "{err}");

    // 车辆目录逃逸
    let root = temp_pack("escape", &demo_car_toml());
    std::fs::write(
        root.join("pack.toml"),
        r#"
schema_version = 1
id = "t"
name = "Test Pack"

[[cars]]
id = "c"
dir = "../outside"
"#,
    )
    .unwrap();
    let err = PackRoot::open(&root).unwrap().car_spec("c").unwrap_err();
    assert!(err.to_string().contains("相对路径"), "{err}");
}

#[test]
fn pack_manifest_errors() {
    let root = temp_pack("schema", &demo_car_toml());
    std::fs::write(
        root.join("pack.toml"),
        "schema_version = 99\nid = \"t\"\nname = \"T\"\n",
    )
    .unwrap();
    let err = PackRoot::open(&root).unwrap_err();
    assert!(err.to_string().contains("schema_version"), "{err}");

    std::fs::write(
        root.join("pack.toml"),
        "schema_version = 1\nid = \"t\"\nname = \"T\"\n\n[[cars]]\nid = \"dup\"\n\n[[cars]]\nid = \"dup\"\n",
    )
    .unwrap();
    let err = PackRoot::open(&root).unwrap_err();
    assert!(err.to_string().contains("重复"), "{err}");
}

fn track_err(pack: &PackRoot, id: &str) -> PackError {
    match pack.track(id) {
        Ok(_) => panic!("expected track error"),
        Err(e) => e,
    }
}

fn write_track(root: &Path, track_toml: &str, extra: &[(&str, &str)]) {
    let dir = root.join("tracks/k");
    std::fs::create_dir_all(&dir).unwrap();
    std::fs::write(dir.join("track.toml"), track_toml).unwrap();
    for (name, content) in extra {
        std::fs::write(dir.join(name), content).unwrap();
    }
}

#[test]
fn track_errors_are_clear() {
    let root = temp_pack("track", &demo_car_toml());
    write_track(
        &root,
        "name = \"K\"\ncollision_obj = \"missing.obj\"\n",
        &[],
    );
    let pack = PackRoot::open(&root).unwrap();
    let err = track_err(&pack, "k");
    assert!(
        matches!(err, PackError::Asset(_) | PackError::Io { .. }),
        "{err}"
    );
    assert!(err.to_string().contains("missing.obj"), "{err}");

    // 中心线点太少
    write_track(
        &root,
        "collision_obj = \"collision.obj\"\ncenterline = \"centerline.toml\"\n",
        &[
            (
                "collision.obj",
                "v -30 0 -30\nv -30 0 30\nv 30 0 30\nf 1 2 3\n",
            ),
            (
                "centerline.toml",
                "points = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]\n",
            ),
        ],
    );
    let err = track_err(&pack, "k");
    assert!(err.to_string().contains("中心线"), "{err}");

    // 路面表没有赛道表面
    write_track(
        &root,
        "collision_obj = \"collision.obj\"\nsurfaces = \"surfaces.json\"\n",
        &[
            (
                "collision.obj",
                "v -30 0 -30\nv -30 0 30\nv 30 0 30\nf 1 2 3\n",
            ),
            (
                "surfaces.json",
                "{\"surfaces\":[{\"index\":0,\"name\":\"grass\",\"grip\":1.0,\"frictionMultiple\":0.6,\"onRoad\":false,\"trackSurface\":false}]}",
            ),
        ],
    );
    let err = track_err(&pack, "k");
    assert!(err.to_string().contains("trackSurface"), "{err}");
}
