//! 把旧版 baked 资产（`data/cars/*.json` + `tracks/*/collision.obj` +
//! `data/surface-map.json`）转换成自包含的中性资产包（`packs/rd3`）。
//!
//! 转换只走公开解析入口：对每台车用与旧管线完全相同的输入调用
//! [`resolve_vehicle_spec_and_profile`]，再把得到的 `CarTuning` / `VehicleSpec` /
//! `TireProfile` 逐字段写进 `car.toml`；随后用标准包加载器重新解析并做数值
//! 对照，任何字段对不上都视为转换失败。

use std::collections::HashMap;
use std::env;
use std::fs;
use std::path::{Path, PathBuf};

use glam::Vec3;
use serde::Serialize;

use rd3_sim::sim::suspension::SuspensionTier;
use rd3_sim::sim::{Differential, DriveLayout, VehicleSpec};
use rd3_vehicle_data::assets::AssetRoot;
use rd3_vehicle_data::pack::PackRoot;
use rd3_vehicle_data::resolve_vehicle_spec_and_profile;
use rd3_vehicle_data::tire_profile::TireProfile;
use rd3_vehicle_data::tuning::{AxleTopology, AxleTuning, CarClass, CarTuning, SpringKind};

const PACK_ID: &str = "rd3";
const PACK_NAME: &str = "RD3 Baked Asset Pack";
const PACK_DESCRIPTION: &str =
    "由 RD3 baked 资产转换生成的中性资产包（车辆 + 赛道碰撞/路面）。由 rd3-pack-export 生成。";

// ---------------------------------------------------------------------------
// TOML 输出结构
// ---------------------------------------------------------------------------

#[derive(Serialize)]
struct PackOut {
    schema_version: u32,
    id: String,
    name: String,
    description: String,
    cars: Vec<EntryOut>,
    tracks: Vec<EntryOut>,
}

#[derive(Serialize)]
struct EntryOut {
    id: String,
}

#[derive(Serialize)]
struct TrackOut {
    name: String,
    collision_obj: String,
    surfaces: String,
}

#[derive(Serialize)]
struct CarOut {
    #[serde(skip_serializing_if = "Option::is_none")]
    name: Option<String>,
    class: &'static str,
    mass_kg: f32,
    wheelbase_m: f32,
    axle_front_z_m: f32,
    axle_rear_z_m: f32,
    half_track_front_m: f32,
    half_track_rear_m: f32,
    wheel_radius_front_m: f32,
    wheel_width_front_m: f32,
    wheel_radius_rear_m: f32,
    wheel_width_rear_m: f32,
    cog_height_m: f32,
    cg_z_m: f32,
    body_origin_height_m: f32,
    #[serde(skip_serializing_if = "Option::is_none")]
    body_dims_m: Option<[f32; 3]>,
    tire_shoulder_radius_front_m: f32,
    tire_shoulder_radius_rear_m: f32,
    steering: SteeringOut,
    alignment: AlignmentOut,
    drivetrain: DrivetrainOut,
    engine: EngineOut,
    aero: AeroOut,
    suspension: SuspensionOut,
    tire: TireOut,
}

#[derive(Serialize)]
struct SteeringOut {
    max_steer_deg: f32,
    ackermann_factor: f32,
}

#[derive(Serialize)]
struct AlignmentOut {
    camber_front_deg: f32,
    camber_rear_deg: f32,
}

#[derive(Serialize)]
struct DrivetrainOut {
    layout: &'static str,
    gear_ratios: Vec<f32>,
    reverse_ratio: f32,
    auto_shift: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    differential: Option<DiffOut>,
    #[serde(skip_serializing_if = "Option::is_none")]
    front_differential: Option<DiffOut>,
    #[serde(skip_serializing_if = "Option::is_none")]
    center_differential: Option<DiffOut>,
}

#[derive(Serialize)]
struct DiffOut {
    kind: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    lock_ratio: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    preload_nm: Option<f32>,
    #[serde(skip_serializing_if = "Option::is_none")]
    front_bias: Option<f32>,
}

#[derive(Serialize)]
struct EngineOut {
    idle_rpm: f32,
    redline_rpm: f32,
    peak_torque_nm: f32,
    torque_curve: Vec<f32>,
    traction_control: bool,
}

#[derive(Serialize)]
struct AeroOut {
    drag_area_m2: f32,
    downforce_front_n: f32,
    downforce_rear_n: f32,
    downforce_max_n: f32,
}

#[derive(Serialize)]
struct SuspensionOut {
    front: AxleOut,
    rear: AxleOut,
}

#[derive(Serialize)]
struct AxleOut {
    topology: &'static str,
    spring_kind: &'static str,
    spring_n_per_m: f32,
    damper_critical_ratio: f32,
    arb_n_per_m: f32,
    camber_gain_per_m: f32,
    roll_center_m: f32,
    bump_steer_per_m: f32,
    motion_ratio: f32,
    bump_travel_m: f32,
    droop_travel_m: f32,
    tire_deflection_m: f32,
    suspension_tier: &'static str,
}

#[derive(Serialize)]
struct TireOut {
    class: &'static str,
    mu_peak: f32,
    width_m: f32,
    aspect_ratio: f32,
    brush_stiffness_long: f32,
    brush_stiffness_lat: f32,
    relaxation_length_long_m: f32,
    relaxation_length_lat_m: f32,
    lat_mu_scale: f32,
    load_sensitivity: f32,
    camber_thrust_coeff: f32,
    camber_gain: f32,
    #[serde(skip_serializing_if = "Option::is_none")]
    spec_note: Option<String>,
}

// ---------------------------------------------------------------------------
// 枚举映射
// ---------------------------------------------------------------------------

fn class_str(c: CarClass) -> &'static str {
    match c {
        CarClass::Formula => "formula",
        CarClass::GT => "gt",
        CarClass::Touring => "touring",
        CarClass::Heavy => "heavy",
    }
}

fn topology_str(t: AxleTopology) -> &'static str {
    match t {
        AxleTopology::MacPherson => "macpherson",
        AxleTopology::DoubleWishbone => "double_wishbone",
        AxleTopology::MultiLink => "multi_link",
        AxleTopology::SolidAxle => "solid_axle",
        AxleTopology::TorsionBeam => "torsion_beam",
        AxleTopology::Rigid => "rigid",
    }
}

fn spring_kind_str(k: SpringKind) -> &'static str {
    match k {
        SpringKind::Linear => "linear",
        SpringKind::Progressive => "progressive",
        SpringKind::TorsionBar => "torsion_bar",
        SpringKind::Leaf => "leaf",
    }
}

fn tier_str(t: SuspensionTier) -> &'static str {
    match t {
        SuspensionTier::Linearized => "linearized",
        SuspensionTier::Hardpoint => "hardpoint",
        SuspensionTier::Rigid => "rigid",
    }
}

fn drive_str(d: DriveLayout) -> &'static str {
    match d {
        DriveLayout::Front => "fwd",
        DriveLayout::Rear => "rwd",
        DriveLayout::All => "awd",
    }
}

fn tire_class_str(c: rd3_sim::tire_profile::TireClass) -> &'static str {
    use rd3_sim::tire_profile::TireClass::*;
    match c {
        Slick => "slick",
        SemiSlick => "semi_slick",
        PerformanceStreet => "performance_street",
        Street => "street",
        Rally => "rally",
        OffRoad => "off_road",
        Small => "small",
    }
}

fn diff_out(d: &Differential) -> DiffOut {
    match *d {
        Differential::Open => DiffOut {
            kind: "open",
            lock_ratio: None,
            preload_nm: None,
            front_bias: None,
        },
        Differential::LimitedSlip {
            lock_ratio,
            preload_nm,
        } => DiffOut {
            kind: "lsd",
            lock_ratio: Some(lock_ratio),
            preload_nm: Some(preload_nm),
            front_bias: None,
        },
        Differential::BiasedLimitedSlip {
            front_bias,
            lock_ratio,
            preload_nm,
        } => DiffOut {
            kind: "lsd",
            lock_ratio: Some(lock_ratio),
            preload_nm: Some(preload_nm),
            front_bias: Some(front_bias),
        },
        Differential::Locked => DiffOut {
            kind: "locked",
            lock_ratio: None,
            preload_nm: None,
            front_bias: None,
        },
        Differential::FixedSplit { front_bias } => DiffOut {
            kind: "fixed_split",
            lock_ratio: None,
            preload_nm: None,
            front_bias: Some(front_bias),
        },
    }
}

// ---------------------------------------------------------------------------
// 单台车导出
// ---------------------------------------------------------------------------

fn axle_out(t: &AxleTuning) -> Result<AxleOut, String> {
    if t.hardpoint.is_some() {
        return Err(format!(
            "轴带显式 hardpoint 配置（tier={}），标准包格式暂不支持 hardpoint 齿轮几何；\
             该轴在旧配置里只是单元测试用，未纳入真实车辆。",
            tier_str(t.suspension_tier)
        ));
    }
    Ok(AxleOut {
        topology: topology_str(t.topology),
        spring_kind: spring_kind_str(t.spring_kind),
        spring_n_per_m: t.spring_n_per_m,
        damper_critical_ratio: t.damper_critical_ratio,
        arb_n_per_m: t.arb_n_per_m,
        camber_gain_per_m: t.camber_gain_per_m,
        roll_center_m: t.roll_center_m,
        bump_steer_per_m: t.bump_steer_per_m,
        motion_ratio: t.motion_ratio,
        bump_travel_m: t.bump_travel_m,
        droop_travel_m: t.droop_travel_m,
        tire_deflection_m: t.tire_deflection_m,
        suspension_tier: tier_str(t.suspension_tier),
    })
}

fn car_out(
    car_id: &str,
    t: &CarTuning,
    spec: &VehicleSpec,
    profile: &TireProfile,
    body: Option<(f32, f32, f32)>,
) -> Result<CarOut, String> {
    let wb_half = t.wheelbase_m * 0.5;
    let effective_front_z = t.axle_front_z_m.unwrap_or(wb_half);
    let effective_rear_z = t.axle_rear_z_m.unwrap_or(-wb_half);

    let gear_ratios: Vec<f32> = spec.gear_ratios.iter().map(|inv| 1.0 / *inv).collect();
    let reverse_ratio = 1.0 / spec.reverse_ratio_inverse;

    let torque_curve = spec.torque_shape.clone();
    if torque_curve.len() < 2 {
        return Err(format!(
            "车 {car_id} 的扭矩曲线只有 {} 个点，标准包要求 2..=256",
            torque_curve.len()
        ));
    }

    Ok(CarOut {
        name: Some(car_id.to_string()),
        class: class_str(t.class),
        mass_kg: t.mass_kg,
        wheelbase_m: t.wheelbase_m,
        axle_front_z_m: effective_front_z,
        axle_rear_z_m: effective_rear_z,
        half_track_front_m: t.half_track_front_m,
        half_track_rear_m: t.half_track_rear_m,
        wheel_radius_front_m: t.wheel_radius_front_m,
        wheel_width_front_m: t.wheel_width_front_m,
        wheel_radius_rear_m: t.wheel_radius_rear_m,
        wheel_width_rear_m: t.wheel_width_rear_m,
        cog_height_m: t.cog_height_m,
        cg_z_m: t.cg_z_m,
        body_origin_height_m: t.body_origin_height_m,
        body_dims_m: body.map(|(bw, bl, bh)| [bw, bl, bh]),
        tire_shoulder_radius_front_m: spec.tire_shoulder_radius_front_m,
        tire_shoulder_radius_rear_m: spec.tire_shoulder_radius_rear_m,
        steering: SteeringOut {
            max_steer_deg: spec.max_steer_rad.to_degrees(),
            ackermann_factor: spec.ackermann_factor,
        },
        alignment: AlignmentOut {
            camber_front_deg: spec.camber_front_rad.to_degrees(),
            camber_rear_deg: spec.camber_rear_rad.to_degrees(),
        },
        drivetrain: DrivetrainOut {
            layout: drive_str(spec.drive),
            gear_ratios,
            reverse_ratio,
            auto_shift: spec.auto_shift,
            differential: Some(diff_out(&spec.axle_differential)),
            front_differential: spec.front_differential.as_ref().map(diff_out),
            center_differential: spec.center_differential.as_ref().map(diff_out),
        },
        engine: EngineOut {
            idle_rpm: spec.idle_rad_s * 60.0 / std::f32::consts::TAU,
            redline_rpm: spec.redline_rad_s * 60.0 / std::f32::consts::TAU,
            peak_torque_nm: spec.peak_torque_nm,
            torque_curve,
            traction_control: spec.traction_control,
        },
        aero: AeroOut {
            drag_area_m2: spec.drag_area_m2,
            downforce_front_n: spec.downforce_front_n,
            downforce_rear_n: spec.downforce_rear_n,
            downforce_max_n: spec.downforce_max_n,
        },
        suspension: SuspensionOut {
            front: axle_out(&t.front)?,
            rear: axle_out(&t.rear)?,
        },
        tire: TireOut {
            class: tire_class_str(profile.class),
            mu_peak: profile.mu_peak,
            width_m: profile.width_m,
            aspect_ratio: profile.aspect_ratio,
            brush_stiffness_long: profile.brush_stiffness_long,
            brush_stiffness_lat: profile.brush_stiffness_lat,
            relaxation_length_long_m: profile.relaxation_length_long_m,
            relaxation_length_lat_m: profile.relaxation_length_lat_m,
            lat_mu_scale: profile.lat_mu_scale,
            load_sensitivity: profile.load_sensitivity,
            camber_thrust_coeff: profile.camber_thrust_coeff,
            camber_gain: profile.camber_gain,
            spec_note: if profile.spec_note.is_empty() {
                None
            } else {
                Some(profile.spec_note.to_string())
            },
        },
    })
}

// ---------------------------------------------------------------------------
// 对照检查
// ---------------------------------------------------------------------------

fn close(a: f32, b: f32) -> bool {
    let diff = (a - b).abs();
    diff <= 1e-4 * (1.0 + a.abs().max(b.abs()))
}

fn cmp_f32(errs: &mut Vec<String>, name: &str, a: f32, b: f32) {
    if !close(a, b) {
        errs.push(format!(
            "{name}: 旧={a:?} 新={b:?} (diff={:?})",
            (a - b).abs()
        ));
    }
}

fn cmp_vec3(errs: &mut Vec<String>, name: &str, a: Vec3, b: Vec3) {
    cmp_f32(errs, &format!("{name}.x"), a.x, b.x);
    cmp_f32(errs, &format!("{name}.y"), a.y, b.y);
    cmp_f32(errs, &format!("{name}.z"), a.z, b.z);
}

fn cmp_axle(errs: &mut Vec<String>, side: &str, a: &AxleTuning, b: &AxleTuning) {
    cmp_f32(
        errs,
        &format!("{side}.spring_n_per_m"),
        a.spring_n_per_m,
        b.spring_n_per_m,
    );
    cmp_f32(
        errs,
        &format!("{side}.damper_critical_ratio"),
        a.damper_critical_ratio,
        b.damper_critical_ratio,
    );
    cmp_f32(
        errs,
        &format!("{side}.arb_n_per_m"),
        a.arb_n_per_m,
        b.arb_n_per_m,
    );
    cmp_f32(
        errs,
        &format!("{side}.camber_gain_per_m"),
        a.camber_gain_per_m,
        b.camber_gain_per_m,
    );
    cmp_f32(
        errs,
        &format!("{side}.roll_center_m"),
        a.roll_center_m,
        b.roll_center_m,
    );
    cmp_f32(
        errs,
        &format!("{side}.bump_steer_per_m"),
        a.bump_steer_per_m,
        b.bump_steer_per_m,
    );
    cmp_f32(
        errs,
        &format!("{side}.motion_ratio"),
        a.motion_ratio,
        b.motion_ratio,
    );
    cmp_f32(
        errs,
        &format!("{side}.bump_travel_m"),
        a.bump_travel_m,
        b.bump_travel_m,
    );
    cmp_f32(
        errs,
        &format!("{side}.droop_travel_m"),
        a.droop_travel_m,
        b.droop_travel_m,
    );
    cmp_f32(
        errs,
        &format!("{side}.tire_deflection_m"),
        a.tire_deflection_m,
        b.tire_deflection_m,
    );
    if a.topology != b.topology {
        errs.push(format!(
            "{side}.topology: 旧={:?} 新={:?}",
            a.topology, b.topology
        ));
    }
    if a.spring_kind != b.spring_kind {
        errs.push(format!(
            "{side}.spring_kind: 旧={:?} 新={:?}",
            a.spring_kind, b.spring_kind
        ));
    }
    if a.suspension_tier != b.suspension_tier {
        errs.push(format!(
            "{side}.suspension_tier: 旧={:?} 新={:?}",
            a.suspension_tier, b.suspension_tier
        ));
    }
    if a.hardpoint.is_some() || b.hardpoint.is_some() {
        errs.push(format!(
            "{side}.hardpoint: 旧={:?} 新={:?}",
            a.hardpoint.is_some(),
            b.hardpoint.is_some()
        ));
    }
}

fn cmp_drive(a: DriveLayout, b: DriveLayout) -> bool {
    matches!(
        (a, b),
        (DriveLayout::Front, DriveLayout::Front)
            | (DriveLayout::Rear, DriveLayout::Rear)
            | (DriveLayout::All, DriveLayout::All)
    )
}

fn cmp_diff(errs: &mut Vec<String>, name: &str, a: &Differential, b: &Differential) {
    match (a, b) {
        (Differential::Open, Differential::Open) => {}
        (Differential::Locked, Differential::Locked) => {}
        (
            Differential::BiasedLimitedSlip {
                front_bias: ab,
                lock_ratio: al,
                preload_nm: ap,
            },
            Differential::BiasedLimitedSlip {
                front_bias: bb,
                lock_ratio: bl,
                preload_nm: bp,
            },
        ) => {
            cmp_f32(errs, &format!("{name}.front_bias"), *ab, *bb);
            cmp_f32(errs, &format!("{name}.lock_ratio"), *al, *bl);
            cmp_f32(errs, &format!("{name}.preload_nm"), *ap, *bp);
        }
        (
            Differential::LimitedSlip {
                lock_ratio: al,
                preload_nm: ap,
            },
            Differential::LimitedSlip {
                lock_ratio: bl,
                preload_nm: bp,
            },
        ) => {
            cmp_f32(errs, &format!("{name}.lock_ratio"), *al, *bl);
            cmp_f32(errs, &format!("{name}.preload_nm"), *ap, *bp);
        }
        (
            Differential::FixedSplit { front_bias: ab },
            Differential::FixedSplit { front_bias: bb },
        ) => {
            cmp_f32(errs, &format!("{name}.front_bias"), *ab, *bb);
        }
        _ => errs.push(format!("{name}: 变体不一致 旧={a:?} 新={b:?}")),
    }
}

fn compare_old_new(
    old_t: &CarTuning,
    new_t: &CarTuning,
    old_s: &VehicleSpec,
    new_s: &VehicleSpec,
    old_p: &TireProfile,
    new_p: &TireProfile,
    body: Option<(f32, f32, f32)>,
    errs: &mut Vec<String>,
) {
    // --- tuning ---
    if class_str(old_t.class) != class_str(new_t.class) {
        errs.push(format!(
            "tuning.class: 旧={:?} 新={:?}",
            old_t.class, new_t.class
        ));
    }
    for (name, a, b) in [
        ("tuning.mass_kg", old_t.mass_kg, new_t.mass_kg),
        ("tuning.wheelbase_m", old_t.wheelbase_m, new_t.wheelbase_m),
        (
            "tuning.half_track_front_m",
            old_t.half_track_front_m,
            new_t.half_track_front_m,
        ),
        (
            "tuning.half_track_rear_m",
            old_t.half_track_rear_m,
            new_t.half_track_rear_m,
        ),
        (
            "tuning.wheel_radius_front_m",
            old_t.wheel_radius_front_m,
            new_t.wheel_radius_front_m,
        ),
        (
            "tuning.wheel_width_front_m",
            old_t.wheel_width_front_m,
            new_t.wheel_width_front_m,
        ),
        (
            "tuning.wheel_radius_rear_m",
            old_t.wheel_radius_rear_m,
            new_t.wheel_radius_rear_m,
        ),
        (
            "tuning.wheel_width_rear_m",
            old_t.wheel_width_rear_m,
            new_t.wheel_width_rear_m,
        ),
        (
            "tuning.cog_height_m",
            old_t.cog_height_m,
            new_t.cog_height_m,
        ),
        ("tuning.cg_z_m", old_t.cg_z_m, new_t.cg_z_m),
        (
            "tuning.body_origin_height_m",
            old_t.body_origin_height_m,
            new_t.body_origin_height_m,
        ),
    ] {
        cmp_f32(errs, name, a, b);
    }
    let old_az_f = old_t.axle_front_z_m.unwrap_or(old_t.wheelbase_m * 0.5);
    let old_az_r = old_t.axle_rear_z_m.unwrap_or(-old_t.wheelbase_m * 0.5);
    let new_az_f = new_t.axle_front_z_m.unwrap_or(new_t.wheelbase_m * 0.5);
    let new_az_r = new_t.axle_rear_z_m.unwrap_or(-new_t.wheelbase_m * 0.5);
    cmp_f32(errs, "tuning.axle_front_z_m(effective)", old_az_f, new_az_f);
    cmp_f32(errs, "tuning.axle_rear_z_m(effective)", old_az_r, new_az_r);
    if body.is_none() && new_t.cg_z_m != old_t.cg_z_m {
        errs.push("body_dims missing".into());
    }
    cmp_axle(errs, "tuning.front", &old_t.front, &new_t.front);
    cmp_axle(errs, "tuning.rear", &old_t.rear, &new_t.rear);

    // --- spec ---
    for (name, a, b) in [
        ("spec.mass_kg", old_s.mass_kg, new_s.mass_kg),
        ("spec.sprung_kg", old_s.sprung_kg, new_s.sprung_kg),
        ("spec.wheelbase_m", old_s.wheelbase_m, new_s.wheelbase_m),
        (
            "spec.half_track_front_m",
            old_s.half_track_front_m,
            new_s.half_track_front_m,
        ),
        (
            "spec.half_track_rear_m",
            old_s.half_track_rear_m,
            new_s.half_track_rear_m,
        ),
        ("spec.cg_height_m", old_s.cg_height_m, new_s.cg_height_m),
        ("spec.cg_z_m", old_s.cg_z_m, new_s.cg_z_m),
        (
            "spec.body_origin_height_m",
            old_s.body_origin_height_m,
            new_s.body_origin_height_m,
        ),
        (
            "spec.wheel_radius_front_m",
            old_s.wheel_radius_front_m,
            new_s.wheel_radius_front_m,
        ),
        (
            "spec.wheel_radius_rear_m",
            old_s.wheel_radius_rear_m,
            new_s.wheel_radius_rear_m,
        ),
        (
            "spec.spring_front_n_per_m",
            old_s.spring_front_n_per_m,
            new_s.spring_front_n_per_m,
        ),
        (
            "spec.spring_rear_n_per_m",
            old_s.spring_rear_n_per_m,
            new_s.spring_rear_n_per_m,
        ),
        (
            "spec.arb_front_n_per_m",
            old_s.arb_front_n_per_m,
            new_s.arb_front_n_per_m,
        ),
        (
            "spec.arb_rear_n_per_m",
            old_s.arb_rear_n_per_m,
            new_s.arb_rear_n_per_m,
        ),
        (
            "spec.camber_front_rad",
            old_s.camber_front_rad,
            new_s.camber_front_rad,
        ),
        (
            "spec.camber_rear_rad",
            old_s.camber_rear_rad,
            new_s.camber_rear_rad,
        ),
        ("spec.drag_area_m2", old_s.drag_area_m2, new_s.drag_area_m2),
        (
            "spec.downforce_front_n",
            old_s.downforce_front_n,
            new_s.downforce_front_n,
        ),
        (
            "spec.downforce_rear_n",
            old_s.downforce_rear_n,
            new_s.downforce_rear_n,
        ),
        (
            "spec.downforce_max_n",
            old_s.downforce_max_n,
            new_s.downforce_max_n,
        ),
        (
            "spec.max_steer_rad",
            old_s.max_steer_rad,
            new_s.max_steer_rad,
        ),
        (
            "spec.ackermann_factor",
            old_s.ackermann_factor,
            new_s.ackermann_factor,
        ),
        (
            "spec.reverse_ratio_inverse",
            old_s.reverse_ratio_inverse,
            new_s.reverse_ratio_inverse,
        ),
        ("spec.idle_rad_s", old_s.idle_rad_s, new_s.idle_rad_s),
        (
            "spec.redline_rad_s",
            old_s.redline_rad_s,
            new_s.redline_rad_s,
        ),
        (
            "spec.peak_torque_nm",
            old_s.peak_torque_nm,
            new_s.peak_torque_nm,
        ),
        (
            "spec.wheel_mount_height_m",
            old_s.wheel_mount_height_m,
            new_s.wheel_mount_height_m,
        ),
        ("spec.damper_front", old_s.damper_front, new_s.damper_front),
        ("spec.damper_rear", old_s.damper_rear, new_s.damper_rear),
        (
            "spec.roll_center_front",
            old_s.roll_center_front,
            new_s.roll_center_front,
        ),
        (
            "spec.roll_center_rear",
            old_s.roll_center_rear,
            new_s.roll_center_rear,
        ),
        (
            "spec.bump_steer_per_m",
            old_s.bump_steer_per_m,
            new_s.bump_steer_per_m,
        ),
        (
            "spec.wheel_width_front_m",
            old_s.wheel_width_front_m,
            new_s.wheel_width_front_m,
        ),
        (
            "spec.wheel_width_rear_m",
            old_s.wheel_width_rear_m,
            new_s.wheel_width_rear_m,
        ),
        (
            "spec.tire_shoulder_radius_front_m",
            old_s.tire_shoulder_radius_front_m,
            new_s.tire_shoulder_radius_front_m,
        ),
        (
            "spec.tire_shoulder_radius_rear_m",
            old_s.tire_shoulder_radius_rear_m,
            new_s.tire_shoulder_radius_rear_m,
        ),
        (
            "spec.traction_control(0/1)",
            old_s.traction_control as u8 as f32,
            new_s.traction_control as u8 as f32,
        ),
    ] {
        cmp_f32(errs, name, a, b);
    }
    if old_s.auto_shift != new_s.auto_shift {
        errs.push(format!(
            "spec.auto_shift: 旧={} 新={}",
            old_s.auto_shift, new_s.auto_shift
        ));
    }
    if !cmp_drive(old_s.drive, new_s.drive) {
        errs.push(format!(
            "spec.drive: 旧={:?} 新={:?}",
            old_s.drive, new_s.drive
        ));
    }
    cmp_diff(
        errs,
        "spec.axle_differential",
        &old_s.axle_differential,
        &new_s.axle_differential,
    );
    if old_s.front_differential != new_s.front_differential {
        errs.push(format!(
            "spec.front_differential: 旧={:?} 新={:?}",
            old_s.front_differential, new_s.front_differential
        ));
    }
    match (&old_s.center_differential, &new_s.center_differential) {
        (None, None) => {}
        (Some(a), Some(b)) => cmp_diff(errs, "spec.center_differential", a, b),
        _ => errs.push(format!(
            "spec.center_differential: 旧={:?} 新={:?}",
            old_s.center_differential, new_s.center_differential
        )),
    }
    if old_s.gear_ratios.len() != new_s.gear_ratios.len() {
        errs.push(format!(
            "spec.gear_ratios.len: 旧={} 新={}",
            old_s.gear_ratios.len(),
            new_s.gear_ratios.len()
        ));
    } else {
        for i in 0..old_s.gear_ratios.len() {
            cmp_f32(
                errs,
                &format!("spec.gear_ratios[{i}]"),
                old_s.gear_ratios[i],
                new_s.gear_ratios[i],
            );
        }
    }
    if old_s.torque_shape.len() != new_s.torque_shape.len() {
        errs.push(format!(
            "spec.torque_shape.len: 旧={} 新={}",
            old_s.torque_shape.len(),
            new_s.torque_shape.len()
        ));
    } else {
        for i in 0..old_s.torque_shape.len() {
            cmp_f32(
                errs,
                &format!("spec.torque_shape[{i}]"),
                old_s.torque_shape[i],
                new_s.torque_shape[i],
            );
        }
    }
    for i in 0..4 {
        cmp_vec3(
            errs,
            &format!("spec.wheel_positions[{i}]"),
            old_s.wheel_positions[i],
            new_s.wheel_positions[i],
        );
        cmp_f32(
            errs,
            &format!("spec.susp_rest_len[{i}]"),
            old_s.susp_rest_len[i],
            new_s.susp_rest_len[i],
        );
    }
    cmp_vec3(errs, "spec.inertia", old_s.inertia, new_s.inertia);
    cmp_vec3(
        errs,
        "spec.chassis_half_extents",
        old_s.chassis_half_extents,
        new_s.chassis_half_extents,
    );
    cmp_vec3(
        errs,
        "spec.chassis_center_local",
        old_s.chassis_center_local,
        new_s.chassis_center_local,
    );

    // --- tire profile ---
    for (name, a, b) in [
        ("tire.radius_m", old_p.radius_m, new_p.radius_m),
        ("tire.width_m", old_p.width_m, new_p.width_m),
        ("tire.aspect_ratio", old_p.aspect_ratio, new_p.aspect_ratio),
        ("tire.mu_peak", old_p.mu_peak, new_p.mu_peak),
        (
            "tire.brush_stiffness_long",
            old_p.brush_stiffness_long,
            new_p.brush_stiffness_long,
        ),
        (
            "tire.brush_stiffness_lat",
            old_p.brush_stiffness_lat,
            new_p.brush_stiffness_lat,
        ),
        (
            "tire.relaxation_length_long_m",
            old_p.relaxation_length_long_m,
            new_p.relaxation_length_long_m,
        ),
        (
            "tire.relaxation_length_lat_m",
            old_p.relaxation_length_lat_m,
            new_p.relaxation_length_lat_m,
        ),
        ("tire.lat_mu_scale", old_p.lat_mu_scale, new_p.lat_mu_scale),
        (
            "tire.load_sensitivity",
            old_p.load_sensitivity,
            new_p.load_sensitivity,
        ),
        (
            "tire.camber_thrust_coeff",
            old_p.camber_thrust_coeff,
            new_p.camber_thrust_coeff,
        ),
        ("tire.camber_gain", old_p.camber_gain, new_p.camber_gain),
    ] {
        cmp_f32(errs, name, a, b);
    }
    if old_p.class != new_p.class {
        errs.push(format!(
            "tire.class: 旧={:?} 新={:?}",
            old_p.class, new_p.class
        ));
    }
    if old_p.spec_note != new_p.spec_note {
        errs.push(format!(
            "tire.spec_note: 旧={:?} 新={:?}",
            old_p.spec_note, new_p.spec_note
        ));
    }
}

// ---------------------------------------------------------------------------
// 主流程
// ---------------------------------------------------------------------------

fn sanitize_id(raw: &str, used: &mut HashMap<String, usize>) -> String {
    let mut base: String = raw
        .chars()
        .map(|c| {
            if c.is_ascii_alphanumeric() || c == '_' || c == '-' {
                c
            } else {
                '_'
            }
        })
        .collect();
    if base.is_empty() {
        base.push_str("item");
    }
    let n = used.entry(base.clone()).or_insert(0);
    *n += 1;
    if *n == 1 { base } else { format!("{base}_{n}") }
}

fn write_toml<T: Serialize>(path: &Path, value: &T) -> Result<(), String> {
    let text = toml::to_string_pretty(value)
        .map_err(|e| format!("{}: toml 序列化失败: {e}", path.display()))?;
    fs::write(path, text).map_err(|e| format!("{}: 写入失败: {e}", path.display()))
}

fn main() {
    let mut assets_dir: Option<PathBuf> = None;
    let mut out_dir: PathBuf = PathBuf::from("packs/rd3");
    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--assets" => {
                assets_dir = Some(PathBuf::from(args.next().unwrap_or_else(|| {
                    eprintln!("--assets 需要参数");
                    std::process::exit(2);
                })));
            }
            "--out" => {
                out_dir = PathBuf::from(args.next().unwrap_or_else(|| {
                    eprintln!("--out 需要参数");
                    std::process::exit(2);
                }));
            }
            "-h" | "--help" => {
                println!("用法: rd3-pack-export [--assets <baked 资产目录>] [--out <包目录>]");
                println!("默认 --assets 由 RD3_ASSETS / 常规路径自动发现，默认 --out packs/rd3");
                return;
            }
            other => {
                eprintln!("未知参数: {other}");
                std::process::exit(2);
            }
        }
    }
    if let Err(e) = run(assets_dir.as_deref(), &out_dir) {
        eprintln!("错误: {e}");
        std::process::exit(1);
    }
}

fn run(assets_dir: Option<&Path>, out_dir: &Path) -> Result<(), String> {
    if out_dir.as_os_str().is_empty() || out_dir == Path::new("/") {
        return Err("拒绝把包写到空路径或根目录".into());
    }
    let assets = match assets_dir {
        Some(dir) => AssetRoot::new(dir.to_path_buf()),
        None => AssetRoot::from_env(),
    };
    let top = assets
        .top()
        .map_err(|e| format!("读取资产总清单失败: {e}"))?;
    eprintln!(
        "源资产: {} ({} 车 / {} 赛道) → 输出 {}",
        assets.root().display(),
        top.cars.len(),
        top.tracks.len(),
        out_dir.display()
    );

    if out_dir.exists() {
        fs::remove_dir_all(out_dir)
            .map_err(|e| format!("清理旧输出 {} 失败: {e}", out_dir.display()))?;
    }
    for sub in ["cars", "tracks"] {
        fs::create_dir_all(out_dir.join(sub))
            .map_err(|e| format!("创建 {} 失败: {e}", out_dir.join(sub).display()))?;
    }

    // 先把条目定好（含 sanitize 后的唯一 id），写 pack.toml。
    let mut used_cars: HashMap<String, usize> = HashMap::new();
    let car_pairs: Vec<(String, String)> = top
        .cars
        .iter()
        .map(|c| (sanitize_id(&c.car_id, &mut used_cars), c.car_id.clone()))
        .collect();
    let mut used_tracks: HashMap<String, usize> = HashMap::new();
    let track_pairs: Vec<(String, &rd3_vehicle_data::assets::TrackEntry)> = top
        .tracks
        .iter()
        .map(|t| (sanitize_id(&t.track_key, &mut used_tracks), t))
        .collect();

    let pack_out = PackOut {
        schema_version: 1,
        id: PACK_ID.to_string(),
        name: PACK_NAME.to_string(),
        description: PACK_DESCRIPTION.to_string(),
        cars: car_pairs
            .iter()
            .map(|(id, _)| EntryOut { id: id.clone() })
            .collect(),
        tracks: track_pairs
            .iter()
            .map(|(id, _)| EntryOut { id: id.clone() })
            .collect(),
    };
    write_toml(&out_dir.join("pack.toml"), &pack_out)?;
    let readme = format!(
        "# RD3 Baked Asset Pack\n\n\
由 `rd3-pack-export` 从旧版 baked 资产生成，共 {} 台车、{} 条赛道。\n\n\
包含：\n\
- `cars/<id>/car.toml`：从 baked 车辆数据 + 轮几何解析出的完整中性车辆描述（含悬挂覆盖、\
  轮胎形状、发动机扭矩曲线、差速器、气动等）。\n\
- `tracks/<id>/collision.obj` + `surfaces.json` + `track.toml`：赛道碰撞网格与路面表；\n\
  未包含视觉 GLB/纹理。\n\n\
原赛道 key 里的 `/`（如 `ade1/sun`）按标准 id 规则替换为 `_`（`ade1_sun`）；\n\
车/赛道 id 只使用 `[A-Za-z0-9_-]`。\n\n\
重新生成：\n\n\
```sh\n\
cargo run -p rd3-vehicle-data --bin rd3_pack_export -- \\\n  --assets <baked 资产目录> --out packs/rd3\n\
```\n\n\
生成过程中会用 `PackRoot` 重新解析每个 `car.toml`/`track.toml`，把新旧解析结果逐字段\n\
对照，并加载全部赛道碰撞网格；任何差异都会使转换失败。schema 说明见\n\
[`packs/demo/README.md`](../demo/README.md)。\n",
        car_pairs.len(),
        track_pairs.len()
    );
    fs::write(out_dir.join("README.md"), readme)
        .map_err(|e| format!("写入 {} 失败: {e}", out_dir.join("README.md").display()))?;

    // 包根先打开（只读 pack.toml），逐车转换后立刻校验。
    let pack = PackRoot::open(out_dir).map_err(|e| format!("打开刚生成的 pack.toml 失败: {e}"))?;
    let mut problems: Vec<String> = Vec::new();
    let mut converted_cars = 0usize;

    for (pack_id, orig_id) in &car_pairs {
        let car_dir = out_dir.join("cars").join(pack_id);
        fs::create_dir_all(&car_dir)
            .map_err(|e| format!("创建 {} 失败: {e}", car_dir.display()))?;

        let result = (|| -> Result<(), String> {
            let car = assets
                .car(orig_id)
                .map_err(|e| format!("读取车 {orig_id} 原始数据失败: {e}"))?;
            let wheel = assets
                .wheel_geometry(orig_id)
                .map_err(|e| format!("读取车 {orig_id} 轮几何失败: {e}"))?;
            let dims = assets
                .body_dims(orig_id)
                .map_err(|e| format!("读取车 {orig_id} 车身尺寸失败: {e}"))?;
            let axle_z = assets
                .axle_z_positions(orig_id)
                .map_err(|e| format!("读取车 {orig_id} 轴位失败: {e}"))?;

            let tuning = rd3_vehicle_data::tuning::derive_with_body(
                &car,
                wheel.clone(),
                dims.map(|d| d.0),
                axle_z,
                dims,
            );
            let (old_spec, old_profile) =
                resolve_vehicle_spec_and_profile(&car, wheel, dims.map(|d| d.0), axle_z, dims);
            let out = car_out(orig_id, &tuning, &old_spec, &old_profile, dims)
                .map_err(|e| format!("{orig_id}: {e}"))?;
            // 名字用资产里的真实车型名（若有），便于阅读；id 仍是 pack_id。
            let mut out = out;
            if let Some(model) = car.model_name() {
                let model = model.trim();
                if !model.is_empty() {
                    out.name = Some(model.to_string());
                }
            }
            write_toml(&car_dir.join("car.toml"), &out)?;

            let (new_spec, new_profile) = pack
                .car_spec(pack_id)
                .map_err(|e| format!("{pack_id}: 包解析失败: {e}"))?;
            let new_tuning = pack
                .car_tuning(pack_id)
                .map_err(|e| format!("{pack_id}: 包 tuning 解析失败: {e}"))?;
            // car_spec 重建时再次走 derive_with_body；这里的 new_tuning 即为从
            // car.toml 显式覆盖后的结果，可直接与旧 tuning 对照。
            let mut errs = Vec::new();
            compare_old_new(
                &tuning,
                &new_tuning,
                &old_spec,
                &new_spec,
                &old_profile,
                &new_profile,
                dims,
                &mut errs,
            );
            if !errs.is_empty() {
                return Err(format!(
                    "{orig_id}: 与旧解析结果有 {} 处差异:\n  {}",
                    errs.len(),
                    errs.join("\n  ")
                ));
            }
            Ok(())
        })();

        match result {
            Ok(()) => converted_cars += 1,
            Err(e) => {
                problems.push(e);
                eprintln!("[车] 有问题: {orig_id}");
            }
        }
    }
    eprintln!("车转换完成: {converted_cars}/{}", car_pairs.len());

    // 赛道：复制 collision.obj + surface-map.json，写 track.toml。
    let surface_src = assets.path("data/surface-map.json");
    if !surface_src.is_file() {
        return Err(format!("缺少路面表 {}", surface_src.display()));
    }
    let mut converted_tracks = 0usize;
    for (pack_id, entry) in &track_pairs {
        let res = (|| -> Result<(), String> {
            let manifest_path = assets.path(&entry.manifest);
            let src_dir = manifest_path
                .parent()
                .ok_or_else(|| format!("赛道 {} manifest 没有父目录", entry.track_key))?;
            let collision_src = src_dir.join("collision.obj");
            if !collision_src.is_file() {
                return Err(format!(
                    "赛道 {} 缺少 {}",
                    entry.track_key,
                    collision_src.display()
                ));
            }
            let dst_dir = out_dir.join("tracks").join(pack_id);
            fs::create_dir_all(&dst_dir)
                .map_err(|e| format!("创建 {} 失败: {e}", dst_dir.display()))?;
            fs::copy(&collision_src, dst_dir.join("collision.obj"))
                .map_err(|e| format!("复制 {} 失败: {e}", collision_src.display()))?;
            fs::copy(&surface_src, dst_dir.join("surfaces.json"))
                .map_err(|e| format!("复制 {} 失败: {e}", surface_src.display()))?;
            let track_out = TrackOut {
                name: entry.track_key.clone(),
                collision_obj: "collision.obj".to_string(),
                surfaces: "surfaces.json".to_string(),
            };
            write_toml(&dst_dir.join("track.toml"), &track_out)?;

            pack.track(pack_id).map_err(|e| {
                format!(
                    "赛道 {} (pack id {pack_id}): 包加载失败: {e}",
                    entry.track_key
                )
            })?;
            Ok(())
        })();
        match res {
            Ok(()) => converted_tracks += 1,
            Err(e) => {
                problems.push(e);
                eprintln!("[赛道] 有问题: {}", entry.track_key);
            }
        }
    }
    eprintln!("赛道转换完成: {converted_tracks}/{}", track_pairs.len());

    if problems.is_empty() {
        eprintln!("转换完成并通过全部对照校验: {}", out_dir.display());
        Ok(())
    } else {
        let preview: Vec<String> = problems.iter().take(12).cloned().collect();
        Err(format!(
            "转换存在 {} 处问题，详情（最多显示前 12 条）:\n{}",
            problems.len(),
            preview.join("\n\n")
        ))
    }
}
