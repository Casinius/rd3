//! 逐车扭矩/后驱起步打滑诊断。
//!
//! `cargo run --release -p rd3-core --example torque_probe`
//! 可选参数是 car_id，只打印一台车。
//!
//! 这里算的是**一档满油、静载、无载荷转移**的轮上力与驱动轴 μFz 之比。
//! `ratio > 1` 表示按当前数据后轮应该打滑；它不替代实车 0-100，但能快速抓出
//! “高扭矩后驱车却完全不打滑”这类量级错误。

use rd3_core::{
    assets::AssetRoot,
    sim::{BrushTire, CarParams, DriveLayout},
    tire_profile::build_profile,
};

const GRAVITY: f32 = 9.81;
const DRIVETRAIN_EFFICIENCY: f32 = 0.9;

fn main() {
    let root = AssetRoot::from_env();
    let top = root.top().expect("manifest");
    let filter = std::env::args().nth(1);

    println!(
        "{:<6} {:<5} {:>7} {:>8} {:>7} {:>9} {:>10} {:>8} {:>6}",
        "car", "drive", "mass", "torque", "gear1", "T/wheel", "F_total", "grip", "ratio"
    );

    let mut rows = Vec::new();
    for entry in &top.cars {
        if filter.as_deref().is_some_and(|want| entry.car_id != want) {
            continue;
        }
        let car = root.car(&entry.car_id).expect("car");
        let params = rd3_core::support::params_from_car(&car);
        let mut profile = build_profile(&entry.car_id, None);
        if car.curve.is_some() {
            rd3_core::assets::prototype::apply_tire(&mut profile, &entry.car_id);
        }
        let nominal = params.mass_kg * GRAVITY / 4.0;
        let tire = BrushTire::new(profile, nominal);

        let (axle_load, driven, axle_wheel) = match params.drive {
            DriveLayout::Front => (axle_load(&params, 0), 2.0, 0),
            DriveLayout::Rear => (axle_load(&params, 1), 2.0, 2),
            DriveLayout::All => (params.mass_kg * GRAVITY, 4.0, 0),
        };
        let gear_inverse = params
            .gear_ratios
            .first()
            .copied()
            .unwrap_or(0.09)
            .max(1e-4);
        let reduction = 1.0 / gear_inverse;
        let wheel_torque = params.peak_torque_nm * reduction * DRIVETRAIN_EFFICIENCY / driven;
        let radius = params.wheel_radius(axle_wheel).max(0.05);
        let force_total = wheel_torque * driven / radius;
        let mu = tire.mu_for_load(axle_load);
        let grip = mu * axle_load;
        let ratio = force_total / grip.max(1.0);

        let drive = match params.drive {
            DriveLayout::Front => "FWD",
            DriveLayout::Rear => "RWD",
            DriveLayout::All => "AWD",
        };
        rows.push((
            entry.car_id.clone(),
            drive,
            params.mass_kg,
            params.peak_torque_nm,
            gear_inverse,
            wheel_torque,
            force_total,
            grip,
            ratio,
        ));
    }

    rows.sort_by(|a, b| b.8.total_cmp(&a.8));
    for r in rows {
        println!(
            "{:<6} {:<5} {:>7.0} {:>8.0} {:>7.3} {:>9.0} {:>10.0} {:>8.0} {:>6.2}{}",
            r.0,
            r.1,
            r.2,
            r.3,
            r.4,
            r.5,
            r.6,
            r.7,
            r.8,
            if r.8 > 1.0 { "  SPIN" } else { "" }
        );
    }
}

fn axle_load(params: &CarParams, axle: usize) -> f32 {
    let a = &params.axles[axle];
    // preload_n / unsprung_kg 是每轮的；一根轴有两轮。
    2.0 * (a.preload_n + a.unsprung_kg * GRAVITY)
}
