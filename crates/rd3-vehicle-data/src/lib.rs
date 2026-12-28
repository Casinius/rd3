//! `rd3-vehicle-data` — 资产、几何、标定与解析层。
//!
//! 持有 `assets` / `geom` / `tuning` / `tire_profile` / `vehicle_config`
//! 以及把资产数据解析为仿真层 [`rd3_sim::sim::VehicleSpec`] 的所有逻辑。

pub mod assets;
pub mod geom;
pub mod pack;
pub mod resolve;
pub mod tuning;
pub mod vehicle_config;

pub mod tire_profile;

// Internal shorthand for data-layer modules that query sim-owned types; not part of the public API.
use rd3_sim::sim;

pub use resolve::{
    ResolvedVehicleSpec, SpecInputs, assemble_vehicle_spec, params_from_car, params_from_car_full,
    params_from_car_with_wheel, resolve_vehicle_spec, resolve_vehicle_spec_and_profile, vehicle,
    vehicle_from_car, vehicle_with_wheel, vehicle_with_wheel_and_body,
};
