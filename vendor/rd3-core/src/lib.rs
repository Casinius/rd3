//! `rd3-core` — 兼容门面与比赛/遥测层。
//!
//! 仿真内核已拆到独立叶子库 `rd3-sim`，资产/几何/标定/解析在 `rd3-vehicle-data`，
//! 比赛层（`centerline`/`racing`）在 `rd3-race-shim`。
//! 本 crate 保留旧模块路径（[`sim`]、[`assets`]、[`geom`]、[`tuning`]、[`tire_profile`]、
//! [`vehicle_config`]、[`centerline`]、[`racing`]）并承载 `telemetry` 与 `rd3-probe`。

pub mod assets {
    pub use rd3_vehicle_data::assets::*;
}
pub mod centerline {
    pub use rd3_race_shim::centerline::*;
}
pub mod geom {
    pub use rd3_vehicle_data::geom::*;
}
pub mod racing {
    pub use rd3_race_shim::racing::*;
}
pub mod pack {
    pub use rd3_vehicle_data::pack::*;
}
pub mod sim {
    /// 旧类型名兼容别名（新名 [`VehicleSpec`](rd3_sim::sim::VehicleSpec)）。
    pub use rd3_sim::sim::VehicleSpec as CarParams;
    pub use rd3_sim::sim::*;
}
pub mod support {
    //! 数据层构造入口（资产 → 车辆/规格）。
    //!
    //! 旧 `CarParams` 构造名迁移：`from_car` → [`params_from_car`]，
    //! `from_car_with_wheel` → [`params_from_car_with_wheel`]，
    //! `from_car_full` → [`params_from_car_full`] / [`resolve_vehicle_spec`]。
    pub use rd3_vehicle_data::resolve::{
        ResolvedVehicleSpec, params_from_car, params_from_car_full, params_from_car_with_wheel,
        resolve_vehicle_spec, vehicle, vehicle_from_car, vehicle_with_wheel,
        vehicle_with_wheel_and_body,
    };
}
pub mod telemetry;
pub mod tire_profile {
    pub use rd3_vehicle_data::tire_profile::*;
}
pub mod tuning {
    pub use rd3_vehicle_data::tuning::*;
}
pub mod vehicle_config {
    pub use rd3_vehicle_data::vehicle_config::*;
}

pub use assets::{
    AssetError, AssetRoot, AxleGeometry, CarData, CollisionMesh, EngineCurve, Mech, MechFile,
    Surface, SurfaceGroup, SurfaceTable, TopManifest, TrackData, TrackManifest, WheelGeometry,
    WheelGroup, WheelSplit, axle_z_positions, body_dims, body_half_width,
};
pub use geom::{Bvh, Hit};
pub use pack::{PackError, PackRoot};
pub use sim::{
    SurfaceHit, SurfaceProbe, SurfaceProps, Vehicle, VehicleInput, VehicleSpec, VehicleState,
    WheelState,
};
pub use tire_profile::{TireClass, TireProfile, TireSource, build_profile};
pub use tuning::{
    AxleTopology, AxleTuning, CarClass, CarTuning, FieldSource, Provenance, SpringKind, derive,
};
