//! `rd3-core` — 与渲染无关的仿真内核。
//!
//! 三层职责，彼此不依赖 Bevy：
//!
//! 1. [`assets`]：读 `decompiled/manifest.json`、赛道清单、`collision.obj`、`surface-map.json`、车辆技术数据。
//! 2. [`geom`]：对碰撞三角网格建 BVH，提供射线查询（车轮接触点、地面高度、赛道边界）。
//! 3. [`sim`]：定步长车辆动力学与遥测。`sim` 只通过 [`sim::SurfaceProbe`] 访问世界，
//!    因此可以脱离任何资产、用一块平板做单元测试。
//!
//! 约定：坐标 Y-up、单位米、右手系；车轮顺序恒为 `[FL, FR, RL, RR]`。

pub mod assets;
pub mod centerline;
pub mod geom;
pub mod racing;
pub mod sim;
pub mod telemetry;
pub mod tire_profile;
pub mod tuning;
pub mod vehicle_config;

pub use assets::{
    AssetError, AssetRoot, AxleGeometry, CarData, CollisionMesh, EngineCurve, Mech, MechFile,
    Surface, SurfaceGroup, SurfaceTable, TopManifest, TrackData, TrackManifest, WheelGeometry,
    WheelGroup, WheelSplit, axle_z_positions, body_dims, body_half_width,
};
pub use geom::{Bvh, Hit};
pub use sim::{SurfaceProbe, SurfaceProps, Vehicle, VehicleInput, VehicleState, WheelState};
pub use tire_profile::{TireClass, TireProfile, TireSource, build_profile};
pub use tuning::{
    AxleTopology, AxleTuning, CarClass, CarTuning, FieldSource, Provenance, SpringKind, derive,
};
