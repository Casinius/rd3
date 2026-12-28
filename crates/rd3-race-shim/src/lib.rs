//! `rd3-race-shim` — 比赛层：中心线、走线/速度规划、计圈、覆盖率与多车会话。
//!
//! 只依赖 `rd3-sim`（通过 [`racing::SimVehicle`] 契约访问车辆）与
//! `rd3-vehicle-data`（赛道资产与 `TrackData`），不依赖 `rd3-core` 或渲染层。

pub mod centerline;
pub mod racing;

pub use racing::SimVehicle;
