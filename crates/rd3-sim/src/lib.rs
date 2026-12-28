//! `rd3-sim` — 独立的车辆动力学叶子库。
//!
//! 只依赖 `glam` / `parry3d` / `serde`，不读资产、不读配置、不认识比赛层。
//! 输入是已解析的 [`sim::VehicleSpec`] 与 [`sim::SurfaceProbe`] 世界接口。

pub mod sim;
pub mod tire_profile;
