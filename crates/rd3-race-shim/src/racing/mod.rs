//! 比赛层：走线、速度规划、计圈、覆盖率、重置与驾驶会话。
//!
//! 比赛层只通过 [`RaceWorld`]（物理的 [`rd3_sim::sim::SurfaceProbe`] 加路面名称）
//! 访问世界，不依赖 Bevy，也不读取资产文件。固定 1 kHz 物理子步、输入模式、
//! 重置、计圈和覆盖率都由 [`DriveSession`] 统一执行；渲染侧只负责输入采样与显示。
//! 车辆通过 [`SimVehicle`] 最小契约接入，默认实现为 `rd3_sim::sim::Vehicle`。

mod coverage;
mod field;
mod lap;
mod pursuit;
mod session;
mod start;
mod vehicle;

pub use coverage::RoadCoverage;
pub use field::{DriverProfile, RaceConfig, RaceField, RacePhase, RaceUpdate, Racer, Standing};
pub use lap::{LapCompleted, LapTimer, format_lap};
pub use pursuit::{Autopilot, PilotOutput, TrafficVehicle};
pub use session::{DriveMode, DriveSession, SessionTelemetry, SessionUpdate};
pub use start::find_track_start;
pub use vehicle::SimVehicle;

use rd3_sim::sim::{FlatGround, SurfaceProbe};
use rd3_vehicle_data::assets::TrackData;

/// 供比赛层使用的世界接口：物理查询加可读的路面名称。
pub trait RaceWorld: SurfaceProbe {
    fn surface_name(&self, index: u8) -> &str;
    /// 该路面是否算赛道主路面（不再按名字 `TARMAC` 硬编码）。
    fn is_track_surface(&self, index: u8) -> bool;
}

impl RaceWorld for TrackData {
    fn surface_name(&self, index: u8) -> &str {
        self.surfaces.name(index)
    }
    fn is_track_surface(&self, index: u8) -> bool {
        self.surfaces.is_track_surface(index)
    }
}

impl RaceWorld for FlatGround {
    fn surface_name(&self, index: u8) -> &str {
        if index == 0 { "TARMAC" } else { "SURFACE" }
    }
    fn is_track_surface(&self, index: u8) -> bool {
        index == 0
    }
}
