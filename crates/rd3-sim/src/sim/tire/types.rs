//! 轮胎坐标系下的整轮输入与切向力。

use glam::Vec3;

/// 台架指定的轮速、接地速度和载荷。
#[derive(Clone, Copy, Debug, Default)]
pub struct TireInput {
    /// 轮胎中心纵向速度（m/s，前进为正）
    pub v_long: f32,
    /// 轮胎中心侧向速度（m/s，右为正）
    pub v_lat: f32,
    /// 轮面线速度 ω·R（m/s，前进为正）
    pub wheel_surface_speed: f32,
    /// 法向载荷（N）
    pub fz: f32,
    /// 路面 × 温度等表面附着倍率（不含轮胎 mu_peak）
    pub surface_mu_scale: f32,
    /// 外倾角（rad，正 = 顶部向右倾，车辆约定）
    pub camber_rad: f32,
}

/// 一次轮胎力的结果。
#[derive(Debug, Clone, Copy, Default)]
pub struct TireForce {
    /// 轮胎坐标系纵向力（N，正为前进方向）
    pub fx: f32,
    /// 轮胎坐标系侧向力（N，正为 +右）
    pub fy: f32,
    /// 回正力矩（N·m），由局部力矩 Σ x·Fy 积分得到。
    pub mz: f32,
    /// 滑动占比 0..1（1 = 完全滑移）。用于轮胎烟/痕迹/尖叫。
    pub slide_ratio: f32,
    /// 归一化滑移大小 `φ`
    pub phi: f32,
    /// 带符号气动拖距（m），有侧向力时为 -Mz/Fy。
    pub trail_m: f32,
}

/// 接触力局部坐标到世界坐标的约定：`fwd`/`right` 必须已归一化。
#[inline]
pub(crate) fn force_to_world(force: &TireForce, fwd: Vec3, right: Vec3) -> Vec3 {
    fwd * force.fx + right * force.fy
}
