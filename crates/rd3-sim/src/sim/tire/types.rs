//! 轮胎各维度模型共享的输入、输出与状态类型。
//!
//! 这些结构只描述**数据契约**，不包含求解逻辑；各维度模块只消费/返回这里的
//! 类型，不互相依赖对方的内部实现。

use glam::Vec3;

/// 深滑移归一化滑移上限（径向限制）。
pub(crate) const PHI_CAP: f32 = 4.0;

/// 接触印迹沿滚动方向的固定离散单元数（8–12，固定数组无堆分配）。
pub const FOOTPRINT_NX: usize = 10;

/// 轮胎的输入（一次稳态/解析力计算所需的全部量）。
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

/// 单点/胎体集总胎面切向变形状态（刷毛挠度，m，`[long, lat]`）。
#[derive(Clone, Copy, Debug, Default)]
pub struct TirePatchState {
    pub u: [f32; 2],
}

/// 一个横向接触截面的分布式印迹状态（沿滚动方向固定 `FOOTPRINT_NX` 站）。
///
/// SoA：纵向/侧向挠度各一条连续数组，整体 `Copy`，无堆分配。
#[derive(Clone, Copy, Debug, Default)]
pub struct FootprintSliceState {
    pub u_long: [f32; FOOTPRINT_NX],
    pub u_lat: [f32; FOOTPRINT_NX],
}

impl FootprintSliceState {
    pub fn clear(&mut self) {
        self.u_long = [0.0; FOOTPRINT_NX];
        self.u_lat = [0.0; FOOTPRINT_NX];
    }

    /// 诊断用平均挠度（m）：沿印迹对已投影的刷毛挠度取算术平均。
    pub fn mean_deflection(&self) -> [f32; 2] {
        let inv = 1.0 / FOOTPRINT_NX as f32;
        let mut ux = 0.0f32;
        let mut uy = 0.0f32;
        for i in 0..FOOTPRINT_NX {
            ux += self.u_long[i];
            uy += self.u_lat[i];
        }
        [ux * inv, uy * inv]
    }
}

/// 一个横向接触截面的分布式印迹输入。
#[derive(Clone, Copy, Debug, Default)]
pub struct FootprintInput {
    /// 该截面接触中心处的轮胎纵向速度（m/s，前进为正）。
    pub v_long: f32,
    /// 该截面接触中心处的轮胎侧向速度（m/s，右为正）。
    pub v_lat: f32,
    /// 沿滚动方向 `d(v_lat)/dx = ω·n`（1/s），用于 turn-slip 分布。
    pub v_lat_grad: f32,
    /// 轮面线速度 ω·R（m/s，前进为正）。
    pub wheel_surface_speed: f32,
    /// 整轮法向载荷（N）：用于载荷敏感 μ 与接触印迹半长。
    pub fz_total: f32,
    /// 该横向截面的法向载荷（N）：局部压力分布与摩擦上限按它缩放。
    pub fz_slice: f32,
    /// 路面 × 胎温附着倍率（不含轮胎 `mu_peak`）。
    pub surface_mu_scale: f32,
    /// 外倾角（rad，车辆约定）。
    pub camber_rad: f32,
}

impl From<TireInput> for FootprintInput {
    fn from(input: TireInput) -> Self {
        Self {
            v_long: input.v_long,
            v_lat: input.v_lat,
            v_lat_grad: 0.0,
            wheel_surface_speed: input.wheel_surface_speed,
            fz_total: input.fz,
            fz_slice: input.fz,
            surface_mu_scale: input.surface_mu_scale,
            camber_rad: input.camber_rad,
        }
    }
}

/// 一次步进的结果。
#[derive(Clone, Copy, Debug, Default)]
pub struct TireResponse {
    pub force: TireForce,
    /// dFx/d(归一化纵向滑移 sx)，供车轮隐式更新用。
    pub dfx_ds: f32,
}

/// 一次轮胎力的结果。
#[derive(Debug, Clone, Copy, Default)]
pub struct TireForce {
    /// 轮胎坐标系纵向力（N，正为前进方向）
    pub fx: f32,
    /// 轮胎坐标系侧向力（N，正为 +右）
    pub fy: f32,
    /// 回正力矩（N·m）。解析稳态 oracle 用 `-F_y·trail`；分布式印迹分支
    /// 直接由局部力求 `M_z = Σ x·F_y` 得到，可衰减/过零/反向。
    pub mz: f32,
    /// 滑动占比 0..1（1 = 完全滑移）。用于轮胎烟/痕迹/尖叫。
    pub slide_ratio: f32,
    /// 归一化滑移大小 `φ`
    pub phi: f32,
    /// 气动拖距的几何力臂（m）。解析 `force_from_normalized_slip` 用截断非负
    /// `trail(α)`（`Mz = -Fy·trail`）；分布式 `step_footprint_slice` 返回带符号
    /// `-Mz/Fy`，随印迹纵向压力/滑移分布可衰减、过零甚至为负。
    pub trail_m: f32,
}

/// 接触力局部坐标到世界坐标的约定：`fwd`/`right` 必须已归一化。
#[inline]
pub(crate) fn force_to_world(force: &TireForce, fwd: Vec3, right: Vec3) -> Vec3 {
    fwd * force.fx + right * force.fy
}
