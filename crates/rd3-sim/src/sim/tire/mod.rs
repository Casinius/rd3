//! 轮胎模型（`sim::tire`）：按物理维度拆分的刷子轮胎。
//!
//! # 维度与接口
//! * [`types`]：共享输入/输出/状态数据契约（[`TireInput`]、[`TireForce`] 等）。
//! * [`geometry`]：接触几何查询（[`DiscPatch`]/[`DiscHit`]）与载荷相关印迹半长
//!   （[`ContactPatchGeometry`]）。
//! * [`contact`]：法向接触合成（[`resolve_normal_contact`]）与解析切向接触力
//!   （[`ContactForceSolver`]）/统一接触标定（[`contact_scales`]）。
//! * [`carcass`]：胎体垂向结构柔度（[`CarcassVertical`]：弹簧/阻尼/非线性阻尼）。
//! * [`rubber`]：胎面胶料本构（[`TreadRubberConstitutive`]：线弹性刷毛 + 刚度标定）。
//! * [`friction`]：摩擦本构（[`FrictionModel`]：载荷敏感 μ、Stribeck、椭圆、camber）。
//! * [`discretization`]：数值离散（[`FootprintStepper`]：半拉格朗日分布式印迹）。
//! * [`relaxation`]：集总切向松弛（[`RelaxationModel`]：一阶 ODE + PHI_CAP）。
//!
//! 所有维度模块只按接口输入返回结构体；[`BrushTire`] 是组合门面，保持旧
//! `BrushTire` 的公开字段/方法签名与数值行为不变。
//!
//! # 统一低速约定
//! 归一化滑移直接取 `s = u/L`，不再除以速度分母；深滑移由 `PHI_CAP` 径向限幅。
//! 分布式印迹的稳态与解析 `force_from_normalized_slip` 只差 Nx 离散误差。
//! 高速时车辆按 `(2a/v_roll)/dt` 驻留步数（4→8 步 crossfade）切到解析回退。

use glam::Vec3;

use crate::tire_profile::TireProfile;

pub mod carcass;
pub mod contact;
pub mod discretization;
pub mod friction;
pub mod geometry;
pub mod lagrangian;
pub mod load;
pub mod relaxation;
pub mod rotation;
pub mod rubber;
pub mod sls;
pub mod interface;
pub mod point;
pub mod tread;
pub mod types;

pub use carcass::{CarcassSliceLoad, CarcassVertical};
pub use contact::{
    ContactForceSolver, ContactScales, NormalContact, NormalContactSlice, contact_scales,
    resolve_normal_contact,
};
pub use discretization::{FootprintGrid, FootprintStepper, sample_upstream};
pub use friction::FrictionModel;
pub use geometry::{ContactFeature, ContactPatchGeometry, DiscHit, DiscPatch, TireEnvelopeProfile};
pub use load::nominal_load_n;
pub use relaxation::RelaxationModel;
pub use rubber::TreadRubberConstitutive;
#[cfg(test)]
pub(crate) use types::PHI_CAP;
pub use types::{
    FOOTPRINT_NX, FootprintInput, FootprintSliceState, TireForce, TireInput, TirePatchState,
    TireResponse,
};

/// 刷子模型的本体（`sim::tire::BrushTire` 对外门面）。
///
/// 参数直接来自 [`TireProfile`]，所有常数都是可标定的物理量。内部持有各维度
/// 模型：几何、胶料、摩擦、松弛；公开字段保持旧诊断/测试接口稳定。
#[derive(Debug, Clone, Copy)]
pub struct BrushTire {
    pub profile: TireProfile,
    /// 名义单轮载荷（N）。刷毛刚度与载荷敏感都以它为基准。
    pub nominal_fz: f32,
    /// **名义载荷下的参考**接触印迹半长 `a₀`（m）。
    pub contact_half_length_m: f32,
    /// 胎面刷毛刚度（纵向），`c_p`（N/m per m of contact length）。
    pub tread_stiffness_n_per_m2: f32,
    /// 胎面刷毛刚度（侧向）。
    pub tread_stiffness_lat_n_per_m2: f32,
    /// 解析形状的峰值（在 φ∈[0,4] 上扫描得到），使 `μ_peak` 就是实际峰值抓地。
    pub shape_peak: f32,
    /// 纵向峰值所在的归一化滑移 φ（诊断/测试用）。
    pub shape_peak_phi: f32,
    /// 侧向峰值所在的归一化滑移 φ。
    pub shape_peak_phi_lat: f32,

    // ---- 各物理维度模型（接口组合） ----
    geometry: ContactPatchGeometry,
    rubber: TreadRubberConstitutive,
    friction: FrictionModel,
    relaxation: RelaxationModel,
}

impl BrushTire {
    /// 用轮胎档案与**名义单轮载荷**（N）构造刷子模型。
    ///
    /// 与旧实现相同的标定顺序：几何 `a0` → 胶料刷毛刚度 `c_p` → 摩擦形状峰值
    /// 扫描 → 松弛长度钳制。`nominal_fz` 必须与运行时传给 `mu_for_load` /
    /// `contact_half_length_at` / `peak_slip_ratio` 的基准一致。
    pub fn new(profile: TireProfile, nominal_fz: f32) -> Self {
        let nominal_fz = if nominal_fz.is_finite() && nominal_fz > 1.0 {
            nominal_fz
        } else {
            3500.0
        };
        let geometry = ContactPatchGeometry::from_tire_dimensions(
            profile.width_m,
            profile.radius_m,
            nominal_fz,
        );
        let contact_half_length_m = geometry.contact_half_length_m;
        let rubber =
            TreadRubberConstitutive::calibrate(&profile, nominal_fz, contact_half_length_m);
        let friction = FrictionModel::from_profile(&profile, nominal_fz);
        let relaxation = RelaxationModel::from_profile(&profile);
        Self {
            profile,
            nominal_fz,
            contact_half_length_m,
            tread_stiffness_n_per_m2: rubber.stiffness_long_n_per_m2,
            tread_stiffness_lat_n_per_m2: rubber.stiffness_lat_n_per_m2,
            shape_peak: friction.shape_peak,
            shape_peak_phi: friction.shape_peak_phi,
            shape_peak_phi_lat: friction.shape_peak_phi_lat,
            geometry,
            rubber,
            friction,
            relaxation,
        }
    }

    fn contact_solver(&self) -> ContactForceSolver<'_> {
        ContactForceSolver {
            geometry: &self.geometry,
            rubber: &self.rubber,
            friction: &self.friction,
            width_m: self.profile.width_m,
            brush_stiffness_long: self.profile.brush_stiffness_long,
        }
    }

    fn footprint_stepper(&self) -> FootprintStepper<'_> {
        FootprintStepper {
            geometry: &self.geometry,
            rubber: &self.rubber,
            friction: &self.friction,
            width_m: self.profile.width_m,
        }
    }

    /// 纵向松弛长度（m），来自 [`RelaxationModel`]。
    pub fn relax_length_long(&self) -> f32 {
        self.relaxation.relax_length_long()
    }

    /// 侧向松弛长度（m），来自 [`RelaxationModel`]。
    pub fn relax_length_lat(&self) -> f32 {
        self.relaxation.relax_length_lat()
    }

    /// 当前载荷下的接触印迹半长（m），来自 [`ContactPatchGeometry`]。
    pub fn contact_half_length_at(&self, fz: f32) -> f32 {
        self.geometry.half_length_at(fz)
    }

    /// 归一化形状：峰值归一化到 1.0 的 `F/(μ·Fz)`。
    pub fn normalized_shape(&self, phi: f32) -> f32 {
        self.friction.normalized_shape(phi)
    }

    /// 侧向归一化形状（独立峰值/衰减）。
    pub fn normalized_shape_lat(&self, phi: f32) -> f32 {
        self.friction.normalized_shape_lat(phi)
    }

    /// 带 camber 修正的侧向峰值 μ 比例（含 1.2 上限），测试诊断用。
    #[cfg(test)]
    fn lat_mu_with_camber(&self, camber_rad: f32) -> f32 {
        self.friction.lat_mu_with_camber(camber_rad)
    }

    /// 载荷修正后的有效 μ：`μ_eff = μ_peak·(Fz/Fz_nom)^-k`。
    pub fn mu_for_load(&self, fz: f32) -> f32 {
        self.friction.mu_for_load(fz)
    }

    /// 归一化纵/侧滑移上限（`sigma_sl`）与峰值力（测试/诊断兼容入口）。
    fn slip_scales(&self, fz: f32, surface_mu_scale: f32, camber_rad: f32) -> (f32, f32, f32) {
        let scales = self
            .contact_solver()
            .scales(fz, surface_mu_scale, camber_rad);
        (scales.sigma_long, scales.sigma_lat, scales.f_max)
    }

    /// 纵向峰值附着对应的滑移率，供牵引力控制把轮胎稳在峰值附近。
    pub fn peak_slip_ratio(&self, fz: f32) -> f32 {
        self.contact_solver().peak_slip_ratio(fz)
    }

    /// 解析稳态力：由归一化滑移 `(sx, sy)` 计算，接口见
    /// [`ContactForceSolver::force_from_normalized_slip`]。
    pub fn force_from_normalized_slip(
        &self,
        sx: f32,
        sy: f32,
        fz: f32,
        surface_mu_scale: f32,
        camber_rad: f32,
    ) -> TireForce {
        self.contact_solver()
            .force_from_normalized_slip(sx, sy, fz, surface_mu_scale, camber_rad)
    }

    /// 稳态力：由速度直接算归一化滑移（无状态），接口见
    /// [`ContactForceSolver::steady_force`]。
    pub fn steady_force(&self, input: TireInput) -> TireForce {
        self.contact_solver().steady_force(input)
    }

    /// 从已有胎面挠度状态计算当前力与 dFx/dsx（不推进状态）。
    /// 供轮速隐式更新在线性化前取旧状态响应。
    pub fn state_response(&self, state: &TirePatchState, input: TireInput) -> TireResponse {
        if !input.fz.is_finite() || input.fz <= 1.0 {
            return TireResponse::default();
        }
        let l_long = self.relax_length_long();
        let l_lat = self.relax_length_lat();
        let sx = state.u[0] / l_long;
        let sy = state.u[1] / l_lat;
        self.response_from_normalized_slip(sx, sy, input)
    }

    fn response_from_normalized_slip(&self, sx: f32, sy: f32, input: TireInput) -> TireResponse {
        self.contact_solver()
            .response_from_normalized_slip(sx, sy, input)
    }

    /// 统一低速 `step_patch`：一阶松弛更新胎面挠度并返回力与 dFx/dsx。
    ///
    /// 契约：先校验输入（无效则清零状态并返回 0 响应），用统一接触标定算出
    /// `sigma_long/sigma_lat`，再调用 [`RelaxationModel::advance`] 更新状态（含
    /// `PHI_CAP` 径向限幅），最后用解析接触力返回响应。
    pub fn step_patch(
        &self,
        state: &mut TirePatchState,
        input: TireInput,
        dt: f32,
    ) -> TireResponse {
        if !RelaxationModel::is_valid_input(&input, dt) {
            state.u = [0.0; 2];
            return TireResponse::default();
        }
        let (sigma_long, sigma_lat, _) =
            self.slip_scales(input.fz, input.surface_mu_scale, input.camber_rad);
        let slips = self
            .relaxation
            .advance(state, &input, dt, sigma_long, sigma_lat);
        self.response_from_normalized_slip(slips[0], slips[1], input)
    }

    /// 分布式的 2D 接触印迹瞬态：推进一个横向截面的 `FOOTPRINT_NX` 个刷毛单元。
    ///
    /// 接口见 [`FootprintStepper::step_slice`]；每步按胶料/摩擦/几何接口计算并
    /// 返回 [`TireForce`]。`trail_m` 在此分支为带符号的 `-Mz/Fy`。
    pub fn step_footprint_slice(
        &self,
        state: &mut FootprintSliceState,
        input: FootprintInput,
        dt: f32,
    ) -> TireForce {
        self.footprint_stepper().step_slice(state, input, dt)
    }

    /// 轮胎坐标系 → 世界坐标。`fwd`/`right` 必须已归一化。
    pub fn to_world(force: &TireForce, fwd: Vec3, right: Vec3) -> Vec3 {
        types::force_to_world(force, fwd, right)
    }
}

#[cfg(test)]
mod tests;
