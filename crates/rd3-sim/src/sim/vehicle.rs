//! 6DOF 刚体 + 二质量悬挂 + 轮胎力 + 气动。1000 Hz 定步长，无墙钟、无随机。
//!
//! # 坐标与符号约定
//!
//! 原点在**质心**，局部 `+Z` 车头、`+Y` 上、`+X` 右（`right = up × forward`，右手系三元组）。
//! 绕 `+Y` 的正旋转把 `+Z` 转向 `+X`，所以 **正偏航 = 右转**，`VehicleInput::steer > 0` 也是右转。
//! 侧向力 `Fy` 正方向为 `+X`；轮胎模型对正侧偏角输出负 `Fy`（把车推回左侧），方向自洽。
//!
//! # 数值方案
//!
//! 半隐式欧拉：先算力/力矩，更新速度，再用新速度积分位置。悬挂用临界阻尼比例。
//! 每轮 5 个 DiscPatch 横向截面共用全周 SLS 胎面与隐式轮速求解。
//! 车身力、力矩、转角与热量均取自同一次提交。
//! 惯量张量在体坐标里按长方体近似，忽略陀螺项 `ω × Iω`（对角惯量下量级很小）。
//!
//! # 显式假设（资产里没有真值，标定时优先动这些）
//!
//! * 簧下质量、轮胎刚度、行程与几何先验见 suspension::Axle。
//! * `Cd·A = 0.9 m²`，空气密度 1.225。
//! * 下压力按 `k·v²`，基准速度 **80 m/s**（数据只给了力，没说对应速度）。
//! * 制动用「按当轮载荷敏感 μ 配扭矩」的简化 ABS，避免一踩就锁死；手刹才锁后轮。
//! * 防倾杆刚度取 `arb_stiffness × 2.5 N/m`（原始单位未定）。

mod material;
mod traction;

use glam::{Quat, Vec3};

use super::drivetrain::Drivetrain;
use super::suspension::Axle;
use super::tire::{
    BrushTire, CarcassVertical, ContactFeature, DiscPatch, TireEnvelopeProfile,
    resolve_normal_contact,
};
use super::{SurfaceProbe, SurfaceProps};
use crate::tire_profile::TireProfile;

/// 物理子步频率。外部按 `1/1000` 秒调用 `step`。
/// 模型在 600–1000 Hz 均稳定；默认保持 1000 Hz。
pub const SUBSTEP_HZ: f32 = 1000.0;

/// 牵引力控制前馈限扭取峰值附着的比例（略低于 1，保证工作点在稳定上升段）。
const TRACTION_CAP_FRACTION: f32 = 0.96;

pub const GRAVITY: f32 = 9.81;
const AIR_DENSITY: f32 = 1.225;
const DOWNFORCE_REF_SPEED: f32 = 80.0;

// 运行期下压力上限：不再用 1.2× 自重一刀切。`downforce_ref_cap_ratio`
// 给的是 80 m/s 参考速度下的类先验上限（Formula 3.0、GT 1.5、Touring 0.10、
// Heavy 0.05），构造时资产下压力已经按它钳过；运行期随 v² 增长到同一上限即可。
// 旧 1.2× 会让 Formula 在 50.6 m/s（182 km/h）、GT 在 71.5 m/s（257 km/h）
// 就锁死，低速下压力被低估；悬挂压穿由 bump stop 兜住（suspension/mod.rs
// bump end_force_n = preload*3），不需要靠下压力钳位防压穿。
const ROLLING_RESISTANCE: f32 = 0.015;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DriveLayout {
    Front,
    Rear,
    All,
}

/// 物理直接使用的参数。带 `假设` 的字段没有资产来源。
#[derive(Debug, Clone)]
pub struct VehicleSpec {
    pub mass_kg: f32,
    pub sprung_kg: f32,
    pub axles: [Axle; 2],
    pub wheelbase_m: f32,
    /// 前轴**半轮距**（米）：轮心到中线的 |x|。`wheel_positions` 的 |x| 直接用它，
    /// 与视觉轮心（`wheel_centers_local`）同源，不再乘 0.5。
    pub half_track_front_m: f32,
    /// 后轴半轮距（米）。
    pub half_track_rear_m: f32,
    /// 假设：资产没有质心高度，取 `ride_height + 0.30`。
    pub cg_height_m: f32,
    /// 质心纵向位置（车身局部 +Z 车头，米）。非零时轮臂/下压力点
    /// 都以质心为基准，而不是车身原点。
    pub cg_z_m: f32,
    /// GLB 车身原点离地高度（米），= ride_height。渲染摆车身用。
    pub body_origin_height_m: f32,
    /// 前轴轮半径（m）。GLB 几何实测；资产 JSON 里没有这个量。
    pub wheel_radius_front_m: f32,
    /// 后轴轮半径（m）。有些车前后不同规格（`bgtx` 0.654/0.511、`goka` 0.272/0.265）。
    pub wheel_radius_rear_m: f32,
    pub spring_front_n_per_m: f32,
    pub spring_rear_n_per_m: f32,
    /// 假设：原始单位未定，`arb × 500 N/m`。
    pub arb_front_n_per_m: f32,
    pub arb_rear_n_per_m: f32,
    pub camber_front_rad: f32,
    pub camber_rear_rad: f32,
    /// 低置信度来源：只在 80 m/s 基准下换算成 `k·v²`。
    /// 气动阻力面积 CdA（m²）。原型数据优先，否则按车身尺寸估算。
    pub drag_area_m2: f32,
    pub downforce_front_n: f32,
    pub downforce_rear_n: f32,
    /// 运行期下压力上限（N）：80 m/s 类先验参考比例 × 自重，
    /// 由 `downforce_ref_cap_ratio(class)` 在构造时一次确定。
    pub downforce_max_n: f32,
    pub max_steer_rad: f32,
    /// Ackermann 系数：内轮转角相对理想 Ackermann（≈1）的比例。
    /// 0 = 平行转向（两前轮同角），1 = 完全 Ackermann。资产无转向几何，按车型先验。
    pub ackermann_factor: f32,
    pub drive: DriveLayout,
    /// 驱动轴的轮间差速器，四驱时也用作前桥缺省值。
    pub axle_differential: super::differential::Differential,
    /// 四驱可单独覆盖前桥；此时 axle_differential 只作用于后桥。
    pub front_differential: Option<super::differential::Differential>,
    /// 四驱的中央差速器；两驱车为 `None`，不参与计算。
    pub center_differential: Option<super::differential::Differential>,
    pub gear_ratios: Vec<f32>,
    /// 玩家默认手动换挡；车辆配置可显式开启自动升降挡。
    pub auto_shift: bool,
    /// 牵引力控制初始开关：默认关闭；`vehicles.toml` 的 `traction_control = true` 开启。
    pub traction_control: bool,
    /// 倒档的反向比（`1/ratio`）。资产没有倒档列：显式假设等于一档。
    pub reverse_ratio_inverse: f32,
    pub idle_rad_s: f32,
    pub redline_rad_s: f32,
    pub torque_shape: Vec<f32>,
    /// 峰值发动机扭矩。优先用 `vehicles.toml` 的 `peak_torque_nm`，其次用资产
    /// `engine_torque_nm`；缺失/非法时回退 320 N·m。
    pub peak_torque_nm: f32,
    /// 局部坐标下的悬挂上支点，顺序 `[FL, FR, RL, RR]`。
    /// y 分量 = `SUSP_MOUNT_ABOVE_CG`（支点在质心上方）。
    pub wheel_positions: [Vec3; 4],
    /// 悬挂支点相对质心的高度（m）。
    pub wheel_mount_height_m: f32,
    /// 静态轮心到上支点的垂直距离，已计入轮胎挠度。
    pub susp_rest_len: [f32; 4],
    /// 对角惯量，俯仰、偏航、侧倾。
    pub inertia: Vec3,
    /// Chassis cuboid half extents in body axes (+X right, +Y up, +Z forward).
    pub chassis_half_extents: Vec3,
    /// OBB centre relative to the CG (not the body/model origin). Dimensions alone
    /// do not encode the GLB centre: assume x/z centred and bottom at body origin.
    pub chassis_center_local: Vec3,

    // ---- B 层（`CarTuning`）：每轴 6 个可覆盖标量 ----
    pub damper_front: f32,
    pub damper_rear: f32,
    pub roll_center_front: f32,
    pub roll_center_rear: f32,
    pub bump_steer_per_m: f32,
    pub wheel_width_front_m: f32,
    pub wheel_width_rear_m: f32,
    /// 前后轮胎包络的胎肩圆角半径（m）。默认 0 = 旧薄圆盘平直胎面，
    /// 设为非零值（不超过半胎宽）启用圆角胎肩回转面。
    pub tire_shoulder_radius_front_m: f32,
    pub tire_shoulder_radius_rear_m: f32,
}

impl VehicleSpec {
    /// 该轮的半径（按轴）。
    pub fn wheel_radius(&self, wheel: usize) -> f32 {
        if wheel < 2 {
            self.wheel_radius_front_m
        } else {
            self.wheel_radius_rear_m
        }
    }

    /// 该轮的胎宽（按轴）。
    pub fn wheel_width(&self, wheel: usize) -> f32 {
        if wheel < 2 {
            self.wheel_width_front_m
        } else {
            self.wheel_width_rear_m
        }
    }

    /// 该轮的胎肩圆角半径（按轴）。默认 0（平直圆盘）。
    pub fn wheel_shoulder_radius(&self, wheel: usize) -> f32 {
        let r = if wheel < 2 {
            self.tire_shoulder_radius_front_m
        } else {
            self.tire_shoulder_radius_rear_m
        };
        if r.is_finite() { r.max(0.0) } else { 0.0 }
    }

    /// 整车平均轮半径（用于气动/传动等不区分轴的量）。
    pub fn wheel_radius_avg(&self) -> f32 {
        (self.wheel_radius_front_m + self.wheel_radius_rear_m) * 0.5
    }

    pub fn damper(&self, wheel: usize) -> f32 {
        if wheel < 2 {
            self.damper_front
        } else {
            self.damper_rear
        }
    }

    /// 外倾增益（rad/m）。`Linearized` 保留 legacy `linkage.camber_gain`；
    /// 硬点/刚性层由权威运动学给出（硬点几何差分、刚性 0）。
    pub fn camber_gain(&self, wheel: usize) -> f32 {
        let axle = &self.axles[wheel.min(3) / 2];
        match &axle.kinematics {
            super::suspension::AxleKinematics::Linearized(k) => k.linkage.camber_gain,
            other => other.camber_gain(0.0),
        }
    }

    /// 侧倾中心高度（m，相对地面）。`Linearized` 保留可覆盖的 B 层字段
    /// （兼容旧测试/标定）；硬点/刚性层统一走 `axle.kinematics`。
    pub fn roll_center(&self, wheel: usize) -> f32 {
        let axle = &self.axles[wheel.min(3) / 2];
        match &axle.kinematics {
            super::suspension::AxleKinematics::Linearized(_) => {
                if wheel < 2 {
                    self.roll_center_front
                } else {
                    self.roll_center_rear
                }
            }
            other => other.roll_center_height(),
        }
    }
}

impl VehicleSpec {
    pub fn is_driven(&self, wheel: usize) -> bool {
        match self.drive {
            DriveLayout::Front => wheel < 2,
            DriveLayout::Rear => wheel >= 2,
            DriveLayout::All => true,
        }
    }

    fn arb(&self, wheel: usize) -> f32 {
        if wheel < 2 {
            self.arb_front_n_per_m
        } else {
            self.arb_rear_n_per_m
        }
    }

    /// 由方向盘输入（±1）解出左右前轮各自的转角（rad）。
    ///
    /// 参考模型：以质心为基准的自行车模型，平均转角 `delta = steer × max_steer`。
    /// 内/外轮由 Ackermann 几何展开（`ackermann_factor` 0..1 在两轮平行与完全
    /// Ackermann 之间插值）。正输入 = 右转，此时右轮为内轮。
    pub fn front_wheel_steer(&self, steer: f32) -> (f32, f32) {
        let delta = steer.clamp(-1.0, 1.0) * self.max_steer_rad;
        if delta.abs() < 1e-6 || self.wheelbase_m < 0.1 {
            return (delta, delta);
        }
        let track = 2.0 * self.half_track_front_m.max(0.3);
        // 参考转弯半径 R = L_wb / |tan(平均转角)|：自行车模型的转向中心在**后轴**
        // 延长线上，两前轮位于同心圆半径 R∓t/2 上：
        // 外轮 tan = L_wb/(R + t/2)，内轮 tan = L_wb/(R - t/2)。
        // 正切均值随 k 从平行（都等于 tan_mean）线性过渡到完全 Ackermann。
        let l = self.wheelbase_m.abs().max(0.8);
        let tan_mean = delta.tan();
        let half = 0.5 * track;
        let r = (l / tan_mean).abs();
        // 左右转对称：先算 |tan| 的展开，再按 delta 的符号翻转回来。
        let s = delta.signum();
        let tan_out = s * l / (r + half);
        let tan_in = s * l / (r - half).max(0.25);
        // 插值：k=1 完全 Ackermann；k=0 两轮平行都等于平均角 tan_mean。
        // 正切均值严格保持为 tan_mean（两轮平移回均值），这样 k 变化不会改变
        // 整车等效转向比，自动驾驶给的等效转角也能被精确反解。
        let k = self.ackermann_factor.clamp(0.0, 1.0);
        let mut a = tan_mean + (tan_out - tan_mean) * k;
        let mut b = tan_mean + (tan_in - tan_mean) * k;
        let mean = 0.5 * (a + b);
        a += tan_mean - mean;
        b += tan_mean - mean;
        let out = a.atan();
        let inner = b.atan();
        if delta > 0.0 {
            // 右转：右轮（FR）是内轮，左轮（FL）是外侧。
            (out, inner)
        } else {
            // 左转：左轮（FL）是内轮，右轮（FR）是外侧。
            (inner, out)
        }
    }

    /// [`front_wheel_steer`] 的逆：给定两前轮正切均值对应的自行车模型转角
    /// `delta_mean`（rad，正 = 右转），求输入 `steer`（±1）。
    ///
    /// 用于自动驾驶：轨迹跟踪给出的是等效单车转角，Ackermann 把它展开成
    /// 内/外轮后，需要反解回方向盘输入，否则平均转角偏小/偏大、循迹变差。
    pub fn steer_for_mean_angle(&self, delta_mean: f32) -> f32 {
        if self.ackermann_factor.abs() < 1e-4 || self.wheelbase_m < 0.1 {
            return (delta_mean / self.max_steer_rad.max(1e-6)).clamp(-1.0, 1.0);
        }
        // 单调函数：用割线/二分反解。每个控制帧只调用一次，二分 24 次足够精确。
        let tan_target = delta_mean.tan();
        let mut lo = -1.0f32;
        let mut hi = 1.0f32;
        for _ in 0..24 {
            let mid = 0.5 * (lo + hi);
            let (fl, fr) = self.front_wheel_steer(mid);
            let m = 0.5 * (fl.tan() + fr.tan());
            if m < tan_target {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    /// 下压力系数，`F = k·v²`。
    pub fn downforce_k(&self) -> (f32, f32) {
        let r = DOWNFORCE_REF_SPEED * DOWNFORCE_REF_SPEED;
        (self.downforce_front_n / r, self.downforce_rear_n / r)
    }

    /// 给定车速下的总下压力（N）：随 v² 增长，但不超过构造时按车种确定的
    /// 参考上限 `downforce_max_n`（80 m/s 类先验比例 × 自重）。
    /// 非有限输入返回 0，避免气动项产生 NaN。
    pub fn downforce_total_n(&self, speed_mps: f32) -> f32 {
        if !speed_mps.is_finite() || speed_mps <= 0.0 {
            return 0.0;
        }
        let (kf, kr) = self.downforce_k();
        let total_k = kf + kr;
        if !total_k.is_finite() || total_k <= 0.0 {
            return 0.0;
        }
        let raw = total_k * speed_mps * speed_mps;
        let cap = self.downforce_max_n.max(0.0);
        if !raw.is_finite() {
            return if raw == f32::INFINITY { cap } else { 0.0 };
        }
        if cap.is_finite() && cap > 0.0 && raw > cap {
            cap
        } else {
            raw
        }
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct VehicleInput {
    /// 0..1
    pub throttle: f32,
    pub brake: f32,
    /// -1..1，正为右转
    pub steer: f32,
    pub handbrake: f32,
    pub shift_up: bool,
    pub shift_down: bool,
    /// 自动驾驶可临时请求自动换挡，不改变玩家的车辆配置。
    pub request_auto_shift: bool,
}

impl VehicleInput {
    pub fn clamped(mut self) -> Self {
        self.throttle = self.throttle.clamp(0.0, 1.0);
        self.brake = self.brake.clamp(0.0, 1.0);
        self.steer = self.steer.clamp(-1.0, 1.0);
        self.handbrake = self.handbrake.clamp(0.0, 1.0);
        self
    }
}

#[derive(Debug, Clone, Copy, Default)]
pub struct SliceContact {
    /// 该截面的法向载荷（N）。
    pub load_n: f32,
    pub point: Vec3,
    pub normal: Vec3,
    /// 路面相对附着系数（已按表面表缩放）。
    pub surface_scale: f32,
    /// 截面沿轮轴的偏移（m）。
    pub offset_m: f32,
    /// 接触特征（Tread / Shoulder / 未来 EndCap）。
    pub feature: ContactFeature,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WheelState {
    pub contact: bool,
    pub point: Vec3,
    pub normal: Vec3,
    /// `data/surface-map.json` 的索引，`0` 是 TARMAC。
    pub surface: u8,
    /// 法向载荷（N）。
    pub load_n: f32,
    pub slip_ratio: f32,
    pub slip_angle: f32,
    /// 车轮自转**角度**（弧度），渲染侧直接拿来转轮子。
    pub spin: f32,
    /// 车轮自转**角速度**（rad/s）。
    pub spin_vel: f32,
    pub steer: f32,
    /// Relative to installed ride height. Positive means bump.
    pub compression_m: f32,
    pub travel_vel_mps: f32,
    pub tire_deflection_m: f32,
    pub suspension_force_n: f32,
    pub tilt_rad: f32,
    pub hub_offset_m: Vec3,
    /// 悬挂当前长度（上支点到轮心）。
    pub suspension_len_m: f32,
    pub force_long_n: f32,
    pub force_lat_n: f32,
    /// 轮胎相对地面的滑动速度，用于烟尘/痕迹。
    pub slide_speed: f32,
    /// 胎面求解器给出的附着利用与滑移指标 `φ`。
    /// HUD 用它画"抓地条"，也是打滑特效的判据。
    pub phi: f32,
    /// 诊断：总轮胎力矩（N·m），绕接触法向（拖距 + 切向分布）。
    pub tire_mz_nm: f32,
    /// 诊断：切向力分布分量（N·m），含横向/纵向分布，不单是 turn-slip。
    pub turn_mz_nm: f32,
    /// 诊断：逐截面切向力投影前后的合力差（N）。
    pub slice_force_error_n: Vec3,
    /// 诊断：实际施加的 ground 沿接触法向的分量（N）。
    /// 平坦地面下应等于 `load_n`；斜面上与 `ground.dot(up)` 不同。
    pub applied_normal_n: f32,
    /// 逐截面接触：0..5 对应 Disc 的 5 个横向截面。
    pub slices: [SliceContact; 5],
    /// 本帧实际命中的横向采样数（Disc 0..=5，兼容射线 0..=3）。
    pub contact_samples: u8,
    /// 胎面温度（°C）。
    pub tire_temp_c: f32,
    /// 刹车盘/卡钳温度（°C）。
    pub brake_temp_c: f32,
    /// 胎温/胎压对峰值附着的乘子（1.0 = 冷态基准）。
    pub tire_mu_multiplier: f32,
    /// 刹车热衰退乘子（1.0 = 冷态，<1 = 热衰退）。
    pub brake_fade: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct VehicleState {
    /// 质心位置。
    pub position: Vec3,
    pub rotation: Quat,
    /// 质心速度（世界坐标）。
    pub velocity: Vec3,
    pub angular_velocity: Vec3,
    pub speed_mps: f32,
    pub forward_speed_mps: f32,
    pub yaw_rate: f32,
    pub gear: i8,
    pub rpm: f32,
    pub throttle: f32,
    pub brake: f32,
    pub steer: f32,
    pub wheels: [WheelState; 4],
    /// 当前脚下路面（四轮里最“差”的那个），仅用于 HUD。
    pub surface: u8,
}

impl Default for VehicleState {
    fn default() -> Self {
        Self {
            position: Vec3::ZERO,
            rotation: Quat::IDENTITY,
            velocity: Vec3::ZERO,
            angular_velocity: Vec3::ZERO,
            speed_mps: 0.0,
            forward_speed_mps: 0.0,
            yaw_rate: 0.0,
            gear: 1,
            rpm: 0.0,
            throttle: 0.0,
            brake: 0.0,
            steer: 0.0,
            wheels: [WheelState::default(); 4],
            surface: 0,
        }
    }
}

pub struct Vehicle {
    params: VehicleSpec,
    state: VehicleState,
    drivetrain: Drivetrain,
    /// 每台车共享的轮胎档案与载荷参数。
    brush: BrushTire,
    material: Box<[material::MaterialWheel; 4]>,
    wheel_candidates: Vec<u32>,
    pub(super) chassis_contacts: Vec<super::ChassisContact>,
    /// 每轮热状态（胎温/胎压、刹车盘温）。
    thermal: [super::thermal::ThermalState; 4],
}

impl Vehicle {
    pub const FRONT_LEFT: usize = 0;
    pub const FRONT_RIGHT: usize = 1;
    pub const REAR_LEFT: usize = 2;
    pub const REAR_RIGHT: usize = 3;

    /// 构造车辆。`profile` 是已解析的轮胎档案（几何 + 型号规格 + 逐车覆盖），
    /// 由 [`BrushTire`] 独占持有，避免与 `VehicleSpec` 里的副本分叉。
    pub fn new(spec: VehicleSpec, profile: TireProfile) -> Self {
        let drivetrain = Drivetrain::new(&spec);
        // 材料参数、μ 载荷敏感与 TC 共用名义单轮载荷。
        let nominal_fz = (spec.mass_kg * GRAVITY / 4.0).max(1.0);
        let brush = BrushTire::new(profile, nominal_fz);
        Self {
            state: VehicleState {
                rpm: spec.idle_rad_s,
                ..Default::default()
            },
            material: Self::material_wheels(&brush, &spec),
            params: spec,
            chassis_contacts: Vec::with_capacity(super::chassis::MAX_CHASSIS_CONTACTS),
            drivetrain,
            brush,

            wheel_candidates: Vec::with_capacity(64),
            thermal: [super::thermal::ThermalState::cold(); 4],
        }
    }

    /// Configure spring, linkage and valves independently per axle (0 front, 1 rear).
    pub fn suspension_mut(&mut self, axle: usize) -> &mut Axle {
        &mut self.params.axles[axle]
    }

    pub fn params(&self) -> &VehicleSpec {
        &self.params
    }

    /// 可变参数访问：仅用于初始化/覆盖先验（如差速器型号），不要在正常驾驶中修改。
    pub fn params_mut(&mut self) -> &mut VehicleSpec {
        &mut self.params
    }

    /// 名义单轮载荷（N）：质量×g/4。旧 `TireModel::nominal_load_n` 的唯一实际用途。
    pub fn nominal_load_n(&self) -> f32 {
        (self.params.mass_kg * GRAVITY / 4.0).max(1.0)
    }

    /// 设置前后轴的轮胎胎肩圆角半径（m）。非有限/负值按 0 处理；
    /// 0 保持旧平直圆盘行为，非零启用回转面包络。
    pub fn set_tire_shoulder_radius(&mut self, front_m: f32, rear_m: f32) {
        self.params.tire_shoulder_radius_front_m = if front_m.is_finite() {
            front_m.max(0.0)
        } else {
            0.0
        };
        self.params.tire_shoulder_radius_rear_m = if rear_m.is_finite() {
            rear_m.max(0.0)
        } else {
            0.0
        };
    }

    /// 这台车的轮胎档案与载荷参数。
    pub fn brush(&self) -> &BrushTire {
        &self.brush
    }

    /// 每轮热状态（胎温/胎压、刹车盘温），只读诊断用。
    pub fn wheel_thermal(&self, wheel: usize) -> super::thermal::ThermalState {
        self.thermal[wheel]
    }

    /// 当前接触印迹切向变形（m），只读诊断/测试用。
    ///
    /// 返回各 active 横向截面分布式印迹平均挠度按截面载荷加权的均值，
    /// 兼容旧的整车/夹具诊断接口。
    pub fn tire_patch_deflection(&self, wheel: usize) -> [f32; 2] {
        let Some(w) = self.state.wheels.get(wheel) else {
            return [0.; 2];
        };
        let slices = &w.slices;
        let mut num = [0.0f32; 2];
        let mut den = 0.0f32;
        for (k, s) in slices.iter().enumerate() {
            if s.load_n > 1.0 && s.feature != ContactFeature::EndCap {
                let u = self.tire_slice_deflection(wheel, k);
                num[0] += u[0] * s.load_n;
                num[1] += u[1] * s.load_n;
                den += s.load_n;
            }
        }
        if den > 0.0 {
            [num[0] / den, num[1] / den]
        } else {
            [0.0, 0.0]
        }
    }

    /// 当前逐截面分布式印迹平均切向变形（m），只读诊断/测试用。
    pub fn tire_slice_deflection(&self, wheel: usize, slice: usize) -> [f32; 2] {
        self.tread(wheel)
            .map_or([0.; 2], |tread| tread.mean_deflection(slice.min(4)))
    }

    /// 可变访问：仅用于数值兜底（把 NaN 状态复位），不要用它做常规物理修改。
    /// 注意：它不会清零 `tire_patch_deflection`；整车复位请用 [`Self::place`]。
    pub fn state_mut(&mut self) -> &mut VehicleState {
        &mut self.state
    }

    /// 只读传动诊断；取样应在 `step` 之后，避免 `state.throttle` 的一子步滞后。
    pub fn drivetrain_diagnostics(&self) -> super::drivetrain::DrivetrainDiagnostics {
        self.drivetrain.diagnostics()
    }

    /// 开关牵引力控制（默认关闭；`vehicles.toml` 可逐车开启）。
    /// 关闭时前馈限扭与滑移率反馈都不生效，可以观察开放式差速器本身的扭矩分配和单侧空转。
    pub fn set_traction_control(&mut self, enabled: bool) {
        self.drivetrain.set_tc_enabled(enabled);
    }

    /// 覆盖离合器规格（标定/测试用，不涉及 FFI）。
    pub fn set_clutch_spec(&mut self, spec: super::clutch::ClutchSpec) {
        self.drivetrain.set_clutch_spec(spec);
    }

    pub fn traction_control_enabled(&self) -> bool {
        self.drivetrain.tc_enabled()
    }

    pub fn state(&self) -> &VehicleState {
        &self.state
    }

    pub fn place(&mut self, position: Vec3, yaw_rad: f32) {
        self.state.position = position;
        self.state.rotation = Quat::from_rotation_y(yaw_rad);
        self.state.velocity = Vec3::ZERO;
        self.state.angular_velocity = Vec3::ZERO;
        // 出场就坐在自己的弹簧上（静态下沉量），而不是"完全伸展、轮子悬空"
        // 再过 0.2 s 掉下来。真实车摆到地面上的那一刻就是这个状态。
        self.state.wheels = std::array::from_fn(|i| WheelState {
            compression_m: self.params.axles[i / 2].static_sag_m,
            suspension_len_m: self.params.susp_rest_len[i],
            ..Default::default()
        });
        self.update_hubs(0.0, 0.0);
        for (i, wheel) in self.material.iter_mut().enumerate() {
            wheel.reset();
            self.state.wheels[i].sync_thermal(self.thermal[i]);
        }
    }

    /// 固定步长推进。默认 `dt = 1.0 / SUBSTEP_HZ`（1000 Hz）；模型在
    /// 600–1000 Hz 定步长下稳定（dt ∈ [0.001, 1/600]）。
    pub fn step(&mut self, world: &dyn SurfaceProbe, input: &VehicleInput, dt: f32) {
        debug_assert!(
            dt.is_finite() && dt >= 1.0 / SUBSTEP_HZ - 1e-6 && dt <= 1.0 / 600.0 + 1e-6,
            "step() 支持 600–1000 Hz 定步长（默认 1/{SUBSTEP_HZ} 秒），收到 dt={dt}"
        );
        let input = input.clamped();
        self.state.throttle = input.throttle;
        // TC 后的实际油门由 drivetrain 写回（诊断/HUD 用）。
        self.state.throttle = self.drivetrain.last_throttle;
        self.state.brake = input.brake;
        self.state.steer = input.steer;

        // 每轮纵向附着上限（N），供牵引力控制前馈限扭。
        // 用上一子步的轮载荷（1 kHz 下滞后 1 ms，可忽略）。
        // 非驱动轮、未接地轮留 0；这些预算怎么汇总成 TC 前馈限扭见
        // `Drivetrain::update`（已是最弱一侧 `n_driven · min(预算)` 公式）。
        // 只有承载胎面的截面参与预算，端面只提供法向支撑。
        let mut traction_cap_n = [0.0f32; 4];
        let mut slip_target = 0.0f32;
        for i in 0..4 {
            if self.params.is_driven(i) {
                let fz = self.state.wheels[i].load_n.max(0.0);
                if fz > 1.0 {
                    let effective_load: f32 = self.state.wheels[i]
                        .slices
                        .iter()
                        .filter(|s| s.load_n > 1.0 && s.feature != ContactFeature::EndCap)
                        .map(|s| s.load_n * s.surface_scale)
                        .sum();
                    let (fraction, st) = traction::target(
                        self.brush.profile.class,
                        fz / self.brush.nominal_fz,
                        self.state.forward_speed_mps,
                    );
                    traction_cap_n[i] = TRACTION_CAP_FRACTION
                        * self.brush.mu_for_load(fz)
                        * self.thermal[i].tire_mu_multiplier()
                        * effective_load
                        * fraction;
                    slip_target = if slip_target <= 0.0 {
                        st
                    } else {
                        slip_target.min(st)
                    };
                }
            }
        }
        self.drivetrain.update(
            dt,
            &mut self.state,
            &input,
            &self.params,
            traction_cap_n,
            slip_target,
        );

        let up = self.state.rotation * Vec3::Y;

        let (steer_fl, steer_fr) = self.params.front_wheel_steer(input.steer);

        let mut force = Vec3::ZERO;
        let mut torque = Vec3::ZERO;
        let wheel_omega = [
            self.state.wheels[0].spin_vel,
            self.state.wheels[1].spin_vel,
            self.state.wheels[2].spin_vel,
            self.state.wheels[3].spin_vel,
        ];
        let drive_torque = self.drivetrain.wheel_torques_nm(&self.params, &wheel_omega);
        self.update_hubs(steer_fl, steer_fr);
        let mut hub_force = [0.0; 4];
        let mut arms = [Vec3::ZERO; 4];
        // 每轮接触力/接触力矩先暂存，等四轮都算完后再做侧倾中心几何载荷转移
        // 与车体质心受力累加（几何项需要同轴左右两轮的侧向力之和）。
        let mut ground_force = [Vec3::ZERO; 4];
        let mut contact_moment = [Vec3::ZERO; 4];
        for a in 0..2 {
            let i = a * 2;
            let [left, right] = [self.state.wheels[i], self.state.wheels[i + 1]];
            let pair = self.params.axles[a].forces(
                [left.compression_m, right.compression_m],
                [left.travel_vel_mps, right.travel_vel_mps],
                self.params.arb(i),
            );
            self.state.wheels[i].suspension_force_n = pair[0];
            self.state.wheels[i + 1].suspension_force_n = pair[1];
        }
        for i in 0..4 {
            let r = self.params.wheel_radius(i);
            let axle = &self.params.axles[i / 2];
            let w = &self.state.wheels[i];
            let rot = self.state.rotation;
            let yaw = rot * Quat::from_rotation_y(w.steer);
            let axis = yaw * Quat::from_rotation_z(w.tilt_rad) * Vec3::X;
            let arm = self.params.wheel_positions[i]
                - Vec3::new(0.0, 0.0, self.params.cg_z_m)
                - Vec3::Y * self.params.susp_rest_len[i]
                + w.hub_offset_m;
            arms[i] = arm;
            let center = self.state.position + rot * arm;
            let profile = TireEnvelopeProfile::new(
                r,
                self.params.wheel_width(i),
                self.params.wheel_shoulder_radius(i),
            );
            let mut patch = DiscPatch::with_profile(center, axis, profile);
            world.wheel_contact(&mut patch, &mut self.wheel_candidates);
            let relative_velocity = up * w.travel_vel_mps;
            let velocity = self.point_velocity(center) + relative_velocity;
            let w = &mut self.state.wheels[i];
            let (surface_scale, rolling) = w.resolve_patch(world, &patch, axle, velocity);

            let fz = w.load_n;
            let drive = if self.params.is_driven(i) {
                drive_torque[i]
            } else {
                0.
            };
            let inertia_w = {
                let mut inertia_w = 0.5 * axle.unsprung_kg.min(22.0) * r * r;
                // 发动机/变速箱惯量折算到轮上：I_ref = I_engine · reduction² / 驱动轮数。
                if self.params.is_driven(i) && self.drivetrain.gear != 0 {
                    let driven = match self.params.drive {
                        DriveLayout::Front | DriveLayout::Rear => 2.0,
                        DriveLayout::All => 4.0,
                    };
                    let ratio = self.drivetrain.reduction;
                    inertia_w += self.drivetrain.engine_inertia_kg_m2() * ratio * ratio / driven
                        * self.drivetrain.clutch_inertia_scale();
                }
                inertia_w
            };
            let forces = if w.contact {
                // 制动容量与胎面共用载荷、路面和温度修正。方向和过零由隐式轮速求解。
                let tire_mu_mult = self.thermal[i].tire_mu_multiplier();
                let brake_limit =
                    self.brush.mu_for_load(fz) * surface_scale * tire_mu_mult * fz * r;
                let service_brake =
                    input.brake * 0.92 * self.thermal[i].brake_fade_multiplier() * brake_limit;
                let handbrake = if i >= 2 {
                    input.handbrake * 4.0 * brake_limit
                } else {
                    0.
                };
                let frame = material::Frame {
                    brush: &self.brush,
                    patch: &patch,
                    center,
                    axis,
                    wheel_dir: yaw * Vec3::Z,
                    body_velocity: self.state.velocity + relative_velocity,
                    body_position: self.state.position,
                    angular_velocity: self.state.angular_velocity,
                    width: self.params.wheel_width(i),
                    thermal: tire_mu_mult,
                    camber: -w.tilt_rad * if i % 2 == 1 { 1.0 } else { -1.0 },
                    rolling,
                    dt,
                    drive,
                    brake: service_brake,
                    handbrake: handbrake.max(0.),
                    inertia: inertia_w.max(1e-6),
                };
                self.material[i]
                    .apply(w, frame)
                    .unwrap_or_else(|e| panic!("SLS tread solver failed at wheel {i}: {e:?}"))
            } else {
                w.force_long_n = 0.0;
                w.force_lat_n = 0.0;
                w.slip_ratio = 0.0;
                w.slip_angle = 0.0;
                w.slide_speed = 0.0;
                w.phi = 0.0;
                w.tire_mz_nm = 0.0;
                w.turn_mz_nm = 0.0;
                w.slice_force_error_n = Vec3::ZERO;
                w.applied_normal_n = 0.0;
                // 离地时制动容量随轮载归零，胎面仍继续自由恢复。
                w.spin_vel += drive * dt / inertia_w.max(1e-6);
                self.material[i].airborne(&self.brush, w, dt)
            };
            // Axial component accelerates the hub. Transverse reactions and the
            // contact moment about the hub pass through the suspension links.
            hub_force[i] = forces.ground.dot(up) - w.suspension_force_n;
            ground_force[i] = forces.ground;
            contact_moment[i] = forces.moment;
            self.thermal[i].step_with_airspeed(
                forces.tire_power,
                forces.brake_power,
                self.state.velocity.length(),
                dt,
            );
            w.sync_thermal(self.thermal[i]);
            w.spin = (w.spin + forces.angle).rem_euclid(std::f32::consts::TAU);
        }

        // ---- 侧倾中心：几何载荷转移 + 弹性载荷转移 ----
        //
        // 标准模型把一根轴的侧向载荷转移拆开：
        //   总转移  ΔFz_total = Fy_axle * h_cg / t
        //   几何部分 ΔFz_geom  = Fy_axle * h_rc / t     （外侧加、内侧减，
        //                                               直接作用在轮上）
        //   弹性部分 ΔFz_el    = Fy_axle * (h_cg - h_rc) / t（通过弹簧/防倾杆，
        //                                                     表现为车身侧倾）
        //
        // 实现：把几何载荷转移写成轮/车身之间的竖直力对。给外侧轮施加向下的
        // `F_w = -ΔFz_geom`、内侧轮向上的 `+ΔFz_geom`（这里按轮位 x 符号：
        // 左轮 x<0、右轮 x>0，`F_w_i = (x_i / half_track) * ΔFz_geom`），再加到
        // `hub_force`。车身侧由 `body = ground - up * hub_force` 自动得到大小相等、
        // 方向相反的竖直接反力（同一根轴上两轮等值反向 → 总垂向力守恒、无
        // yaw/pitch 力矩；静态 Fy=0 时该力对恒为 0，静态轮载不变）。
        // 这对车身绕纵向的力矩为 `-Fy_axle * h_rc`，恰好从轮胎侧向力作用在
        // 接地印迹产生的 `+Fy_axle * h_cg` 侧倾力矩里扣掉几何份额，剩下的
        // `Fy_axle * (h_cg - h_rc)` 才由弹簧/防倾杆承担 → 车身侧倾随 h_rc 增大
        // 而减小，而轮上总垂向载荷转移仍是 `Fy_axle * h_cg / t`（与 h_rc 无关）。
        let body_right = self.state.rotation * Vec3::X;
        let h_cg = self.params.cg_height_m;
        for a in 0..2 {
            let track = 2.0
                * if a == 0 {
                    self.params.half_track_front_m
                } else {
                    self.params.half_track_rear_m
                }
                .max(0.1);
            let mut fy_axle = 0.0f32;
            for j in 0..2 {
                let i = a * 2 + j;
                let w = &self.state.wheels[i];
                if w.contact {
                    // 只取切向（去掉法向），再投影到车身 right 方向；
                    // 正号 = 地面把车往车身右侧推（右转的向心侧）。
                    let g = ground_force[i];
                    let tangent = g - w.normal * g.dot(w.normal);
                    fy_axle += tangent.dot(body_right);
                }
            }
            if !fy_axle.is_finite() || !h_cg.is_finite() {
                continue;
            }
            let h_rc = self.params.roll_center(a * 2).max(0.0).min(h_cg);
            if h_rc <= 0.0 || track <= 0.0 {
                continue;
            }
            let delta_geom = fy_axle * h_rc / track;
            // side = -1（左，x<0）/ +1（右，x>0）：右转 Fy>0 时左轮（外侧）
            // 得到向下 F_w<0 增加轮载，右轮（内侧）得到向上 F_w>0 减少轮载。
            for j in 0..2 {
                let i = a * 2 + j;
                let side = if j == 0 { -1.0 } else { 1.0 };
                hub_force[i] += side * delta_geom;
            }
        }

        // 把（含几何载荷转移后的）轮/车身竖直拆分累加到车体质心六自由度。
        for i in 0..4 {
            let body = ground_force[i] - up * hub_force[i];
            force += body;
            torque += (self.state.rotation * arms[i]).cross(body) + contact_moment[i];
        }

        // 气动：阻力 + 下压力（∝ v²）
        let v = self.state.velocity;
        let speed_sq = v.length_squared();
        if speed_sq > 1e-6 {
            let speed = speed_sq.sqrt();
            force -= v * (0.5 * AIR_DENSITY * self.params.drag_area_m2 * speed);
        }
        let (k_df_f, k_df_r) = self.params.downforce_k();
        let total_k = k_df_f + k_df_r;
        if speed_sq.is_finite() && speed_sq > 1e-6 && total_k.is_finite() && total_k > 0.0 {
            // 总下压力走 `downforce_total_n`：低于 80 m/s 类先验参考上限时
            // 严格 ∝ v²，超过上限才等比钳住；再按前后系数比例分配。
            // NaN/Inf 守卫在 `downforce_total_n` 内，前/后分配用比值
            // 避免 raw=Inf 与 scale=0 相乘产生 NaN。
            let total_df = self.params.downforce_total_n(speed_sq.sqrt());
            let f_df = -up * (total_df * (k_df_f / total_k));
            let r_df = -up * (total_df * (k_df_r / total_k));
            // 下压力作用点沿用 ±wheelbase/2 的对称假设：真实下压力分布
            // 在车身上，并非严格作用在轮轴；改成轮轴位置会改变所有车的
            // 气动配平（45gt 回归测试圈速/离线率都变差），而对 hc06 这类
            // 下压力可忽略的车没有校准收益，故保持原近似。
            let front_pt = self.state.position
                + self.state.rotation * Vec3::new(0.0, 0.0, self.params.wheelbase_m * 0.5);
            let rear_pt = self.state.position
                + self.state.rotation * Vec3::new(0.0, 0.0, -self.params.wheelbase_m * 0.5);
            force += f_df + r_df;
            torque += (front_pt - self.state.position).cross(f_df);
            torque += (rear_pt - self.state.position).cross(r_df);
        }

        let rot = self.state.rotation;
        let inv_mass = self.params.sprung_kg.recip();
        let inv_inertia = self.params.inertia.max(Vec3::ONE).recip();
        let omega = rot.inverse() * self.state.angular_velocity;
        let mut dw = rot.inverse() * torque * inv_inertia * dt;
        let mut dv = force.dot(up) * inv_mass * dt;
        let mut hub_dv = [0.0; 4];
        let levers = arms.map(|arm| arm.cross(Vec3::Y));
        // Common gravity cancels in the relative acceleration. Include motion
        // of the mount due to angular acceleration and centripetal acceleration.
        for i in 0..4 {
            let mu = self.params.axles[i / 2].unsprung_kg;
            hub_dv[i] = (hub_force[i] / mu - omega.cross(omega.cross(arms[i])).y) * dt;
        }
        // Project travel limits with internal, equal-and-opposite impulses.
        // Revisit the other corners as each impulse changes pitch and roll.
        for _ in 0..5 {
            let mut changed = false;
            for i in 0..4 {
                let axle = &self.params.axles[i / 2];
                let (lo, hi) = axle.limits();
                let w = &mut self.state.wheels[i];
                let lever = levers[i];
                let speed = w.travel_vel_mps + hub_dv[i] - dv - lever.dot(dw);
                let allowed = speed.clamp((lo - w.compression_m) / dt, (hi - w.compression_m) / dt);
                if allowed == speed {
                    continue;
                }
                let inv_mu = axle.unsprung_kg.recip();
                let impulse =
                    (speed - allowed) / (inv_mu + inv_mass + lever.dot(lever * inv_inertia));
                hub_dv[i] -= impulse * inv_mu;
                dv += impulse * inv_mass;
                dw += lever * inv_inertia * impulse;
                w.suspension_force_n += impulse / dt;
                changed = true;
            }
            if !changed {
                break;
            }
        }
        for (i, w) in self.state.wheels.iter_mut().enumerate() {
            let (lo, hi) = self.params.axles[i / 2].limits();
            w.travel_vel_mps += hub_dv[i] - dv - levers[i].dot(dw);
            let next = (w.compression_m + w.travel_vel_mps * dt).clamp(lo, hi);
            if lo == hi {
                w.travel_vel_mps = 0.0;
            }
            w.compression_m = next;
        }
        self.update_hubs(steer_fl, steer_fr);
        let transverse = force - up * force.dot(up);
        self.state.velocity +=
            up * dv + (transverse / self.params.mass_kg - Vec3::Y * GRAVITY) * dt;
        self.state.position += self.state.velocity * dt;
        self.state.angular_velocity += rot * dw;
        self.integrate_rotation(dt);

        self.belly_clamp(world, up);
        self.collide_world(world, dt);
        self.update_derived();

        // 供遥测/HUD 的“脚下路面”：接触轮里取最滑的一个
        self.state.surface = self
            .state
            .wheels
            .iter()
            .filter(|w| w.contact)
            .min_by(|a, b| {
                let pa = world.surface(a.surface);
                let pb = world.surface(b.surface);
                pa.grip.total_cmp(&pb.grip)
            })
            .map(|w| w.surface)
            .unwrap_or(self.state.surface);
    }

    fn update_hubs(&mut self, steer_fl: f32, steer_fr: f32) {
        let q = self.state.wheels.map(|w| w.compression_m);
        for (i, w) in self.state.wheels.iter_mut().enumerate() {
            let side = if i % 2 == 0 { -1.0 } else { 1.0 };
            let axle = &self.params.axles[i / 2];
            // `bump_steer` / `camber_gain` 的定义域是**相对静态平衡位**的行程，
            // 而 `compression_m` 从完全伸展量起（静态落在 static_sag_m）。
            // 不换算的话，静止时就白白多出一个 bump steer 的 toe 和一个
            // camber gain 的倾角。
            let sag = axle.static_sag_m;
            let (lo, hi) = axle.limits();
            let c = q[i].clamp(lo, hi);
            let c_other = q[i ^ 1].clamp(lo, hi);
            // 相对静态的 `q_rel` 传入运动学；表格越界由 solver 自身再钳制，
            // 且 pose.offset.y 是实际解出的轮心 y（不再回显请求 q）。
            let mut pose = axle.kinematics.pose(side, c - sag, c_other - sag);
            // 换回全伸展参考坐标，与 `compression_m` 一致。
            pose.offset.y += sag;
            w.hub_offset_m = pose.offset;
            w.tilt_rad = pose.tilt;
            w.steer = pose.toe
                + match i {
                    0 => steer_fl,
                    1 => steer_fr,
                    _ => 0.0,
                };
            w.suspension_len_m = self.params.susp_rest_len[i] - pose.offset.y;
        }
    }

    pub(super) fn point_velocity(&self, point: Vec3) -> Vec3 {
        self.state.velocity
            + self
                .state
                .angular_velocity
                .cross(point - self.state.position)
    }

    fn integrate_rotation(&mut self, dt: f32) {
        let w = self.state.angular_velocity;
        let q = self.state.rotation;
        let dq = Quat::from_xyzw(w.x, w.y, w.z, 0.0) * q;
        self.state.rotation = Quat::from_xyzw(
            q.x + 0.5 * dq.x * dt,
            q.y + 0.5 * dq.y * dt,
            q.z + 0.5 * dq.z * dt,
            q.w + 0.5 * dq.w * dt,
        )
        .normalize();
    }

    /// 车底防穿地：**只**在车体真的陷进地面时兜底。
    ///
    /// 阈值必须显著低于“轮子完全伸展”时的质心高度（≈ SUSP_TRAVEL + r），
    /// 否则这条射线会变成第二套悬挂，把车顶在悬挂伸展位上，
    /// 弹簧永远不压缩、也就不发力（表现为给油完全不走）。
    fn belly_clamp(&mut self, world: &dyn SurfaceProbe, up: Vec3) {
        let probe_from = self.state.position;
        let min_clear = self.params.wheel_radius_avg() * 0.35;
        let Some(hit) = world.ray(probe_from, -up, min_clear) else {
            return;
        };
        let clearance = (hit.point - probe_from).length();
        if clearance < min_clear {
            self.state.position += up * (min_clear - clearance);
            let v_up = self.state.velocity.dot(up);
            if v_up < 0.0 {
                self.state.velocity -= up * v_up;
            }
        }
    }

    /// 是否已经掉出可行驶世界（碰撞网格之外）。
    ///
    /// 碰撞数据只覆盖可驾驶/可碰撞区域，冲出赛道边缘后下面什么都没有。
    /// 此时继续积分会落到 ±inf，所以显式报告"脱离"由上层处理
    /// （重置到赛道、播放坠落、或干脆判负）。
    pub fn is_out_of_world(&self) -> bool {
        !self.state.position.is_finite() || self.state.position.y < -500.0
    }

    /// 把一个已经脱离的车恢复到给定位置（速度清零）。
    pub fn respawn(&mut self, position: Vec3, yaw: f32) {
        self.place(position, yaw);
        self.drivetrain = Drivetrain::new(&self.params);
        self.state.rpm = self.params.idle_rad_s;
        self.state.gear = 1;
        // 派生量必须同步重算，否则 `state()` 还留着坠落前的速度
        self.update_derived();
    }

    pub(super) fn update_derived(&mut self) {
        let up = self.state.rotation * Vec3::Y;
        let fwd = self.state.rotation * Vec3::Z;
        self.state.speed_mps = self.state.velocity.length();
        self.state.forward_speed_mps = self.state.velocity.dot(fwd);
        self.state.yaw_rate = self.state.angular_velocity.dot(up);
    }

    /// 直接写入质心速度（测试与回放用；正常驾驶请走 `step`）。
    pub fn set_velocity(&mut self, v: Vec3) {
        self.state.velocity = v;
    }
}

/// 路面相对附着系数：TARMAC = 1.0。
///
/// 原始 `grip` **不是** μ（GRAVEL=1.5、ICE=0.56、CONCRETE=0.0 且是墙），
/// `frictionMultiple` 也不是；具体映射（含松散路面饱和，避免砾石比沥青还
/// 抓）见 [`SurfaceProps::grip_scale`]。
impl WheelState {
    fn sync_thermal(&mut self, thermal: super::thermal::ThermalState) {
        self.tire_temp_c = thermal.tire_temp_c;
        self.brake_temp_c = thermal.brake_temp_c;
        self.tire_mu_multiplier = thermal.tire_mu_multiplier();
        self.brake_fade = thermal.brake_fade_multiplier();
    }

    fn resolve_patch(
        &mut self,
        world: &dyn SurfaceProbe,
        patch: &DiscPatch,
        axle: &Axle,
        velocity: Vec3,
    ) -> (f32, f32) {
        // 法向接触走 sim::tire::contact 接口：胎体垂向柔度 + DiscPatch 几何命中。
        let carcass = CarcassVertical::from_axle(axle);
        let contact = resolve_normal_contact(patch, &carcass, velocity);
        self.contact = contact.contact;
        self.point = contact.point;
        self.normal = contact.normal;
        self.load_n = contact.load_n;
        self.contact_samples = contact.contact_samples as u8;
        self.tire_deflection_m = contact.tire_deflection_m;
        self.surface = 0;
        self.slices = [SliceContact::default(); 5];
        if !self.contact {
            return (0.0, 0.0);
        }

        // 路面附着/滚动阻力属性属于车辆侧的环境查询；法向接口不查路面。
        let mut peak = 0.0;
        let mut scale = 0.0;
        let mut rolling = 0.0;
        for (index, slice) in contact.slices.iter().enumerate() {
            if slice.load_n <= 0.0 {
                continue;
            }
            let props = world.surface(slice.surface);
            let s = surface_scale(props);
            self.slices[index] = SliceContact {
                load_n: slice.load_n,
                point: slice.point,
                normal: slice.normal,
                surface_scale: s,
                offset_m: slice.offset_m,
                feature: slice.feature,
            };
            scale += s * slice.load_n;
            rolling += props.roll_inducement * slice.load_n;
            if slice.load_n > peak {
                peak = slice.load_n;
                self.surface = slice.surface;
            }
        }
        (scale / self.load_n, rolling / self.load_n)
    }
}

fn surface_scale(props: SurfaceProps) -> f32 {
    props.grip_scale()
}

impl std::fmt::Debug for Vehicle {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("Vehicle")
            .field("mass_kg", &self.params.mass_kg)
            .field("speed_mps", &self.state.speed_mps)
            .field("gear", &self.state.gear)
            .field("rpm", &self.state.rpm)
            .finish()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{FlatGround, minimal_test_spec, minimal_test_tire_profile};

    fn car() -> Vehicle {
        let spec = minimal_test_spec(DriveLayout::Rear);
        let position = Vec3::Y * spec.cg_height_m;
        let mut car = Vehicle::new(spec, minimal_test_tire_profile());
        car.place(position, 0.);
        car
    }

    #[test]
    fn narrow_profile_with_oversize_rear_wheels_refines_only_rear_rings() {
        let mut spec = minimal_test_spec(DriveLayout::Rear);
        spec.wheel_radius_front_m = 0.32;
        spec.wheel_radius_rear_m = 0.8;
        let mut profile = minimal_test_tire_profile();
        profile.radius_m = 0.32;
        profile.width_m = 0.05;
        let v = Vehicle::new(spec, profile);
        assert_eq!(v.tread(0).unwrap().ring.sectors, 96);
        let rear = v.tread(2).unwrap().ring;
        assert!(rear.sectors > 96 && rear.spacing < v.brush().contact_half_length_at(1.));
    }

    #[test]
    fn four_treads_are_always_present() {
        let v = car();
        for i in 0..4 {
            assert_eq!(v.tread(i).unwrap().ring.radius, v.params().wheel_radius(i));
            assert_eq!(v.tread_solution(i).unwrap().step.heat_j, 0.);
        }
        assert!(v.tread(4).is_none());
        assert!(v.tread_solution(4).is_none());
    }

    #[test]
    fn committed_heat_and_phase_once_through_unload_and_landing() {
        let mut v = car();
        let dt = 1. / SUBSTEP_HZ;
        let ground = FlatGround {
            height: 0.,
            surface: 0,
        };
        let air = FlatGround {
            height: -10.,
            surface: 0,
        };
        // Keep small recovery increments visible at f32 precision.
        v.thermal[0].tire_temp_c = 0.;
        v.state.wheels[0].spin_vel = 15.;
        for contact in [true, true, true, false, false, true] {
            let spin = v.state.wheels[0].spin;
            let speed = v.state.velocity.length();
            let mut expected = v.wheel_thermal(0);
            let world = if contact { &ground } else { &air };
            v.step(world, &VehicleInput::default(), dt);
            let w = &v.state.wheels[0];
            let solved = v.tread_solution(0).unwrap();
            let step = &solved.step;
            assert_eq!(w.contact, contact);
            assert_eq!(w.spin_vel, solved.omega);
            assert_eq!(
                w.spin,
                (spin + step.delta_angle).rem_euclid(std::f32::consts::TAU)
            );
            assert!(step.heat_j > 0.);
            expected.step_with_airspeed(step.heat_j / dt, 0., speed, dt);
            assert_eq!(v.wheel_thermal(0), expected);
            assert_eq!(w.tire_temp_c, expected.tire_temp_c);
            if !contact {
                assert_eq!(v.tire_patch_deflection(0), [0.; 2]);
                assert_eq!(w.force_long_n, 0.);
                assert_eq!(w.force_lat_n, 0.);
            }
        }
        let history = v.tread(0).unwrap().history(2, 0);
        let temperature = v.wheel_thermal(0);
        v.respawn(Vec3::Y * 10., 0.);
        assert_eq!(v.wheel_thermal(0), temperature);
        assert_eq!(v.state.wheels[0].tire_temp_c, temperature.tire_temp_c);
        assert_eq!(v.tread(0).unwrap().history(2, 0), history);
        assert!(v.tread(0).unwrap().active(2).is_empty());
        assert_eq!(v.state.wheels[0].spin, 0.);
        v.step(&ground, &VehicleInput::default(), dt);
        assert_eq!(v.tread_solution(0).unwrap().step.heat_j, 0.);
    }
}
