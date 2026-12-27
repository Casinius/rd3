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
//! 轮胎总力/力矩由每个车轮 5 个 DiscPatch 横向截面的分布式 2D 接触印迹
//! （每截面 `FOOTPRINT_NX` 个纵向刷毛站）求和驱动；另有每轮一个集总
//! 胎体/带束层松弛状态（`TirePatchState`，用轮胎档案的 `relaxation_length_*`），
//! 在高速印迹驻留不足 ~4 子步时平滑切到解析稳态回退（4→8 步 crossfade）。
//! 惯量张量在体坐标里按长方体近似，忽略陀螺项 `ω × Iω`（对角惯量下量级很小）。
//!
//! # 显式假设（资产里没有真值，标定时优先动这些）
//!
//! * 簧下质量、轮胎刚度、行程与几何先验见 suspension::Axle。
//! * `Cd·A = 0.9 m²`，空气密度 1.225。
//! * 下压力按 `k·v²`，基准速度 **80 m/s**（数据只给了力，没说对应速度）。
//! * 制动用「按当轮载荷敏感 μ 配扭矩」的简化 ABS，避免一踩就锁死；手刹才锁后轮。
//! * 防倾杆刚度取 `arb_stiffness × 2.5 N/m`（原始单位未定）。

use glam::{Quat, Vec3};

use super::drivetrain::Drivetrain;
use super::engine::{
    DEFAULT_TORQUE_SHAPE_SAMPLES, EngineSpec, synthesize_torque_shape,
};
use super::suspension::Axle;
use super::tire::{
    BrushTire, CarcassVertical, ContactFeature, DiscPatch, FootprintInput, FootprintSliceState,
    TireEnvelopeProfile, TireInput, TirePatchState, resolve_normal_contact,
};
use super::{SurfaceProbe, SurfaceProps};
use crate::assets::CarData;

/// 物理子步频率。外部按 `1/1000` 秒调用 `step`。
/// 模型在 600–1000 Hz 均稳定；默认保持 1000 Hz。
pub const SUBSTEP_HZ: f32 = 1000.0;

/// 分布式印迹的半拉格朗日网格工作量很小（5 slice × 10 站，固定数组），
/// 因此在高速时才需要回退到解析稳态。
/// 印迹驻留步数 `(2a / v_roll) / dt` 低于 `MIN` 用解析稳态 + 胎体松弛，
/// 高于 `FULL` 完全用分布式印迹，中间平滑 crossfade。
/// 阈值按 `SUBSTEP_HZ`（1 kHz）的等效驻留步数固定，保证同一车速在
/// 600/1000 Hz 下切到同一分支（不再随调用 dt 改变物理切换点）。
const FOOTPRINT_FALLBACK_STEPS: f32 = 4.0;
const FOOTPRINT_DISTRIBUTED_STEPS: f32 = 8.0;

#[inline]
fn footprint_blend_weight(a_m: f32, v_roll: f32, dt: f32) -> f32 {
    if !a_m.is_finite() || !v_roll.is_finite() || !dt.is_finite() || dt <= 0.0 {
        return 1.0;
    }
    if v_roll <= 1e-4 {
        return 1.0;
    }
    // 物理驻留时间 (2a/v_roll) 换算到 1 kHz 等效步数，与调用子步长无关。
    let residence_steps = (2.0 * a_m / v_roll) * SUBSTEP_HZ;
    if !residence_steps.is_finite() || residence_steps >= FOOTPRINT_DISTRIBUTED_STEPS {
        1.0
    } else if residence_steps <= FOOTPRINT_FALLBACK_STEPS {
        0.0
    } else {
        let t = (residence_steps - FOOTPRINT_FALLBACK_STEPS)
            / (FOOTPRINT_DISTRIBUTED_STEPS - FOOTPRINT_FALLBACK_STEPS);
        t * t * (3.0 - 2.0 * t)
    }
}

/// 牵引力控制前馈限扭取峰值附着的比例（略低于 1，保证工作点在稳定上升段）。
const TRACTION_CAP_FRACTION: f32 = 0.96;

/// 各车种在**参考速度**（`DOWNFORCE_REF_SPEED` = 80 m/s ≈ 288 km/h）下的
/// 下压力上限，以自重为单位。
///
/// 资产里 `front_downforce_n` / `rear_downforce_n` 是游戏占位值，量级完全不可信：
/// 45gt（1955 W196，现实下压力≈0）填的是 80 m/s 下 **16.6× 自重**，
/// goka（卡丁车，现实下压力=0）填的是 **45.9× 自重**。原来只靠运行期的
/// 1.2× 自重上限兜底，而那个上限在 80 km/h 就已被触发——等于给这两台车凭空
/// 加了 1.2 g 抓地（proto_bench 量出 45gt 1.71 g、goka 2.39 g，超过 μ 上限）。
///
/// 按物理量级钳住参考速度下的值：现代 F1 在 288 km/h 约 2.5-3×，GT3 约
/// 1.5-2×，公路房车 < 0.1×，卡车 < 0.05×。钳完再按 v² 缩放，低速时下压力
/// 自然回到真实的小量级。
fn downforce_ref_cap_ratio(class: crate::tuning::CarClass) -> f32 {
    use crate::tuning::CarClass::*;
    match class {
        Formula => 3.0,
        GT => 1.5,
        Touring => 0.10,
        Heavy => 0.05,
    }
}

pub(super) const GRAVITY: f32 = 9.81;
const SUSP_MOUNT_ABOVE_CG: f32 = 0.30;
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
pub struct CarParams {
    pub mass_kg: f32,
    pub sprung_kg: f32,
    pub axles: [Axle; 2],
    pub wheelbase_m: f32,
    /// 前轴**半轮距**（米）：轮心到中线的 |x|。`wheel_positions` 的 |x| 直接用它，
    /// 与视觉轮心（`tuning::wheel_centers_local`）同源，不再乘 0.5。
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
    /// 每根驱动轴的轮间差速器。资产没有规格：先验开放式（假设）。
    pub axle_differential: super::differential::Differential,
    /// 四驱的中央差速器；两驱车为 `None`，不参与计算。
    pub center_differential: Option<super::differential::Differential>,
    pub gear_ratios: Vec<f32>,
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

    // ---- B 层（`tuning::CarTuning`）：每轴 6 个可覆盖标量 ----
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

impl CarParams {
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

    pub fn camber_gain(&self, wheel: usize) -> f32 {
        self.axles[wheel.min(3) / 2].linkage.camber_gain
    }

    pub fn roll_center(&self, wheel: usize) -> f32 {
        if wheel < 2 {
            self.roll_center_front
        } else {
            self.roll_center_rear
        }
    }
}

impl CarParams {
    /// 从资产数据推导。所有“数据里没有”的量都走 [`crate::tuning::derive`] 的显式先验，
    /// 轮半径、胎宽等能从几何量的就用几何值（见 `AssetRoot::wheel_geometry`）。
    pub fn from_car(car: &CarData) -> Self {
        Self::from_car_with_wheel(car, None)
    }

    pub fn from_car_with_wheel(car: &CarData, wheel: Option<crate::assets::WheelGeometry>) -> Self {
        Self::from_car_full(car, wheel, None, None, None)
    }

    /// 带车身半宽 + 轴位 z 的完整推导。轮距钳制、轮位摆定都要用它——
    /// `track_width_mm`/`wheelbase_mm` 列对多台车不可靠。
    pub fn from_car_full(
        car: &CarData,
        wheel: Option<crate::assets::WheelGeometry>,
        body_half_width_m: Option<f32>,
        axle_z: Option<(f32, f32)>,
        body_dims_m: Option<(f32, f32, f32)>,
    ) -> Self {
        let m = car.active_mech();
        let t = crate::tuning::derive_with_body(car, wheel, body_half_width_m, axle_z, body_dims_m);

        // 整备质量优先用原型真值（资产 mass 多为游戏值）。
        let mass_kg = t.mass_kg;
        let wheelbase_m = t.wheelbase_m;
        let half_track_front_m = t.half_track_front_m;
        let half_track_rear_m = t.half_track_rear_m;

        let drive = match m.drive_layout.as_deref().unwrap_or("Rear") {
            "Front" => DriveLayout::Front,
            "Four" | "All" | "AWD" => DriveLayout::All,
            _ => DriveLayout::Rear,
        };

        // 前轮锁角上限 30°：资产里的 steering_angle_sin 常把锁角抬到 35–41°
        // （如 Evo 41°）。轮胎峰值侧偏只有约 6°，超过后大量转角只增加前轮
        // 刮擦和滑移角，表现为特别推头、转向手感也和其他车不一致。
        let max_steer_rad = m
            .steering_angle_sin
            .and_then(|s| {
                if (0.0..=1.0).contains(&s) {
                    Some(s.asin())
                } else {
                    None
                }
            })
            .unwrap_or(30f32.to_radians())
            .min(30f32.to_radians());

        // 长方体近似：宽 = 整轮距（2×半轮距），长 = 轴距，高 = 2 × 质心高。
        // 之前 `track_front_m` 语义混乱（半轮距/整距混用）又乘 0.5，
        // 导致 45gt 这类车的偏航惯量按 ~0.88m 宽度算（真实 1.77m）。
        let w = (2.0 * half_track_front_m).max(1.2);
        let l = wheelbase_m.max(1.8);
        let h = (t.cog_height_m * 1.8).max(0.4);
        let sprung_kg = mass_kg * crate::tuning::SPRUNG_FRACTION;
        // Wheel masses follow the body in X/Z, but not along the suspension axis.
        let inertia = Vec3::new(
            sprung_kg * (h * h + l * l),
            mass_kg * (w * w + l * l),
            sprung_kg * (w * w + h * h),
        ) / 12.0;

        // 支点在质心上方 `SUSP_MOUNT_ABOVE_CG`。这是设计选择，不是数据。
        let mount_height = SUSP_MOUNT_ABOVE_CG;
        // 轮位：有轮拱几何时直接用轴位 z（轮拱中心=轮轴真实位置）；
        // 没有时才用 ±wheelbase/2（质心居中假设）。
        let (front_z, rear_z) = match t.axle_front_z_m {
            Some(fz) => (fz, t.axle_rear_z_m.unwrap_or(-fz)),
            None => (wheelbase_m * 0.5, -wheelbase_m * 0.5),
        };
        // 轮位 x = ±半轮距（轮心到中线），与视觉轮心一致；
        // 之前 `track_front_m * 0.5` 把半轮距又除以 2，轮距只有真实的一半。
        let shoes = [
            Vec3::new(-half_track_front_m, mount_height, front_z),
            Vec3::new(half_track_front_m, mount_height, front_z),
            Vec3::new(-half_track_rear_m, mount_height, rear_z),
            Vec3::new(half_track_rear_m, mount_height, rear_z),
        ];

        let axles = [
            Axle::derive(&t, true, m.front_static_camber_rad.unwrap_or(0.0)),
            Axle::derive(&t, false, m.rear_static_camber_rad.unwrap_or(0.0)),
        ];
        let rest_of = |axle: &Axle, r: f32, width: f32| {
            // Match flat-ground load even when camber lifts the outside slices.
            let mut lo = 0.0;
            let mut hi = r + width * 0.5;
            let axis = Quat::from_rotation_z(axle.linkage.camber) * Vec3::X;
            for _ in 0..24 {
                let height = 0.5 * (lo + hi);
                let mut patch = DiscPatch::new(Vec3::Y * height, axis, r, width);
                patch.ground(0.0, 0);
                let load = patch.hits().map(|h| h.depth).sum::<f32>() * axle.tire_rate
                    / patch.count as f32;
                if load > axle.preload_n + axle.unsprung_kg * GRAVITY {
                    lo = height;
                } else {
                    hi = height;
                }
            }
            t.cog_height_m + mount_height - 0.5 * (lo + hi)
        };
        // `rest_of` 反解出来的是**满载**（静态平衡）时的长度；悬挂的"零行程"
        // 位置是**完全伸展**，两者差一个静态下沉量。资产里的 `ride_height`
        // 是满载高度，所以这里把 sag 加回去：自由长度 = 满载长度 + sag，
        // 车压上去正好又落回设计高度。
        let f = rest_of(&axles[0], t.wheel_radius_front_m, t.wheel_width_front_m)
            + axles[0].static_sag_m;
        let r = rest_of(&axles[1], t.wheel_radius_rear_m, t.wheel_width_rear_m)
            + axles[1].static_sag_m;
        let susp_rest_len = [f, f, r, r];

        let fallback_width = half_track_front_m.max(half_track_rear_m)
            + 0.5 * t.wheel_width_front_m.max(t.wheel_width_rear_m);
        let fallback_length = wheelbase_m + t.wheel_radius_front_m + t.wheel_radius_rear_m;
        let (half_width, length, height) = body_dims_m
            .filter(|&(w, l, h)| [w, l, h].iter().all(|v| v.is_finite() && *v > 0.05))
            .unwrap_or((
                fallback_width,
                fallback_length,
                (2.0 * t.cog_height_m).max(0.4),
            ));
        let chassis_half_extents = Vec3::new(half_width, height * 0.5, length * 0.5);
        let chassis_center_local = Vec3::new(
            0.0,
            t.body_origin_height_m + height * 0.5 - t.cog_height_m,
            0.0,
        );

        let prototype = crate::assets::prototype_lookup(car.car_id.as_str());
        let gear_ratios = prototype
            .and_then(|p| p.gear_ratios.as_ref())
            .filter(|g| {
                g.len() >= 2
                    && g.iter()
                        .all(|r| r.is_finite() && *r > 0.5 && *r < 30.0)
            })
            .map(|g| g.iter().map(|r| 1.0 / r).collect::<Vec<_>>())
            .unwrap_or_else(|| {
                let g = m.gear_ratios();
                if g.is_empty() {
                    vec![0.09, 0.13, 0.16, 0.19, 0.22]
                } else {
                    g
                }
            });
        // 资产没有倒档列；用一档反向比作为显式假设（倒档速比与一档接近）。
        let reverse_ratio_inverse = gear_ratios.first().copied().unwrap_or(0.09);

        // 阻力面积：原型数据优先；否则 Cd≈0.30 × 迎风面积（0.85·宽·高），
        // 夹在 [0.30, 1.2] m²。原来全车共用 0.9 m²， 小车（A110/S2000）
        // 被严重高估，导致极速偏低。
        let drag_area_m2 = prototype
            .and_then(|p| p.drag_area_m2)
            .filter(|v| v.is_finite() && *v > 0.05)
            .unwrap_or_else(|| {
                (0.30 * 0.85 * (2.0 * half_width) * height).clamp(0.30, 1.2)
            });

        // 下压力：资产值视为 80 m/s 参考速度下的绝对值，先按车种钳到物理量级
        // （见 `downforce_ref_cap_ratio`），前后分配沿用资产比例。
        let (downforce_front_n, downforce_rear_n, downforce_max_n) = {
            let f = m.front_downforce_n.unwrap_or(0.0).max(0.0);
            let r = m.rear_downforce_n.unwrap_or(0.0).max(0.0);
            let cap = downforce_ref_cap_ratio(t.class) * mass_kg * GRAVITY;
            let total = f + r;
            let scale = if total > cap && total > 0.0 { cap / total } else { 1.0 };
            (f * scale, r * scale, cap)
        };

        // 怠速/断油转速优先用原型真值：资产里这两个值经常被抬到
        // 1500-2000 / 7500-8300 rpm，会把 torque_shape 在转速轴上
        // 拉伸，使真实峰值扭矩转速落到形状曲线的低值区。
        let idle_rad_s = prototype
            .and_then(|p| p.idle_rpm)
            .filter(|v| *v > 100.0 && *v < 3000.0)
            .map(|rpm| rpm * std::f32::consts::TAU / 60.0)
            .unwrap_or_else(|| m.engine_idle_speed_rad_s.unwrap_or(100.0));
        let redline_rad_s = prototype
            .and_then(|p| p.redline_rpm)
            .filter(|v| *v > 1500.0 && *v < 12000.0)
            .map(|rpm| rpm * std::f32::consts::TAU / 60.0)
            .unwrap_or_else(|| m.engine_max_speed_rad_s.unwrap_or(700.0));
        let peak_torque_nm = prototype
            .and_then(|p| p.peak_torque_nm)
            .filter(|t| t.is_finite() && *t > 0.0)
            .or_else(|| m.engine_torque_nm.filter(|t| t.is_finite() && *t > 0.0))
            .unwrap_or(320.0);
        // 扭矩形状优先级：显式 TOML `torque_shape` > 资产实测曲线 > 按发动机
        // 规格合成的形状。后者只在完全没有实测数据时兜底，不改变现车标定。
        let torque_shape = prototype
            .and_then(|p| p.torque_shape.as_ref())
            .filter(|v| !v.is_empty())
            .cloned()
            .or_else(|| {
                car.curve
                    .as_ref()
                    .map(|c| c.normalized())
                    .filter(|v| !v.is_empty())
            })
            .unwrap_or_else(|| {
                let spec = EngineSpec {
                    cylinders: prototype
                        .and_then(|p| p.engine_cylinders)
                        .unwrap_or(4),
                    engine_type: prototype.and_then(|p| p.engine_type).unwrap_or_default(),
                    displacement_l: prototype.and_then(|p| p.engine_displacement_l),
                    idle_rpm: idle_rad_s * 60.0 / std::f32::consts::TAU,
                    redline_rpm: redline_rad_s * 60.0 / std::f32::consts::TAU,
                    peak_torque_rpm: prototype.and_then(|p| p.peak_torque_rpm),
                    peak_torque_nm: Some(peak_torque_nm),
                };
                synthesize_torque_shape(&spec, DEFAULT_TORQUE_SHAPE_SAMPLES)
            });

        let traction_control = prototype
            .and_then(|p| p.traction_control)
            .unwrap_or(false);

        Self {
            mass_kg,
            sprung_kg,
            wheelbase_m,
            half_track_front_m,
            half_track_rear_m,
            cg_height_m: t.cog_height_m,
            cg_z_m: t.cg_z_m,
            body_origin_height_m: t.body_origin_height_m,
            wheel_radius_front_m: t.wheel_radius_front_m,
            wheel_radius_rear_m: t.wheel_radius_rear_m,
            spring_front_n_per_m: t.front.spring_n_per_m,
            spring_rear_n_per_m: t.rear.spring_n_per_m,
            arb_front_n_per_m: t.front.arb_n_per_m,
            arb_rear_n_per_m: t.rear.arb_n_per_m,
            camber_front_rad: axles[0].linkage.camber,
            camber_rear_rad: axles[1].linkage.camber,
            axles,
            drag_area_m2,
            downforce_front_n: downforce_front_n,
            downforce_rear_n: downforce_rear_n,
            downforce_max_n,
            max_steer_rad,
            ackermann_factor: match t.class {
                // F1/方程式为改善低速转弯半径，常接近阿克曼；GT 偏运动化；街车/房车居中。
                crate::tuning::CarClass::Formula => 0.85,
                crate::tuning::CarClass::GT => 0.55,
                crate::tuning::CarClass::Touring => 0.6,
                crate::tuning::CarClass::Heavy => 0.5,
            },
            drive,
            gear_ratios,
            traction_control,
            reverse_ratio_inverse,
            idle_rad_s,
            redline_rad_s,
            torque_shape,
            peak_torque_nm,
            wheel_positions: shoes,
            wheel_mount_height_m: mount_height,
            // 限滑差速器先验：方程式/GT 常用机械 LSD（锁止率 0.4，预载 25 N·m），
            // 房车/重车多为开放式（资产无规格，保持 Open 以免改变标定基线）。
            axle_differential: match t.class {
                crate::tuning::CarClass::Formula | crate::tuning::CarClass::GT => {
                    super::differential::Differential::LimitedSlip {
                        lock_ratio: 0.4,
                        preload_nm: 25.0,
                    }
                }
                crate::tuning::CarClass::Touring | crate::tuning::CarClass::Heavy => {
                    super::differential::Differential::Open
                }
            },
            center_differential: if drive == DriveLayout::All {
                Some(super::differential::Differential::Open)
            } else {
                None
            },
            susp_rest_len,
            inertia,
            chassis_half_extents,
            chassis_center_local,
            damper_front: t.front.damper_critical_ratio,
            damper_rear: t.rear.damper_critical_ratio,
            roll_center_front: t.front.roll_center_m,
            roll_center_rear: t.rear.roll_center_m,
            bump_steer_per_m: t.front.bump_steer_per_m,
            wheel_width_front_m: t.wheel_width_front_m,
            wheel_width_rear_m: t.wheel_width_rear_m,
            tire_shoulder_radius_front_m: 0.0,
            tire_shoulder_radius_rear_m: 0.0,
        }
    }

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
    /// 刷子模型的归一化滑移大小 `φ`：<1 附着、≥1 全滑移。
    /// HUD 用它画"抓地条"，也是打滑特效的判据。
    pub phi: f32,
    /// 诊断：总轮胎力矩（N·m），绕接触法向（拖距 + 切向分布）。
    pub tire_mz_nm: f32,
    /// 诊断：切向力分布分量（N·m），含横向/纵向分布，不单是 turn-slip。
    pub turn_mz_nm: f32,
    /// 诊断：Σ逐截面切向力 − 单点总力（N）；应接近 0。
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
    params: CarParams,
    state: VehicleState,
    drivetrain: Drivetrain,
    /// 刷子轮胎模型（每台车按自己的轮胎档案构造）
    brush: BrushTire,
    /// 单点/胎体集总切向挠度状态：高速解析回退分支的小胎体/带束层松弛层，
    /// 也保留给数值兜底（与旧单点 oracle 兼容）。
    tire_carcass_state: [TirePatchState; 4],
    /// 逐截面分布式印迹状态 `[每轮][DiscPatch 5 截面]`；每个截面沿滚动方向
    /// 固定 `FOOTPRINT_NX` 个刷毛单元（总力/力矩的主要驱动）。
    tire_slice_state: [[FootprintSliceState; 5]; 4],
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

    pub fn new(car: &CarData) -> Self {
        Self::with_wheel(car, None)
    }

    /// 用从 GLB 量出来的轮子几何构造（推荐：轮径/胎宽是真实的）。
    pub fn with_wheel(car: &CarData, wheel: Option<crate::assets::WheelGeometry>) -> Self {
        Self::with_wheel_and_body(car, wheel, None, None, None)
    }

    /// 用轮胎几何 + 车身半宽 + 轴位 z 构造（推荐：轮位与轮拱对齐）。
    pub fn with_wheel_and_body(
        car: &CarData,
        wheel: Option<crate::assets::WheelGeometry>,
        body_half_width_m: Option<f32>,
        axle_z: Option<(f32, f32)>,
        body_dims_m: Option<(f32, f32, f32)>,
    ) -> Self {
        let params = CarParams::from_car_full(car, wheel, body_half_width_m, axle_z, body_dims_m);
        let drivetrain = Drivetrain::new(&params);
        // 刷子模型用这台车的真实轮胎档案（GLB 量到的几何 + 型号对应的真实规格）
        let mut profile = crate::tire_profile::build_profile(
            car.car_id.as_str(),
            wheel.map(|w| (w.front.radius_m, w.front.width_m)),
        );
        if car.curve.is_some() {
            crate::assets::prototype::apply_tire(&mut profile, car.car_id.as_str());
        }
        // 名义单轮载荷基准必须贯穿 BrushTire 构造（刷毛刚度反解）与运行时
        // 调用（μ 载荷敏感、印迹半长、峰值滑移）：两者取同一个 mass·g/4。
        let nominal_fz = (params.mass_kg * GRAVITY / 4.0).max(1.0);
        let brush = BrushTire::new(profile, nominal_fz);
        // 射线从支点向下打，长度必须覆盖"最长的悬挂 + 下落余量"。
        // 用四轮里最大的 rest_len，加 0.6 m 余量（车轮离地/车体抬高时也能摸到地面）。
        // 太短会让车轮"看不见地面"→ 载荷归零 → 车穿过地面。
        Self {
            state: VehicleState {
                rpm: params.idle_rad_s,
                ..Default::default()
            },
            params,
            chassis_contacts: Vec::with_capacity(super::chassis::MAX_CHASSIS_CONTACTS),
            drivetrain,
            brush,
            tire_carcass_state: [TirePatchState::default(); 4],
            tire_slice_state: [[FootprintSliceState::default(); 5]; 4],
            wheel_candidates: Vec::with_capacity(64),
            thermal: [super::thermal::ThermalState::cold(); 4],
        }
    }

    /// Configure spring, linkage and valves independently per axle (0 front, 1 rear).
    pub fn suspension_mut(&mut self, axle: usize) -> &mut Axle {
        &mut self.params.axles[axle]
    }

    pub fn params(&self) -> &CarParams {
        &self.params
    }

    /// 可变参数访问：仅用于初始化/覆盖先验（如差速器型号），不要在正常驾驶中修改。
    pub fn params_mut(&mut self) -> &mut CarParams {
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

    /// 这台车的刷子轮胎模型（含型号对应的真实规格与 μ）。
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
        let slices = &self.state.wheels[wheel].slices;
        let mut num = [0.0f32; 2];
        let mut den = 0.0f32;
        for (k, s) in slices.iter().enumerate() {
            if s.load_n > 1.0 {
                let u = self.tire_slice_state[wheel][k].mean_deflection();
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
        self.tire_slice_state[wheel][slice.min(4)].mean_deflection()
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
        self.tire_carcass_state = [TirePatchState::default(); 4];
        self.tire_slice_state = [[FootprintSliceState::default(); 5]; 4];
    }

    /// 固定步长推进。默认 `dt = 1.0 / SUBSTEP_HZ`（1000 Hz）；模型在
    /// 600–1000 Hz 定步长下稳定（dt ∈ [0.001, 1/600]）。
    pub fn step(&mut self, world: &dyn SurfaceProbe, input: &VehicleInput, dt: f32) {
        debug_assert!(
            dt.is_finite()
                && dt >= 1.0 / SUBSTEP_HZ - 1e-6
                && dt <= 1.0 / 600.0 + 1e-6,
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
        // 路面系数 `surface_scale` 从该轮接触截面的载荷加权平均取（与轮胎力同源）；
        // TARMAC = 1.0 时与旧值一致，低附着面 TC 前馈随之下调。
        let mut traction_cap_n = [0.0f32; 4];
        let mut slip_target = 0.0f32;
        for i in 0..4 {
            if self.params.is_driven(i) {
                let fz = self.state.wheels[i].load_n.max(0.0);
                if fz > 1.0 {
                    let mut num = 0.0f32;
                    let mut den = 0.0f32;
                    for s in self.state.wheels[i].slices.iter() {
                        if s.load_n > 1.0 {
                            num += s.load_n * s.surface_scale;
                            den += s.load_n;
                        }
                    }
                    let surface_scale = if den > 0.0 { num / den } else { 1.0 };
                    // 限扭目标取峰值附着的 96%：略低于峰值时轮胎工作点在
                    // 上升段（力-滑移斜率 > 0），轮速对附着上限是稳定的；
                    // 若正好卡在 100% 峰值，峰值两侧的力都 < 驱动力 → 任一
                    // 扰动都让轮子滑到下降段甚至正负抖动（AWD 大齿比车原地抖）。
                    traction_cap_n[i] =
                        TRACTION_CAP_FRACTION
                            * self.brush.mu_for_load(fz)
                            * self.thermal[i].tire_mu_multiplier()
                            * fz
                            * surface_scale;
                    let st = self.brush.peak_slip_ratio(fz);
                    slip_target = if slip_target <= 0.0 { st } else { slip_target.min(st) };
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
        let body_fwd = self.state.rotation * Vec3::Z;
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
            let normal = w.normal;
            let point = w.point;
            let fz = w.load_n;
            let mut ground = Vec3::ZERO;
            let mut tire_moment = Vec3::ZERO;
            let mut turn_mz = 0.0;
            let mut applied_sum = Vec3::ZERO;
            let mut applied_sum_unprojected = Vec3::ZERO;
            // 本子步胎面滑移耗散功率（W）。接触分支里算，离地时为 0。
            let mut tire_slip_power_w = 0.0f32;
            // 制动/手刹的扭矩上限与轮胎力用同一个载荷敏感 μ，
            // 否则重载时刹车能推过轮胎实际摩擦圆，简化 ABS 就失效了。
            // 胎温/胎压乘子也并入这里，与轮胎力保持同一基准。
            let tire_mu_mult = self.thermal[i].tire_mu_multiplier();
            let brake_mu = self.brush.mu_for_load(fz) * surface_scale * tire_mu_mult;
            // 驱动/制动/手刹扭矩先算出来：轮速隐式更新会用到。
            let mut brake_power_w = 0.0f32;
            // 驱动 / 制动扭矩
            let mut wheel_torque = 0.0;
            if self.params.is_driven(i) {
                // 红线保护已改到传动系发动机侧软限转（`redline_torque_factor`）；
                // 这里不再逐轮硬切，避免开式差速器单侧空转误伤好轮。
                wheel_torque += drive_torque[i];
            }
            if input.brake > 0.0 {
                // 简化 ABS：制动扭矩按「卡钳能用到的附着」给上限，
                // 而不是直接给满附着；0.92 是干沥青 ABS 循环 + EBD 分配损失。
                let brake_fade = self.thermal[i].brake_fade_multiplier();
                let brake_torque =
                    input.brake * 0.92 * brake_mu * brake_fade * fz * r * w.spin_vel.signum();
                wheel_torque -= brake_torque;
                brake_power_w = (brake_torque * w.spin_vel).abs();
            }
            if i >= 2 {
                wheel_torque -= input.handbrake * 4.0 * brake_mu * fz * r * w.spin_vel.signum();
            }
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
            if w.contact {
                let wheel_dir = yaw * Vec3::Z;
                let fwd = (wheel_dir - normal * wheel_dir.dot(normal)).normalize_or(body_fwd);
                let right = normal.cross(fwd).normalize_or(Vec3::X);
                let v_point = self.state.velocity
                    + self
                        .state
                        .angular_velocity
                        .cross(point - self.state.position)
                    + relative_velocity;
                let v_long = v_point.dot(fwd);
                let v_lat = v_point.dot(right);
                let v_sx = w.spin_vel * r - v_long;
                w.slip_angle = v_lat.atan2(v_long.abs());
                w.slip_ratio = (v_sx / v_long.abs().max(2.0)).clamp(-1.5, 1.5);
                w.slide_speed = v_sx.hypot(v_lat);
                let surface_mu = surface_scale * tire_mu_mult;
                // 负 camber = 轮胎顶部朝车内侧。轮轴右侧抬起（tilt>0）时
                // 右轮顶部朝左 = 内侧（负 camber），左轮则是正 camber。
                let camber_rad = -w.tilt_rad * if i % 2 == 1 { 1.0 } else { -1.0 };
                let mut patch_input = TireInput {
                    v_long,
                    v_lat,
                    wheel_surface_speed: w.spin_vel * r,
                    fz,
                    surface_mu_scale: surface_mu,
                    camber_rad,
                };
                // 轮速耦合：线性化后向 Euler，切线/当前一步力来自**实际**驱动
                // 分支（分布式印迹 + 高速回退的混合），用 ±eps 的局部有限差分
                // 求 dFx/d(ωR)。这样残余胎面力会被轮速自由度正确吸收，不会
                // 出现旧单点/分布式力不一致导致的低速“幽灵驱动力”。
                let omega_old = w.spin_vel;
                let l_long = self.brush.relax_length_long();
                let l_lat = self.brush.relax_length_lat();
                let ws_old = omega_old * r;
                let a_wheel = self.brush.contact_half_length_at(fz);
                let v_roll_old = v_long.abs();
                let dist_weight_old = footprint_blend_weight(a_wheel, v_roll_old, dt);

                let slices = w.slices;
                let active_load: f32 = slices
                    .iter()
                    .map(|s| if s.load_n > 1.0 { s.load_n } else { 0.0 })
                    .sum();
                let v_ref_inst = v_long.abs();

                let eps_ws = (ws_old.abs() * 1e-3).max(2e-3);
                let ws_trials = [ws_old, ws_old + eps_ws, ws_old - eps_ws];
                let mut carcass_trials = [self.tire_carcass_state[i]; 3];
                let mut carcass_fx = [0.0f32; 3];
                let mut sx_c_trials = [0.0f32; 3];
                let mut sy_c_trials = [0.0f32; 3];
                for t in 0..3 {
                    let ti = TireInput {
                        wheel_surface_speed: ws_trials[t],
                        ..patch_input
                    };
                    let resp = self.brush.step_patch(&mut carcass_trials[t], ti, dt);
                    carcass_fx[t] = resp.force.fx;
                    sx_c_trials[t] = carcass_trials[t].u[0] / l_long;
                    sy_c_trials[t] = carcass_trials[t].u[1] / l_lat;
                }
                let mut fx_trials = [0.0f32; 3];
                if active_load <= 1.0 {
                    fx_trials = carcass_fx;
                } else {
                    for (k, s) in slices.iter().enumerate() {
                        if s.load_n <= 1.0 || s.feature == ContactFeature::EndCap {
                            continue;
                        }
                        let n = s.normal;
                        let fwd_i = (wheel_dir - n * wheel_dir.dot(n)).normalize_or(body_fwd);
                        let right_i = n.cross(fwd_i).normalize_or(Vec3::X);
                        let v_point_i = self.state.velocity
                            + self
                                .state
                                .angular_velocity
                                .cross(s.point - self.state.position)
                            + relative_velocity;
                        let v_long_i = v_point_i.dot(fwd_i);
                        let v_lat_i = v_point_i.dot(right_i);
                        let slice_mu = s.surface_scale * tire_mu_mult;
                        let v_lat_grad = self.state.angular_velocity.dot(n);
                        let load_frac = (s.load_n / fz.max(1.0)).clamp(0.0, 1.0);
                        let (delta_sx, delta_sy) = if v_ref_inst > 1e-6 {
                            (
                                -(v_long_i - v_long) / v_ref_inst,
                                -(v_lat_i - v_lat) / v_ref_inst,
                            )
                        } else {
                            (0.0, 0.0)
                        };
                        for t in 0..3 {
                            let mut st_copy = self.tire_slice_state[i][k];
                            let fp_input = FootprintInput {
                                v_long: v_long_i,
                                v_lat: v_lat_i,
                                v_lat_grad,
                                wheel_surface_speed: ws_trials[t],
                                fz_total: fz,
                                fz_slice: s.load_n,
                                surface_mu_scale: slice_mu,
                                camber_rad,
                            };
                            let dist = self.brush.step_footprint_slice(
                                &mut st_copy,
                                fp_input,
                                dt,
                            );
                            let fb = self.brush.force_from_normalized_slip(
                                sx_c_trials[t] + delta_sx,
                                sy_c_trials[t] + delta_sy,
                                fz,
                                slice_mu,
                                camber_rad,
                            );
                            let f_vec = (fwd_i * fb.fx + right_i * fb.fy)
                                * (load_frac * (1.0 - dist_weight_old))
                                + (fwd_i * dist.fx + right_i * dist.fy) * dist_weight_old;
                            fx_trials[t] += f_vec.dot(fwd);
                        }
                    }
                }
                let fx_step_old = fx_trials[0];
                let mut tangent = (fx_trials[1] - fx_trials[2]) / (2.0 * eps_ws);
                if !tangent.is_finite() || tangent < 0.0 {
                    // 数值退化时退回解析/胎体刚度量级（保守正阻尼）。
                    let state_old = self.tire_carcass_state[i];
                    let old_resp = self.brush.state_response(&state_old, patch_input);
                    let k_long = v_long.abs() / l_long;
                    let d = 1.0 + dt * k_long;
                    tangent = (old_resp.dfx_ds / l_long).max(0.0) * dt / d;
                }
                let denom = inertia_w + dt * r * r * tangent;
                // 轮速隐式更新保留旧 `fx * r` 标称半径力臂：推广为接触点叉乘
                // 力矩会引入胎体下沉深度（h = r - depth）与圆角胎肩径向差异，
                // 使平坦路面结果改变，故先保持现有标定；待后续再几何化。
                let omega = omega_old + dt * (wheel_torque - fx_step_old * r) / denom.max(1e-6);
                w.spin_vel = if omega.is_finite() { omega } else { omega_old };
                let wheel_surface_speed = w.spin_vel * r;
                patch_input.wheel_surface_speed = wheel_surface_speed;
                // 1–2 个集总胎体/带束层松弛层（每轮一个 TirePatchState），
                // 同时作为高速解析回退分支的低通滑移状态。
                let carcass_resp = self
                    .brush
                    .step_patch(&mut self.tire_carcass_state[i], patch_input, dt);
                let brush = carcass_resp.force;
                let sx_c = self.tire_carcass_state[i].u[0] / l_long;
                let sy_c = self.tire_carcass_state[i].u[1] / l_lat;

                // 速度自适应：印迹在 1 kHz 下的等效驻留步数 (2a/|v_long|)·SUBSTEP_HZ。
                // 高速时印迹一个子步就扫完，用解析稳态 + 胎体松弛回退；
                // 低/中速完全用分布式印迹，中间平滑 crossfade。
                let v_roll = v_long.abs();
                let dist_weight = footprint_blend_weight(a_wheel, v_roll, dt);
                let (sx_center_inst, sy_center_inst) = if v_ref_inst > 1e-6 {
                    (
                        (wheel_surface_speed - v_long) / v_ref_inst,
                        -v_lat / v_ref_inst,
                    )
                } else {
                    (0.0, 0.0)
                };

                let mut phi_num = 0.0f32;
                for (k, s) in slices.iter().enumerate() {
                    if s.load_n <= 1.0 {
                        self.tire_slice_state[i][k].clear();
                        if s.load_n > 0.0 {
                            // 微载荷：只承担法向，不拿切向力，也不留切向状态。
                            let ground_i = s.normal * s.load_n;
                            let arm = s.point - center;
                            ground += ground_i;
                            tire_moment += arm.cross(ground_i);
                        }
                        continue;
                    }
                    if s.feature == ContactFeature::EndCap {
                        // 端面/胎侧只承担法向，不施加胎面刷子切向力。
                        let ground_i = s.normal * s.load_n;
                        let arm = s.point - center;
                        ground += ground_i;
                        tire_moment += arm.cross(ground_i);
                        continue;
                    }
                    let n = s.normal;
                    let fwd_i = (wheel_dir - n * wheel_dir.dot(n)).normalize_or(body_fwd);
                    let right_i = n.cross(fwd_i).normalize_or(Vec3::X);
                    let v_point_i = self.state.velocity
                        + self
                            .state
                            .angular_velocity
                            .cross(s.point - self.state.position)
                        + relative_velocity;
                    let v_long_i = v_point_i.dot(fwd_i);
                    let v_lat_i = v_point_i.dot(right_i);
                    let slice_mu = s.surface_scale * tire_mu_mult;
                    let v_lat_grad = self.state.angular_velocity.dot(n);

                    // 分布式 2D 接触印迹瞬态（主分支）。
                    let fp_input = FootprintInput {
                        v_long: v_long_i,
                        v_lat: v_lat_i,
                        v_lat_grad,
                        wheel_surface_speed,
                        fz_total: fz,
                        fz_slice: s.load_n,
                        surface_mu_scale: slice_mu,
                        camber_rad,
                    };
                    let dist = self.brush.step_footprint_slice(
                        &mut self.tire_slice_state[i][k],
                        fp_input,
                        dt,
                    );

                    // 高速解析稳态回退分支：以胎体松弛滑移为基准，加上该切片
                    // 局部速度相对轮心的一阶差（保留 yaw/turn-slip 分布）。
                    let load_frac = (s.load_n / fz.max(1.0)).clamp(0.0, 1.0);
                    let (delta_sx, delta_sy) = if v_ref_inst > 1e-6 {
                        let sx_i = (wheel_surface_speed - v_long_i) / v_ref_inst;
                        let sy_i = -v_lat_i / v_ref_inst;
                        (sx_i - sx_center_inst, sy_i - sy_center_inst)
                    } else {
                        (0.0, 0.0)
                    };
                    let fb = self.brush.force_from_normalized_slip(
                        sx_c + delta_sx,
                        sy_c + delta_sy,
                        fz,
                        slice_mu,
                        camber_rad,
                    );
                    // 解析 oracle 按正向滚动定义，倒车时回正力矩相对车体坐标反号。
                    let mut fb_mz = if v_long_i < 0.0 { -fb.mz } else { fb.mz };
                    // 高速回退分支补回 turn-slip 的一阶解析力矩：
                    // sy(x)=sy0 - v_lat_grad·x/|v_long| 在小/中滑移下产生
                    // Mz = -(a²/3)·(dFy/dsy)·v_lat_grad/|v_long|（分布刚度
                    // 均匀时 x² 加权均值为 a²/3）。
                    if v_ref_inst > 1e-6
                        && v_lat_grad.abs() > 1e-9
                        && dist_weight < 1.0
                    {
                        let sy_fb = sy_c + delta_sy;
                        let h = 1e-3f32;
                        let fyp = self
                            .brush
                            .force_from_normalized_slip(
                                sx_c + delta_sx,
                                sy_fb + h,
                                fz,
                                slice_mu,
                                camber_rad,
                            )
                            .fy;
                        let fym = self
                            .brush
                            .force_from_normalized_slip(
                                sx_c + delta_sx,
                                sy_fb - h,
                                fz,
                                slice_mu,
                                camber_rad,
                            )
                            .fy;
                        let dfy_dsy = (fyp - fym) / (2.0 * h);
                        let a_contact = self.brush.contact_half_length_at(fz);
                        let mz_turn =
                            -(a_contact * a_contact / 3.0) * dfy_dsy * v_lat_grad / v_ref_inst;
                        if mz_turn.is_finite() {
                            fb_mz += mz_turn;
                        }
                    }

                    let fw_unprojected = (fwd_i * fb.fx + right_i * fb.fy)
                        * (load_frac * (1.0 - dist_weight))
                        + (fwd_i * dist.fx + right_i * dist.fy) * dist_weight;
                    // 投影回截面切平面；法向支撑严格由 load_n 决定。
                    let fw = fw_unprojected - n * fw_unprojected.dot(n);
                    let mz_k = fb_mz * load_frac * (1.0 - dist_weight)
                        + dist.mz * dist_weight;
                    applied_sum += fw;
                    applied_sum_unprojected += fw_unprojected;
                    let arm = s.point - center;
                    let ground_i = n * s.load_n + fw;
                    ground += ground_i;
                    // 接触力作用点矩 + 切片内部沿滚动方向的分布力矩（气动拖距）。
                    tire_moment += arm.cross(ground_i) + n * mz_k;
                    // 诊断 turn-slip 分量：跨宽度分布 + 分布式纵向分布力矩
                    // （回退分支的解析 trail 只进总 Mz，不混入 turn_mz 诊断）。
                    turn_mz += arm.cross(fw).dot(n) + dist.mz * dist_weight;
                    phi_num += (fb.phi * (1.0 - dist_weight) + dist.phi * dist_weight)
                        * load_frac;
                }
                if active_load > 1.0 {
                    w.phi = if phi_num.is_finite() {
                        phi_num.clamp(0.0, 16.0)
                    } else {
                        0.0
                    };
                }
                if active_load <= 1.0 {
                    // 没有 active 截面：总切向力施加在加权接触点，法向仍按截面求和。
                    let ground_f =
                        fwd * brush.fx + right * brush.fy;
                    let arm = point - center;
                    ground += ground_f;
                    tire_moment += arm.cross(ground_f) + normal * brush.mz;
                    applied_sum += ground_f;
                    applied_sum_unprojected += ground_f;
                    turn_mz += arm.cross(ground_f).dot(normal);
                    w.phi = if brush.phi.is_finite() {
                        brush.phi.clamp(0.0, 16.0)
                    } else {
                        0.0
                    };
                }
                let mz_total = tire_moment.dot(normal);
                // 真实的切向投影残差（投影前逐截面力和 - 投影后总和），
                // 而不是 applied_sum 与自身的恒零比较。
                let slice_force_error = applied_sum - applied_sum_unprojected;
                let applied_normal_n = ground.dot(normal);
                let roll = -ROLLING_RESISTANCE
                    * (1.0 + rolling * 6.0)
                    * fz
                    * (v_long / 0.1).tanh();
                let roll_f = fwd * roll;
                ground += roll_f;
                tire_moment += (point - center).cross(roll_f);
                w.force_long_n = applied_sum.dot(fwd) + roll;
                w.force_lat_n = applied_sum.dot(right);
                w.tire_mz_nm = mz_total;
                w.turn_mz_nm = turn_mz;
                w.slice_force_error_n = slice_force_error;
                w.applied_normal_n = applied_normal_n;
                // 胎面滑移耗散功率（W）：水平合力 × 滑动速度。
                let horizontal = ground - normal * ground.dot(normal);
                tire_slip_power_w = (horizontal.length() * w.slide_speed).max(0.0);
            } else {
                self.tire_carcass_state[i] = TirePatchState::default();
                self.tire_slice_state[i] = [FootprintSliceState::default(); 5];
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
            }
            // Axial component accelerates the hub. Transverse reactions and the
            // contact moment about the hub pass through the suspension links.
            hub_force[i] = ground.dot(up) - w.suspension_force_n;
            ground_force[i] = ground;
            contact_moment[i] = tire_moment;
            // 离地时轮速只受驱动/制动扭矩作用；接地轮速已在上面与胎面挠度
            // 耦合做了线性化后向 Euler 隐式更新。
            if !w.contact {
                w.spin_vel += wheel_torque * dt / inertia_w.max(1e-6);
            }
            // 热状态：胎面滑移功率加热轮胎，制动功率加热刹车盘；轮胎散热
            // 叠加快速迎面气流的强制冷却，并且复位不会瞬间清零温度。
            let airspeed_mps = self.state.velocity.length();
            self.thermal[i].step_with_airspeed(
                tire_slip_power_w,
                brake_power_w,
                airspeed_mps,
                dt,
            );
            w.tire_temp_c = self.thermal[i].tire_temp_c;
            w.brake_temp_c = self.thermal[i].brake_temp_c;
            w.tire_mu_multiplier = self.thermal[i].tire_mu_multiplier();
            w.brake_fade = self.thermal[i].brake_fade_multiplier();
            // 轮速已在上面完成隐式更新，这里只推进轮上转角相位。
            let omega = w.spin_vel;
            w.spin = (w.spin + omega * dt).rem_euclid(std::f32::consts::TAU);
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
        if speed_sq.is_finite()
            && speed_sq > 1e-6
            && total_k.is_finite()
            && total_k > 0.0
        {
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
            let mut pose = axle
                .linkage
                .pose(side, q[i] - sag, q[i ^ 1] - sag);
            // 几何算完后把静态下沉加回垂直偏移：轮心相对车身的绝对位置仍然
            // 由 `compression_m` 决定。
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
    use super::{
        CarParams, DEFAULT_TORQUE_SHAPE_SAMPLES, FOOTPRINT_DISTRIBUTED_STEPS,
        FOOTPRINT_FALLBACK_STEPS, footprint_blend_weight,
    };
    use crate::assets::{CarData, Mech, MechFile};

    fn synthetic_car(id: &str) -> CarData {
        CarData {
            car_id: id.to_string(),
            mech: MechFile {
                named: Mech {
                    mass_kg: Some(1200.0),
                    drive_layout: Some("Rear".into()),
                    ..Default::default()
                },
            },
            sim_mech: None,
            curve: None,
        }
    }

    #[test]
    fn missing_curve_falls_back_to_synthesized_torque_shape() {
        let car = synthetic_car("unit_test_no_curve_car");
        let p = CarParams::from_car(&car);
        assert_eq!(p.torque_shape.len(), DEFAULT_TORQUE_SHAPE_SAMPLES);
        assert!(
            p.torque_shape
                .iter()
                .all(|v| v.is_finite() && *v >= 0.0 && *v <= 1.0)
        );
        let max = p.torque_shape.iter().copied().fold(0.0f32, f32::max);
        assert!((max - 1.0).abs() < 1e-5, "max={max}");
        assert!(p.peak_torque_nm > 0.0);
        assert!(!p.traction_control, "默认应关闭 TC");
    }

    #[test]
    fn explicit_config_torque_shape_wins_without_asset_curve() {
        // `doff` 在 vehicles.toml 里有显式 torque_shape 与 peak_torque_nm。
        let car = synthetic_car("doff");
        let p = CarParams::from_car(&car);
        let cfg = crate::vehicle_config::lookup("doff").expect("doff config");
        assert_eq!(
            Some(&p.torque_shape),
            cfg.torque_shape.as_ref(),
            "显式配置的 torque_shape 应优先于合成回退"
        );
        assert_eq!(p.peak_torque_nm, 350.0);
    }

    #[test]
    fn footprint_blend_weight_continuous_with_steps_thresholds() {
        let a = 0.12f32;
        let dt = 0.001f32;
        let speed_at = |steps: f32| 2.0 * a / (steps * dt);
        assert_eq!(footprint_blend_weight(a, 1e9, dt), 0.0);
        assert_eq!(footprint_blend_weight(a, speed_at(FOOTPRINT_DISTRIBUTED_STEPS + 1.0), dt), 1.0);
        let mut prev = 0.0f32;
        // 按驻留步数从低到高扫描（步数越高 → 越偏分布式）
        for i in 0..=40 {
            let steps = FOOTPRINT_FALLBACK_STEPS
                + (FOOTPRINT_DISTRIBUTED_STEPS - FOOTPRINT_FALLBACK_STEPS) * i as f32 / 40.0;
            let vx = 2.0 * a / (steps * dt);
            let w = footprint_blend_weight(a, vx, dt);
            assert!((0.0..=1.0).contains(&w));
            assert!(w + 1e-6 >= prev, "blend 应随驻留步数单调增: {prev} -> {w}");
            prev = w;
        }
        // 精确阈值处：<= fallback 步数走回退，>= distributed 步数走分布式。
        assert_eq!(
            footprint_blend_weight(a, speed_at(FOOTPRINT_FALLBACK_STEPS), dt),
            0.0
        );
        assert_eq!(
            footprint_blend_weight(a, speed_at(FOOTPRINT_DISTRIBUTED_STEPS), dt),
            1.0
        );
        // 零/静止速度走分布式（不触发高速回退）
        assert_eq!(footprint_blend_weight(a, 0.0, dt), 1.0);
    }
}
