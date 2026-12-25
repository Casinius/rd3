//! Two masses per corner. Only the axial wheel motion has independent inertia.
//! All tuning here is a class prior unless provided by CarTuning.
mod geometry;
pub mod spring;
use super::vehicle::GRAVITY;
use crate::tuning::{CarClass, CarTuning, SPRUNG_FRACTION, front_fraction};
pub use geometry::{Geometry, Linkage, WheelPose};
use spring::*;
use std::sync::Arc;

#[derive(Debug, Clone, Copy)]
pub struct Valve {
    pub low: f32,
    pub high: f32,
    pub knee_mps: f32,
}
impl Valve {
    fn force(self, v: f32) -> f32 {
        self.low * v.min(self.knee_mps) + self.high * (v - self.knee_mps).max(0.0)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Stop {
    pub limit_m: f32,
    pub cushion_m: f32,
    pub end_force_n: f32,
    pub damping: f32,
}
impl Stop {
    fn force(self, x: f32, v: f32) -> f32 {
        let fraction = ((x - self.limit_m + self.cushion_m) / self.cushion_m).clamp(0.0, 1.0);
        fraction * fraction * (self.end_force_n + self.damping * v.max(0.0))
    }
}

#[derive(Debug, Clone)]
pub struct Axle {
    pub linkage: Linkage,
    pub spring: Arc<dyn Spring>,
    /// Axle heave spring. Both wheels share its reaction equally.
    pub third: Option<Arc<dyn Spring>>,
    pub motion_ratio: f32,
    pub preload_n: f32,
    /// 静态下沉量（m）：完全伸展位到静平衡位置的距离。
    pub static_sag_m: f32,
    pub compression: Valve,
    pub rebound: Valve,
    pub bump: Stop,
    pub droop: Stop,
    pub unsprung_kg: f32,
    pub tire_rate: f32,
    pub tire_damping: f32,
}

impl Axle {
    pub(crate) fn derive(t: &CarTuning, front: bool, camber: f32) -> Self {
        // 静载荷配比必须与质心纵向位置一致：CG 在 cg_z_m 时，
        // 前轴静载 = m·g·(cg_z - rear_z)/(front_z - rear_z)。
        let bias = match (t.axle_front_z_m, t.axle_rear_z_m) {
            (Some(f), Some(r)) if f > r => {
                ((t.cg_z_m - r) / (f - r)).clamp(0.2, 0.8)
            }
            _ => front_fraction(t.axle_front_z_m.zip(t.axle_rear_z_m)),
        };
        let mass = t.mass_kg * 0.5 * if front { bias } else { 1.0 - bias };
        let unsprung_kg = mass * (1.0 - SPRUNG_FRACTION);
        let preload_n = mass * SPRUNG_FRACTION * GRAVITY;
        let a = if front { &t.front } else { &t.rear };
        let k = a.spring_n_per_m;
        let c = 2.0 * a.damper_critical_ratio * (mass * SPRUNG_FRACTION * k).sqrt();
        let (kind, bump, droop, motion_ratio, deflection) = match t.class {
            _ if t.car_id == "goka" => (Geometry::Rigid, 0.0, 0.0, 1.0, 0.008),
            CarClass::Formula => (Geometry::DoubleWishbone, 0.046, 0.035, 0.75, 0.009),
            CarClass::GT => (Geometry::DoubleWishbone, 0.078, 0.060, 0.85, 0.013),
            CarClass::Touring => (
                if front {
                    Geometry::MacPherson
                } else {
                    Geometry::MultiLink
                },
                0.10,
                0.085,
                0.95,
                0.014,
            ),
            CarClass::Heavy => (Geometry::SolidAxle, 0.14, 0.11, 1.0, 0.020),
        };
        // Known topology overrides, independent of the coarse performance class.
        // Both S2000 generations and the first-generation NSX use double wishbones
        // front/rear; the EP3-generation Civic Type R keeps its MacPherson front
        // but pairs it with a rear reactive-link double wishbone (2001 Honda
        // factbook: マクファーソン式/ダブルウイッシュボーン式). Sources and limits:
        // docs/vehicle-audit/README.md in rbfx host. Hardpoints, motion ratio,
        // rates and damping remain uncalibrated class priors.
        let kind = match (t.car_id.as_str(), front) {
            ("hs2k" | "hnsx", _) => Geometry::DoubleWishbone,
            ("hc06", false) => Geometry::DoubleWishbone,
            // Pajero Evolution E-V55W（道版，gazoo 目录）：前双叉臂螺旋
            // 弹簧、后多连杆（双叉臂式）螺旋弹簧，四轮独立——Heavy 类
            // 的整体桥先验对它不成立。硬点/频率仍是类先验。
            ("doff", true) => Geometry::DoubleWishbone,
            ("doff", false) => Geometry::MultiLink,
            // 350Z（Z33）全代际前后多连杆（Nissan 2007 press kit
            // "independent multi-link suspension"、Edmunds、velocityjournal；
            // 见 sources/nissan-350z-nismo-search.md）。Touring 类前
            // MacPherson 先验不成立；后轴本来就是 MultiLink，写全两轴。
            ("jtra" | "msv3", _) => Geometry::MultiLink,
            _ => kind,
        };
        // Input k is already wheel-equivalent. Convert to element units exactly once.
        let rate = k / (motion_ratio * motion_ratio);
        let spring: Arc<dyn Spring> = match t.class {
            CarClass::Formula => Arc::new(TorsionBar {
                nm_per_rad: rate * 0.15 * 0.15,
                arm_m: 0.15,
            }),
            CarClass::GT => Arc::new(Linear { rate }),
            CarClass::Touring => Arc::new(Progressive {
                rate,
                quadratic: rate * 2.5,
            }),
            CarClass::Heavy => Arc::new(Leaf {
                rate,
                friction_n: preload_n * 0.04,
            }),
        };
        // doff（Pajero Evolution）实车是螺旋弹簧、四轮独立，Heavy 类的
        // Leaf+摩擦预载是整体桥假象；拓扑覆盖（上方）改为独立悬后，
        // 弹簧元素同步换成既有的 Progressive 数学曲线（非 OEM 标定，
        // 与 hs2k 的处理一致）。
        let spring: Arc<dyn Spring> = if t.car_id == "doff" {
            Arc::new(Progressive {
                rate,
                quadratic: rate * 2.5,
            })
        } else {
            spring
        };
        let tire_rate = mass * GRAVITY / deflection;

        // ---- 静态下沉量 ----
        //
        // `q = 0` 是**完全伸展**位置（轮胎刚刚触地、弹簧不受力）。车压上去以后
        // 弹簧要压下去 `sag` 才托住簧上质量，这一压就是真实汽车的静态下沉
        // （公路车 60-90 mm）。以前把 `preload_n` 直接当成 q=0 处的弹簧力，
        // 等于让车"没有重量"地停在设计高度上：静态下沉 0，行程全在压缩侧用，
        // 观感就是车浮在弹簧上、悬挂几乎不动。
        //
        // 这里用二分求出弹簧真正被压缩多少才平衡（渐进弹簧/扭杆不是线性的）。
        // 卡丁/刚性轴没有弹簧，垂直柔度全在轮胎里，不存在悬挂下沉。
        let sag = if kind == Geometry::Rigid {
            0.0
        } else {
            let target = preload_n;
            let (mut lo, mut hi) = (0.0f32, 0.4f32);
            for _ in 0..24 {
                let mid = 0.5 * (lo + hi);
                let f = motion_ratio * spring.force_n(mid * motion_ratio, 0.0);
                if f < target {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            0.5 * (lo + hi)
        };

        // 限位围着**静态位置**定义，所以按 sag 平移：从静平衡算起的行程
        // （压缩 0.10 / 回弹 0.085）保持不变，只是零位从"完全伸展"挪到了
        // q=0。
        let stop = |limit: f32| Stop {
            limit_m: limit,
            cushion_m: (limit * 0.28).max(0.001),
            end_force_n: preload_n * 3.0,
            damping: c,
        };
        Self {
            linkage: Linkage {
                kind,
                half_track: if front {
                    t.half_track_front_m
                } else {
                    t.half_track_rear_m
                },
                camber: if matches!(kind, Geometry::SolidAxle | Geometry::Rigid) {
                    0.0
                } else {
                    // 静态外倾角：资产值是游戏占位值（hc06 −0.18 rad ≈ −10.3°、
                    // hs2k −0.15、jtra −0.10，真实公路车只有 −0.5°..−2.5°），
                    // 硬钳到物理区间 ±3°。原来的 ±0.12（±6.9°）会让四轮一直
                    // 带着 7° 负外倾，camber gain 一上就凭空多出 20% 侧向抓地。
                    camber.clamp(-0.052, 0.017)
                },
                camber_gain: a.camber_gain_per_m,
                bump_steer: a.bump_steer_per_m,
            },
            spring,
            third: if t.class == CarClass::Formula && kind != Geometry::Rigid {
                Some(Arc::new(Linear { rate: 0.4 * k }))
            } else {
                None
            },
            motion_ratio,
            preload_n,
            static_sag_m: sag,
            compression: Valve {
                low: c * 1.125,
                high: c * 0.85,
                knee_mps: 0.20,
            },
            rebound: Valve {
                low: c * 1.375,
                high: c * 1.03,
                knee_mps: 0.25,
            },
            bump: stop(bump + sag),
            droop: stop((droop - sag).max(0.02)),
            unsprung_kg,
            tire_rate,
            tire_damping: 0.20 * (unsprung_kg * tire_rate).sqrt(),
        }
    }

    pub fn limits(&self) -> (f32, f32) {
        if self.linkage.kind == Geometry::Rigid {
            (0.0, 0.0)
        } else {
            (-self.droop.limit_m, self.bump.limit_m)
        }
    }

    /// Positive pushes the sprung body up and the wheel down.
    pub fn forces(&self, q: [f32; 2], v: [f32; 2], arb_rate: f32) -> [f32; 2] {
        if self.linkage.kind == Geometry::Rigid {
            return [0.0; 2];
        }
        let heave = self.third.as_ref().map_or(0.0, |s| {
            0.5 * s.force_n((q[0] + q[1]) * 0.5, (v[0] + v[1]) * 0.5)
        });
        let beam = if self.linkage.kind == Geometry::TorsionBeam {
            self.preload_n * 4.0
        } else {
            0.0
        };
        let arb = (arb_rate + beam) * (q[0] - q[1]);
        let mr = self.motion_ratio;
        std::array::from_fn(|i| {
            // 弹簧独立托住簧上质量：`q` 是从**完全伸展位**量的行程，
            // 静平衡落在 `q = static_sag_m`（见 `Axle::derive`）。
            // 不要再加 `preload_n`——那会把静平衡拉回 q=0，静态下沉就没了。
            let main = mr * self.spring.force_n(q[i] * mr, v[i] * mr);
            let damping = if v[i] >= 0.0 {
                self.compression.force(v[i])
            } else {
                -self.rebound.force(-v[i])
            };
            main.max(0.0) + damping + self.bump.force(q[i], v[i]) - self.droop.force(-q[i], -v[i])
                + heave
                + if i == 0 { arb } else { -arb }
        })
    }
}
