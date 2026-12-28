use glam::Vec3;

use crate::centerline::Centerline;
use rd3_sim::sim::{VehicleInput, VehicleState};

///
/// 实测 45gt 一圈的侧向加速度峰值只有 ~4.7 m/s²（lap_probe CSV 0.1 s 差分，p99 = 4.4），
/// 远低于轮胎模型 μ_eff·g ≈ 15 m/s²：限速长期是被**中心线的曲率估计**卡住，不是被抓地卡住
/// （纯追踪会把线走宽，车的实际路径比中心线更平）。9 → 11 只是把这条余量用掉一部分。
/// 规划侧向加速度的**兜底值**（m/s²）。实际值由
/// [`Autopilot::set_grip`] 按车的轮胎侧向附着给出；没设置时用这个。
///
/// 原来是全局常数 15.0（1.53 g）。那是按 45gt 被夸大的下压力（1.71 g）配的，
/// 改掉下压力占位值之后 45gt 只剩 1.01 g，自动驾驶按 1.53 g 规划就会在弯里
/// 推出路面、需要重置（`wall_aware_centerline` 回归）。
const PLANNED_LATERAL_ACCEL: f32 = 15.0;

/// 规划侧向加速度占轮胎侧向附着上限的比例。
///
/// 规划必须留余量：按 100% 上限规划，车会在弯心一直贴着极限，任何扰动
/// （路面起伏、载荷转移、转向修正）都要靠重置救。0.85 是"快但还有余量"。
const PLANNED_LATERAL_FRACTION: f32 = 0.85;

/// 规划用制动减速度（m/s²），比轮胎实际能力留余量。
const PLANNED_BRAKE_DECEL: f32 = 6.0;

/// 最高目标速度（m/s）。
///
/// 这不是"车跑不快"，是**悬挂行程**的硬约束：45gt 在 80 m/s 基准下前后各 72.5 kN 下压力，
/// v=40 m/s 时下压力已是自重的 4 倍，静压缩 0.13 m（总行程 0.28 m）。
/// 实测 v≈40 m/s 过 s≈1290 的缓坡就压到硬限位，车身被弹起后一路自由落体飞出世界；
/// 33 m/s 时静压缩只有 0.09 m，同一段完全干净（480 s / 3 圈 0 重置）。
/// 关掉这个上限（55 m/s）复跑：200 s 内仍有 8 次腾空重置——所以它是"速度上限"，
/// 不是"判据放宽"能替代的。
const MAX_TARGET_SPEED_MPS: f32 = 50.0;

/// 掉出世界判据：四轮持续离地这么久就重置（正常过缓坡腾空 < 0.3 s）。
const AIRBORNE_RESET_SECONDS: f32 = 1.2;

/// One other car sampled before any driver or physics update. Gap is signed,
/// unwrapped race distance (positive ahead); an empty slice means clear track.
#[derive(Debug, Clone, Copy)]
pub struct TrafficVehicle {
    pub id: usize,
    pub gap_m: f32,
    pub lateral_m: f32,
    pub speed_mps: f32,
    pub half_width_m: f32,
    pub half_length_m: f32,
}

#[derive(Debug, Clone)]
pub struct Autopilot {
    hint: Option<f32>,
    offroad_seconds: f32,
    stalled_seconds: f32,
    airborne_seconds: f32,
    pub target_speed_mps: f32,
    pub lateral_m: f32,
    pub s: f32,
    pub reset_grace_seconds: f32,
    /// AI 速度倍率：1.0 = 规划原速，0.93 = 慢 7%。
    pub pace: f32,
    /// 沿中心线的横向偏移目标（米，正 = 右）。0 = 贴中线。
    pub line_offset_m: f32,
    /// Actual bounded, rate-limited driving line; shared by steering and planning.
    pub target_offset_m: f32,
    /// -1 = left, +1 = right, 0 = following the profile line.
    pub pass_side: i8,
    pass_car: Option<usize>,
    traffic: Vec<TrafficVehicle>,
    half_width_m: f32,
    half_length_m: f32,
    /// 规划侧向加速度（m/s²），见 [`PLANNED_LATERAL_ACCEL`]。
    planned_lateral_accel: f32,
}

impl Default for Autopilot {
    fn default() -> Self {
        Self {
            hint: None,
            offroad_seconds: 0.0,
            stalled_seconds: 0.0,
            airborne_seconds: 0.0,
            target_speed_mps: 0.0,
            lateral_m: 0.0,
            s: 0.0,
            reset_grace_seconds: 0.0,
            pace: 1.0,
            line_offset_m: 0.0,
            target_offset_m: 0.0,
            pass_side: 0,
            pass_car: None,
            traffic: Vec::new(),
            half_width_m: 0.95,
            half_length_m: 2.3,
            planned_lateral_accel: PLANNED_LATERAL_ACCEL,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct PilotOutput {
    pub input: VehicleInput,
    /// Ground position and heading. The adapter adds the vehicle's spawn clearance.
    pub reset: Option<(Vec3, f32)>,
}

impl Autopilot {
    /// 重新定位/传送后把局部投影的 hint 设到新的 s，避免第一次全局搜索跳到平行路段。
    pub fn set_hint(&mut self, s: Option<f32>) {
        self.hint = s;
    }

    pub fn set_traffic(&mut self, traffic: &[TrafficVehicle]) {
        self.traffic.clear();
        self.traffic.extend_from_slice(traffic);
    }

    pub(super) fn set_dimensions(&mut self, half_width: f32, half_length: f32) {
        self.half_width_m = half_width;
        self.half_length_m = half_length;
    }

    /// 按这台车轮胎的侧向附着上限设置规划侧向加速度。
    ///
    /// `lateral_mu` 是轮胎侧向峰值附着（`μ_peak · lat_mu_scale`）。规划值
    /// 取它的 [`PLANNED_LATERAL_FRACTION`]，并夹在合理区间：
    /// 太低会让自动驾驶在直道上也怂，太高会在弯里冲出路面。
    pub fn set_grip(&mut self, lateral_mu: f32) {
        if lateral_mu.is_finite() && lateral_mu > 0.05 {
            self.planned_lateral_accel =
                (lateral_mu * PLANNED_LATERAL_FRACTION * 9.81).clamp(4.0, 16.0);
        }
    }

    fn offset_limit(&self, line: &Centerline, s: f32) -> f32 {
        (line.half_width_at(s) - (self.half_width_m + 0.2).max(1.15)).max(0.0)
    }

    pub(super) fn path_point(&self, line: &Centerline, s: f32) -> Vec3 {
        let (p, tangent) = line.point_at(s);
        let offset = self
            .target_offset_m
            .clamp(-self.offset_limit(line, s), self.offset_limit(line, s));
        p + Vec3::Y.cross(tangent).normalize_or_zero() * offset
    }

    fn plan_traffic(&mut self, line: &Centerline, s: f32, lateral: f32, speed: f32, dt: f32) {
        // Check the whole speed-planning horizon, including curve samples at +70 m.
        let limit = (0..=70)
            .step_by(5)
            .map(|d| self.offset_limit(line, s + d as f32))
            .fold(f32::INFINITY, f32::min);
        let base = self.line_offset_m.clamp(-limit, limit);
        let pass = self
            .pass_car
            .and_then(|id| self.traffic.iter().find(|c| c.id == id));
        if pass.is_none_or(|c| {
            c.gap_m > 35.0 || c.gap_m < -(self.half_length_m + c.half_length_m + 4.0)
        }) {
            self.pass_side = 0;
            self.pass_car = None;
        }
        if self.pass_side == 0 {
            if let Some(ahead) = self
                .traffic
                .iter()
                .filter(|c| {
                    c.gap_m > 0.0
                        && c.gap_m < 25.0
                        && (c.lateral_m - lateral).abs() < self.half_width_m + c.half_width_m + 0.4
                        && c.speed_mps < speed + 1.0
                })
                .min_by(|a, b| a.gap_m.total_cmp(&b.gap_m))
            {
                let preferred = if ahead.lateral_m >= 0.0 { -1 } else { 1 };
                for side in [preferred, -preferred] {
                    let separation = self.half_width_m + ahead.half_width_m + 0.65;
                    let candidate =
                        (ahead.lateral_m + side as f32 * separation).clamp(-limit, limit);
                    let free = (candidate - ahead.lateral_m).abs() >= separation - 0.01
                        && self.traffic.iter().all(|c| {
                            c.id == ahead.id
                                || c.gap_m.abs() > 12.0 + (c.speed_mps - speed).max(0.0)
                                || (candidate - c.lateral_m).abs()
                                    > self.half_width_m + c.half_width_m + 0.5
                        });
                    if free {
                        self.pass_side = side;
                        self.pass_car = Some(ahead.id);
                        break;
                    }
                }
            }
        }
        let mut desired = base;
        if let Some(car) = self
            .pass_car
            .and_then(|id| self.traffic.iter().find(|c| c.id == id))
        {
            let separation = self.half_width_m + car.half_width_m + 0.65;
            desired = (car.lateral_m + self.pass_side as f32 * separation).clamp(-limit, limit);
            // A narrowing track or another car can close an already selected lane.
            if (desired - car.lateral_m).abs() < separation - 0.01
                || self.traffic.iter().any(|c| {
                    c.id != car.id
                        && c.gap_m.abs() < 12.0
                        && (desired - c.lateral_m).abs() < self.half_width_m + c.half_width_m + 0.5
                })
            {
                self.pass_side = 0;
                self.pass_car = None;
                desired = base;
            }
        }
        // Standalone, traffic-free profiles retain their original exact line.
        if self.traffic.is_empty() && self.pass_side == 0 {
            self.target_offset_m = base;
        } else {
            self.target_offset_m += (desired - self.target_offset_m).clamp(-dt, dt);
            self.target_offset_m = self.target_offset_m.clamp(-limit, limit);
        }
    }

    fn traffic_speed_limit(&self, lateral: f32, speed: f32) -> f32 {
        let mut limit = f32::INFINITY;
        for car in &self.traffic {
            let lane = self.half_width_m + car.half_width_m + 0.4;
            if car.gap_m >= 0.0 && car.gap_m < 30.0 && (car.lateral_m - lateral).abs() < lane {
                // Centre-to-centre gap: leave a car length plus reaction headway.
                let safe_gap =
                    (self.half_length_m + car.half_length_m + 2.0).max(7.0) + speed * 0.25;
                let allowed = if car.gap_m < safe_gap {
                    car.speed_mps - (safe_gap - car.gap_m) * 1.2
                } else {
                    car.speed_mps + (car.gap_m - safe_gap) * 0.9
                };
                limit = limit.min(allowed.max(0.0));
            }
        }
        limit
    }

    pub fn update(
        &mut self,
        line: &Centerline,
        state: &VehicleState,
        wheelbase: f32,
        max_steer: f32,
        on_tarmac: bool,
        dt: f32,
    ) -> PilotOutput {
        self.update_with_steer_map(line, state, wheelbase, max_steer, on_tarmac, dt, &|s| s)
    }

    /// 同 [`update`]，但允许把"平行转向下的等效方向盘输入（±1）"换算成
    /// 实际方向盘输入。Ackermann 车型用它把等效转角反解回输入，从而保持
    /// 与平行转向相同的等效平均转角。
    pub fn update_with_steer_map(
        &mut self,
        line: &Centerline,
        state: &VehicleState,
        wheelbase: f32,
        max_steer: f32,
        on_tarmac: bool,
        dt: f32,
        to_input: &dyn Fn(f32) -> f32,
    ) -> PilotOutput {
        let (s, lateral, _) = line.nearest_with_hint(state.position, self.hint);
        self.hint = Some(s);
        self.s = s;
        self.lateral_m = lateral;
        self.reset_grace_seconds = (self.reset_grace_seconds - dt).max(0.0);
        let speed = state.speed_mps;
        self.plan_traffic(line, s, lateral, speed, dt);
        let traffic_speed = self.traffic_speed_limit(lateral, speed);
        // 出界有两条独立证据：
        //  * 横向偏移超过路面半宽（再留 0.5 m 余量）——真的压出路面了；
        //  * 多数车轮都不在 TARMAC 上（`on_tarmac` 由调用方按"至少两轮在柏油"给出）。
        //
        // 旧实现是 `lateral > half_width || !on_tarmac`，且 `on_tarmac` 要求**四轮全在**
        // 柏油上：压一个路肩就判出界、0.3 s 后把目标速度砍到 7 m/s。实测发夹出口
        // 就是这样从 45 km/h 被刹到 22 km/h 并甩尾的。
        let half_width = line.half_width_at(s);
        let over_edge = lateral.abs() > half_width + 0.5;
        // 相对“自己的线”的偏差：AI 有横向偏移时不能一直判它压线。
        let line_deviation = lateral - self.target_offset_m;
        // 只有"在跑但四轮都不着地"才算腾空：静止的车轮子 contact 标志也可能没置位。
        let airborne = !state.wheels.iter().any(|w| w.contact) && speed > 2.0;
        if airborne {
            self.airborne_seconds += dt;
        } else {
            self.airborne_seconds = 0.0;
        }
        // 腾空不算"出界"：过缓坡短暂离地时不该把目标速度砍掉（落地会变成急刹）。
        // 真正的离地由 `airborne_seconds` 单独判。
        let offroad = !airborne && (over_edge || !on_tarmac);
        if offroad {
            self.offroad_seconds += dt;
        } else {
            self.offroad_seconds = 0.0;
        }
        if speed < 1.0 && traffic_speed > 1.0 {
            self.stalled_seconds += dt;
        } else {
            self.stalled_seconds = 0.0;
        }
        let lookahead = (6.0 + 0.35 * speed).clamp(6.0, 30.0);
        let target = self.path_point(line, s + lookahead);
        let delta = state.rotation.inverse() * (target - state.position);
        let curvature = 2.0 * delta.x / (delta.x * delta.x + delta.z * delta.z).max(1.0);
        let steer = (wheelbase * curvature).atan() / max_steer;

        // 速度包线：v² ≤ a_lat · R_eff，再叠加"离弯还有多远"允许的制动。
        // 曲率用 ±10 m 三点圆（3 m 采样下 ±6 m 会把采样噪声放大成"到处都是急弯"）。
        // 前瞻 60 m，在弯前减速而不是弯里减。
        let mut target_speed = MAX_TARGET_SPEED_MPS;
        for distance in (0..=60).step_by(5) {
            let at = s + distance as f32;
            let a = self.path_point(line, at - 10.0);
            let b = self.path_point(line, at);
            let c = self.path_point(line, at + 10.0);
            let ab = (b - a).with_y(0.0);
            let bc = (c - b).with_y(0.0);
            let ac = (c - a).with_y(0.0);
            let k =
                2.0 * ab.cross(bc).length() / (ab.length() * bc.length() * ac.length()).max(0.01);
            // 车不必贴着中线过 apex，可以吃掉一部分路面宽度。实测发夹处车心偏移
            // 5.2 m（半宽 5.3~6.5 m）仍全程在柏油上。这里只认半宽的 0.5 倍，
            // 另一半留给"入弯走外、出弯外抛"。
            let r_eff = 1.0 / k.max(0.001) + 0.5 * line.half_width_at(at);
            let curve_speed_sq = self.planned_lateral_accel * r_eff;
            let allowed = (curve_speed_sq
                + 2.0 * PLANNED_BRAKE_DECEL * (distance as f32 - 5.0).max(0.0))
            .sqrt();
            target_speed = target_speed.min(allowed);
        }
        if self.offroad_seconds > 0.3 {
            target_speed = target_speed.min(8.0);
        }
        // 回到线上：偏离超过"半宽 - 1 m"时先收敛，别带着大横偏高速回线。
        if line_deviation.abs() > half_width - 1.0 {
            target_speed = target_speed.min(14.0);
        }
        // 每台 AI 的速度倍率。放在包线之后统一乘，弯道/直线保持同一比例。
        self.target_speed_mps = (target_speed * self.pace.clamp(0.5, 1.1)).min(traffic_speed);
        let target_speed = self.target_speed_mps;
        let error = target_speed - speed;
        let steer_command = to_input(steer.clamp(-1.0, 1.0));
        // 转向越大，纵向输入越小：满舵时轮胎的纵向余量最小。
        let steer_abs = steer_command.abs();
        let throttle = if error > 0.0 {
            (error * 0.5).clamp(0.0, 1.0) * (1.0 - 0.45 * steer_abs)
        } else {
            0.0
        };
        let brake = if error < -0.2 {
            (-error * 0.6).clamp(0.0, 1.0) * (1.0 - 0.5 * steer_abs)
        } else {
            0.0
        };
        // 离地时不给油也不刹车：空转/抱死的轮子落地那一瞬既没牵引也没制动力。
        // 实测弹起后带着满刹落地直接甩尾，随后三次重置都在同一个弯。
        let (throttle, brake) = if airborne {
            (0.0, 0.0)
        } else {
            (throttle, brake)
        };
        let input = VehicleInput {
            steer: (state.steer + (steer_command - state.steer).clamp(-3.0 * dt, 3.0 * dt))
                .clamp(-1.0, 1.0),
            throttle,
            brake,
            request_auto_shift: true,
            ..Default::default()
        };
        let reset = if self.offroad_seconds > 3.0
            || self.stalled_seconds > 8.0
            || self.airborne_seconds > AIRBORNE_RESET_SECONDS
            || !state.position.is_finite()
            // 碰撞网格之外没有地面：自由落体到 -500 m 说明已经掉出世界。
            || state.position.y < -500.0
        {
            // Reset at the *current* progress, never skip forwards along the lap.
            let p = self.path_point(line, s);
            let tangent = line.point_at(s).1;
            self.offroad_seconds = 0.0;
            self.stalled_seconds = 0.0;
            self.airborne_seconds = 0.0;
            self.reset_grace_seconds = 0.6;
            Some((p, tangent.x.atan2(tangent.z)))
        } else {
            None
        };
        PilotOutput { input, reset }
    }
}
