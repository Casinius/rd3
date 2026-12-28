use glam::Vec3;

use crate::centerline::Centerline;
use crate::racing::{
    Autopilot, LapCompleted, LapTimer, RaceWorld, RoadCoverage, SimVehicle, TrafficVehicle,
    find_track_start,
};
use rd3_sim::sim::{SUBSTEP_HZ, Vehicle, VehicleInput, VehicleState};
use rd3_vehicle_data::assets::TrackData;

/// 一帧内最多允许补多少子步。
///
/// **不要调大**。这里曾经是 200，配合下面的 accumulator 清零逻辑会形成死亡螺旋：
/// 一次慢帧（例如驱动首次编译管线）让积压变成几秒 → 之后每帧都跑满 200 个子步
/// → 每帧 200×4 次 BVH 射线（赛道 29326 三角形）→ 单帧物理耗时上百毫秒
/// → 下一帧又慢 → 永远出不来。表现为"帧率对渲染负载完全不敏感"（实测 NVK 上
/// 恒定 6 fps，关阴影/降分辨率/关 vsync 全无变化）。
///
/// 现在改成按**时间**封顶积压（见 [`MAX_CATCHUP_SECS`]），次数上限只作为兜底。
pub const MAX_SUBSTEPS_PER_FRAME: u32 = 50;

/// 单帧允许补回的最大物理时间（秒）。
///
/// 超过就丢弃积压——宁可让物理「慢半拍」，也不要让它把帧率拖进螺旋。
/// 50 ms ≈ 3 帧的 60fps 时长，正常卡顿足够补回。
pub const MAX_CATCHUP_SECS: f32 = 0.05;

#[derive(Debug, Clone, Copy)]
pub enum DriveMode {
    Manual(VehicleInput),
    Autopilot,
    FullThrottle,
}

#[derive(Debug, Clone)]
pub struct SessionTelemetry {
    pub speed_mps: f32,
    pub gear: i8,
    /// Engine angular velocity converted to revolutions per minute.
    pub rpm: f32,
    pub surface_index: u8,
    pub contact_wheels: u8,
    pub max_slip_angle: f32,
    pub lateral_g: f32,
    pub laps: LapTimer,
    pub coverage: RoadCoverage,
    pub progress_m: f32,
    pub lateral_m: f32,
    pub target_speed_mps: f32,
    /// 各轮胎面温度（°C），顺序 `[FL, FR, RL, RR]`。
    pub tire_temps_c: [f32; 4],
    /// 各轮刹车盘温度（°C），顺序 `[FL, FR, RL, RR]`。
    pub brake_temps_c: [f32; 4],
    /// 四轮里最小的胎温 μ 乘子（1.0 = 冷态基准，<1 = 过热/胎压异常）。
    pub tire_grip_scale: f32,
    /// 四轮里最差的刹车热衰退乘子（1.0 = 冷态，<1 = 热衰退）。
    pub brake_fade: f32,
}

impl Default for SessionTelemetry {
    fn default() -> Self {
        Self {
            speed_mps: 0.0,
            gear: 1,
            rpm: 0.0,
            surface_index: 0,
            contact_wheels: 0,
            max_slip_angle: 0.0,
            lateral_g: 0.0,
            laps: LapTimer::default(),
            coverage: RoadCoverage::default(),
            progress_m: 0.0,
            lateral_m: 0.0,
            target_speed_mps: 0.0,
            tire_temps_c: [20.0; 4],
            brake_temps_c: [20.0; 4],
            tire_grip_scale: 1.0,
            brake_fade: 1.0,
        }
    }
}

#[derive(Debug, Clone)]
pub struct SessionUpdate {
    pub input: VehicleInput,
    pub state: VehicleState,
    pub lap: Option<LapCompleted>,
    pub reset: bool,
    pub telemetry: SessionTelemetry,
}

pub struct DriveSession<V: SimVehicle = Vehicle> {
    vehicle: V,
    line: Option<Centerline>,
    pilot: Autopilot,
    laps: LapTimer,
    coverage: RoadCoverage,
    accumulator: f32,
    progress_m: f32,
    lateral_m: f32,
    telemetry: SessionTelemetry,
    /// 最后的安全落点（构造时的位置/朝向），只用于非有限值兜底。
    fallback: (Vec3, f32),
}

/// 把显式中心线闭环旋转到离 `near` 最近的控制点起头（保持行驶方向顺序）。
fn rotate_loop_to_nearest(points: &[Vec3], near: Vec3) -> Vec<Vec3> {
    let mut trimmed: Vec<Vec3> = points.to_vec();
    if trimmed.iter().any(|p| !p.is_finite()) || trimmed.len() < 3 {
        return trimmed;
    }
    while trimmed.len() > 1 && trimmed[0].distance_squared(*trimmed.last().unwrap()) < 1e-8 {
        trimmed.pop();
    }
    let idx = (0..trimmed.len())
        .min_by(|&a, &b| {
            trimmed[a]
                .distance_squared(near)
                .total_cmp(&trimmed[b].distance_squared(near))
        })
        .unwrap_or(0);
    trimmed.rotate_left(idx);
    trimmed
}

impl<V: SimVehicle> DriveSession<V> {
    /// Find a wide start, build the route and place the car on its tangent.
    ///
    /// 起跑点与中心线的来源优先级：
    /// 1. 轨迹显式提供 `centerline`：直接用（含 spawn 时把闭合缝旋到离 spawn 最近的点）；
    /// 2. 轨迹显式提供 `spawn` 但无 centerline：从 spawn 出发按赛道表面三角图提取；
    /// 3. 都没有：走旧 RD3 行为（`find_track_start` + TARMAC 三角图）。
    pub fn start(mut vehicle: V, track: &TrackData) -> Result<Self, String> {
        let half_width = vehicle.params().chassis_half_extents.x;
        let (start, mut line) = match (&track.centerline, track.spawn) {
            (Some(points), spawn) => {
                let ordered = match spawn {
                    Some((near, _)) => rotate_loop_to_nearest(points, near),
                    None => points.clone(),
                };
                let line = Centerline::from_points(ordered)?;
                let (p0, tangent) = line.point_at(0.0);
                let yaw = tangent.x.atan2(tangent.z);
                ((p0, yaw), line)
            }
            (None, Some((pos, yaw))) => {
                let forward = Vec3::new(yaw.sin(), 0.0, yaw.cos());
                let line = Centerline::build_with_chassis(track, pos, forward, half_width)?;
                ((pos, yaw), line)
            }
            (None, None) => {
                let start = find_track_start(track)?;
                let forward = Vec3::new(start.1.sin(), 0.0, start.1.cos());
                let line = Centerline::build_with_chassis(track, start.0, forward, half_width)?;
                (start, line)
            }
        };
        // 显式中心线不经过三角图宽度测量；若轨迹给出半宽，用它覆盖默认 4 m。
        if let Some(w) = track
            .centerline_half_width_m
            .filter(|v| v.is_finite() && *v > 0.0)
        {
            line.half_width_m = vec![w; line.half_width_m.len()];
        }
        let _ = start;
        let (p, tangent) = line.point_at(0.0);
        vehicle.place(
            p + Vec3::Y * (vehicle.params().cg_height_m + 0.02),
            tangent.x.atan2(tangent.z),
        );
        Ok(Self::with_parts(vehicle, Some(line)))
    }

    /// Construct a session for tests or special scenes. The caller places the vehicle first.
    pub fn new(vehicle: V, line: Option<Centerline>) -> Self {
        Self::with_parts(vehicle, line)
    }

    fn with_parts(vehicle: V, line: Option<Centerline>) -> Self {
        let state = vehicle.state();
        let fallback = (
            state.position,
            (state.rotation * Vec3::Z)
                .x
                .atan2((state.rotation * Vec3::Z).z),
        );
        let mut pilot = Autopilot::default();
        pilot.set_dimensions(
            vehicle.params().chassis_half_extents.x,
            vehicle.params().chassis_half_extents.z,
        );
        // 规划弯速必须按这台车的实际侧向附着，不能用全局常数：
        // 假下压力被修掉后 45gt 的侧向极限从 1.71 g 掉到 1.01 g，
        // 按 1.53 g 规划就会在弯里冲出路面（wall_aware_centerline 回归）。
        {
            // 侧向附着 = 轮胎侧向 μ · (1 + 下压力/自重)。下压力按 25 m/s
            // （典型弯道速度）折算：45gt 在 25 m/s 已有 0.29 倍自重的下压力，
            // 只按 μ 规划会低估它 30%，自动驾驶会在直道上无谓地慢。
            let mu_lat = vehicle.lateral_grip_mu();
            let (kf, kr) = vehicle.params().downforce_k();
            let weight = vehicle.params().mass_kg * 9.81;
            let df_ratio = if weight > 1.0 {
                ((kf + kr) * 25.0 * 25.0 / weight).min(1.2)
            } else {
                0.0
            };
            pilot.set_grip(mu_lat * (1.0 + df_ratio));
        }
        Self {
            vehicle,
            line,
            pilot,
            laps: LapTimer::default(),
            coverage: RoadCoverage::default(),
            accumulator: 0.0,
            progress_m: 0.0,
            lateral_m: 0.0,
            telemetry: SessionTelemetry::default(),
            fallback,
        }
    }

    /// Advance the unique fixed-step driving loop by one rendered frame.
    pub fn update(
        &mut self,
        world: &dyn RaceWorld,
        dt_frame: f32,
        mode: DriveMode,
    ) -> SessionUpdate {
        let (input, reset) = self.prepare_frame(world, dt_frame, mode);
        let step = 1.0 / SUBSTEP_HZ;
        self.accumulator = (self.accumulator + dt_frame.max(0.0)).min(MAX_CATCHUP_SECS);
        let mut n_substeps = 0;
        while self.accumulator >= step && n_substeps < MAX_SUBSTEPS_PER_FRAME {
            self.step_substep(world, &input);
            self.accumulator -= step;
            n_substeps += 1;
        }
        if n_substeps == MAX_SUBSTEPS_PER_FRAME {
            self.accumulator = 0.0;
        }
        self.finish_frame(world, input, reset, n_substeps)
    }

    /// Frame-rate input / AI sampling is shared by standalone and multi-car driving.
    pub(super) fn prepare_frame(
        &mut self,
        world: &dyn RaceWorld,
        dt_frame: f32,
        mode: DriveMode,
    ) -> (VehicleInput, bool) {
        debug_assert!(dt_frame >= 0.0, "dt_frame must not be negative");
        let dt_frame = dt_frame.max(0.0);
        let mut reset = false;
        let mut input = match mode {
            DriveMode::Manual(input) => input,
            DriveMode::FullThrottle => VehicleInput {
                throttle: 1.0,
                request_auto_shift: true,
                ..Default::default()
            },
            DriveMode::Autopilot => {
                if let Some(line) = self.line.as_ref() {
                    let on_tarmac = self
                        .vehicle
                        .state()
                        .wheels
                        .iter()
                        .filter(|w| w.contact && world.is_track_surface(w.surface))
                        .count()
                        >= 2;
                    let params = self.vehicle.params();
                    let out = self.pilot.update_with_steer_map(
                        line,
                        self.vehicle.state(),
                        params.wheelbase_m,
                        params.max_steer_rad,
                        on_tarmac,
                        dt_frame,
                        &|steer| params.steer_for_mean_angle(steer * params.max_steer_rad),
                    );
                    if let Some((p, yaw)) = out.reset {
                        self.recover(p, yaw);
                        reset = true;
                    }
                    out.input
                } else {
                    VehicleInput::default()
                }
            }
        };
        // Vehicle::step is the single owner of input clamping.
        input = input.clamped();

        (input, reset)
    }

    pub(super) fn step_substep(&mut self, world: &dyn RaceWorld, input: &VehicleInput) {
        self.vehicle.step(world, input, 1.0 / SUBSTEP_HZ);
    }

    /// Called after every vehicle and pair has completed this frame's substeps.
    pub(super) fn finish_frame(
        &mut self,
        world: &dyn RaceWorld,
        input: VehicleInput,
        mut reset: bool,
        n_substeps: u32,
    ) -> SessionUpdate {
        if !self.vehicle.state().position.is_finite()
            || !self.vehicle.state().rotation.is_finite()
            || self.vehicle.state().position.y < -500.0
        {
            reset = true;
            self.recover_non_finite();
        }

        let state = *self.vehicle.state();
        let mut lap = None;
        if let Some(line) = self.line.as_ref() {
            let (progress, lateral, _) =
                line.nearest_with_hint(state.position, Some(self.progress_m));
            self.progress_m = progress;
            self.lateral_m = lateral;
            lap = self.laps.update(
                n_substeps as f32 / SUBSTEP_HZ,
                progress,
                line.total_length_m,
                state.speed_mps,
            );
        }
        let all_tarmac = state
            .wheels
            .iter()
            .all(|w| w.contact && world.is_track_surface(w.surface));
        self.coverage.sample(
            all_tarmac,
            state.wheels.iter().all(|w| w.contact),
            self.pilot.reset_grace_seconds > 0.0,
        );
        self.telemetry = self.make_telemetry(&state);
        SessionUpdate {
            input,
            state,
            lap,
            reset,
            telemetry: self.telemetry.clone(),
        }
    }

    /// Recover onto the centerline at the current progress without changing lap/race distance.
    /// Returns false without modifying the session when no centerline is available.
    pub fn reset_to_line(&mut self) -> bool {
        let (s, p, tangent) = match self.line.as_ref() {
            Some(line) => {
                let s = self.progress_m.rem_euclid(line.total_length_m);
                let (p, tangent) = line.point_at(s);
                (s, p, tangent)
            }
            None => return false,
        };
        self.progress_m = s;
        self.recover(p, tangent.x.atan2(tangent.z));
        self.lateral_m = 0.0;
        self.pilot.set_hint(Some(s));
        self.telemetry = self.make_telemetry(self.vehicle.state());
        true
    }

    fn recover(&mut self, p: Vec3, yaw: f32) {
        let height = self.vehicle.params().cg_height_m + 0.02;
        self.vehicle.respawn(p + Vec3::Y * height, yaw);
        self.laps.invalidate();
        self.coverage.resets += 1;
        self.accumulator = 0.0;
    }

    fn recover_non_finite(&mut self) {
        if let Some(line) = self.line.as_ref() {
            let p = self.pilot.path_point(line, self.progress_m);
            let tangent = line.point_at(self.progress_m).1;
            self.vehicle.respawn(
                p + Vec3::Y * (self.vehicle.params().cg_height_m + 0.02),
                tangent.x.atan2(tangent.z),
            );
        } else {
            // 没有中心线时回到构造时的落点；不能只清速度，否则 NaN 位置会一直保留。
            self.vehicle.respawn(self.fallback.0, self.fallback.1);
        }
        self.vehicle.state_mut().velocity = Vec3::ZERO;
        self.vehicle.state_mut().angular_velocity = Vec3::ZERO;
        self.accumulator = 0.0;
    }

    fn make_telemetry(&self, state: &VehicleState) -> SessionTelemetry {
        SessionTelemetry {
            speed_mps: state.speed_mps,
            gear: state.gear,
            rpm: state.rpm * 60.0 / std::f32::consts::TAU,
            surface_index: state.surface,
            contact_wheels: state.wheels.iter().filter(|w| w.contact).count() as u8,
            max_slip_angle: state
                .wheels
                .iter()
                .map(|w| w.slip_angle.abs())
                .fold(0.0, f32::max),
            lateral_g: state.speed_mps * state.yaw_rate / 9.81,
            laps: self.laps.clone(),
            coverage: self.coverage.clone(),
            progress_m: self.progress_m,
            lateral_m: self.lateral_m,
            target_speed_mps: self.pilot.target_speed_mps,
            tire_temps_c: [
                state.wheels[0].tire_temp_c,
                state.wheels[1].tire_temp_c,
                state.wheels[2].tire_temp_c,
                state.wheels[3].tire_temp_c,
            ],
            brake_temps_c: [
                state.wheels[0].brake_temp_c,
                state.wheels[1].brake_temp_c,
                state.wheels[2].brake_temp_c,
                state.wheels[3].brake_temp_c,
            ],
            tire_grip_scale: state
                .wheels
                .iter()
                .map(|w| w.tire_mu_multiplier)
                .fold(f32::INFINITY, f32::min),
            brake_fade: state
                .wheels
                .iter()
                .map(|w| w.brake_fade)
                .fold(f32::INFINITY, f32::min),
        }
    }

    /// 把车摆到中心线 `s` 处、横向 `lateral_m`（米，正 = 右）。
    ///
    /// `out_lap` 用于发车位在起跑线**后方**的比赛：第一次正向过线只把计时归零，
    /// 不产生一圈成绩（见 [`LapTimer::arm_out_lap`]）。
    /// 返回 `false` 表示没有中心线，车保持原位。
    pub fn place_on_line(&mut self, s: f32, lateral_m: f32, out_lap: bool) -> bool {
        let Some((p, tangent, length)) = self
            .line
            .as_ref()
            .map(|line| (line.point_at(s).0, line.point_at(s).1, line.total_length_m))
        else {
            return false;
        };
        let right = Vec3::Y.cross(tangent).normalize_or_zero();
        let position = p + right * lateral_m + Vec3::Y * (self.vehicle.params().cg_height_m + 0.02);
        self.vehicle.place(position, tangent.x.atan2(tangent.z));
        self.accumulator = 0.0;
        self.progress_m = s.rem_euclid(length);
        self.lateral_m = lateral_m;
        self.pilot.set_hint(Some(self.progress_m));
        if out_lap {
            self.laps.arm_out_lap();
        } else {
            self.laps = LapTimer::default();
        }
        true
    }

    /// Supply the immutable pre-frame traffic snapshot. Manual inputs do not use it.
    pub fn set_traffic(&mut self, traffic: &[TrafficVehicle]) {
        self.pilot.set_traffic(traffic);
    }

    /// 设置 AI 的速度倍率与横向偏移（只是把参数写到内部 Autopilot）。
    pub fn set_ai_profile(&mut self, pace: f32, line_offset_m: f32) {
        self.pilot.pace = pace;
        self.pilot.line_offset_m = line_offset_m;
        self.pilot.target_offset_m = line_offset_m;
    }

    /// Read-only access to the vehicle. `vehicle_mut` is only for initialization/fallback.
    pub fn vehicle(&self) -> &V {
        &self.vehicle
    }
    /// Mutable access is only for initialization/fallback, not normal driving.
    pub fn vehicle_mut(&mut self) -> &mut V {
        &mut self.vehicle
    }
    pub fn line(&self) -> Option<&Centerline> {
        self.line.as_ref()
    }
    pub fn pilot(&self) -> &Autopilot {
        &self.pilot
    }
    pub fn laps(&self) -> &LapTimer {
        &self.laps
    }
    pub fn coverage(&self) -> &RoadCoverage {
        &self.coverage
    }
    pub fn progress_m(&self) -> f32 {
        self.progress_m
    }
    pub fn lateral_m(&self) -> f32 {
        self.lateral_m
    }
    pub fn telemetry(&self) -> &SessionTelemetry {
        &self.telemetry
    }
}
