//! 多车比赛层：发车位、倒计时、名次、完赛。渲染无关，可在无窗口环境跑完整比赛。
//!
//! 单车驾驶循环仍然只在 [`DriveSession`] 里；这里负责“多台车 + 比赛规则”：
//!
//! * 发车位在起跑线后方（两列），绿色旗前不动；
//! * 第一次正向过线是出站圈结束（[`LapTimer::arm_out_lap`]），之后按圈计时；
//! * 名次先按“已完赛 + 完赛时间”，未完赛按累计路程；
//! * 客户端只提供玩家输入，AI 由各自的 `pace` / `line_offset_m` 驱动。

use std::cmp::Ordering;

use crate::racing::{DriveMode, DriveSession, LapCompleted, RaceWorld, SimVehicle, TrafficVehicle};
use rd3_sim::sim::{SUBSTEP_HZ, Vehicle, VehicleInput, VehicleState};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RacePhase {
    Countdown,
    Running,
    Finished,
}

#[derive(Debug, Clone)]
pub struct DriverProfile {
    /// HUD 用，保持 ASCII（Bevy 默认字体没有中文）。
    pub name: String,
    /// 速度倍率：1.0 = 规划原速，0.93 = 慢 7%。
    pub pace: f32,
    /// 沿中心线的横向偏移（米，正 = 右）。
    pub line_offset_m: f32,
}

impl DriverProfile {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            pace: 1.0,
            line_offset_m: 0.0,
        }
    }

    pub fn with_pace(mut self, pace: f32) -> Self {
        self.pace = pace;
        self
    }

    pub fn with_line_offset(mut self, offset_m: f32) -> Self {
        self.line_offset_m = offset_m;
        self
    }
}

#[derive(Debug, Clone, Copy)]
pub struct RaceConfig {
    pub laps: u32,
    /// 绿色旗前的倒计时（秒）。0 = 立刻开始。
    pub countdown_s: f32,
    /// 发车排距（米，沿赛道方向）。
    pub grid_gap_m: f32,
    /// 发车列偏移（米，横向）。
    pub grid_lateral_m: f32,
    /// 发车列数。
    pub grid_columns: u32,
}

impl Default for RaceConfig {
    fn default() -> Self {
        Self {
            laps: 3,
            countdown_s: 3.0,
            grid_gap_m: 6.0,
            grid_lateral_m: 1.6,
            grid_columns: 2,
        }
    }
}

pub struct Racer<V: SimVehicle = Vehicle> {
    pub profile: DriverProfile,
    pub session: DriveSession<V>,
    pub finished_at_s: Option<f64>,
    pub last_lap: Option<LapCompleted>,
    /// 中心线 s 的上一次采样，用于累计名次路程。
    previous_s: f32,
    /// 从发车开始累计的路程（米）。完赛后停止累计。
    total_m: f32,
    /// Physical unwrapped route distance, continues after the finish for traffic.
    traffic_m: f32,
}

impl<V: SimVehicle> Racer<V> {
    /// 一辆已经构造好（含中心线）的车；发车位由 [`RaceField::new`] 统一摆放。
    pub fn new(profile: DriverProfile, session: DriveSession<V>) -> Self {
        Self {
            profile,
            session,
            finished_at_s: None,
            last_lap: None,
            previous_s: 0.0,
            total_m: 0.0,
            traffic_m: 0.0,
        }
    }

    pub fn is_finished(&self) -> bool {
        self.finished_at_s.is_some()
    }

    pub fn laps(&self) -> u32 {
        self.session.laps().completed_laps
    }

    pub fn total_m(&self) -> f32 {
        self.total_m
    }

    pub fn state(&self) -> &VehicleState {
        self.session.vehicle().state()
    }
}

#[derive(Debug, Clone)]
pub struct Standing {
    pub rank: u32,
    pub name: String,
    pub is_player: bool,
    pub laps: u32,
    pub total_m: f32,
    /// 与领先者的距离（米）。完赛车也按冲线时的距离计算。
    pub gap_m: f32,
    pub best_lap_s: Option<f64>,
    pub last_lap_s: Option<f64>,
    pub finished: bool,
    pub finished_at_s: Option<f64>,
}

#[derive(Debug, Clone)]
pub struct RaceUpdate {
    pub phase: RacePhase,
    pub countdown_s: f32,
    pub race_time_s: f64,
    pub standings: Vec<Standing>,
    /// 玩家本帧完成的一圈（出站圈不算）。
    pub player_lap: Option<LapCompleted>,
    /// 玩家本帧是否发生重置（自动驾驶自救/NaN 兜底）。
    pub player_reset: bool,
}

pub struct RaceField<V: SimVehicle = Vehicle> {
    pub racers: Vec<Racer<V>>,
    pub config: RaceConfig,
    pub phase: RacePhase,
    pub race_time_s: f64,
    pub countdown_s: f32,
    pub track_length_m: f32,
    pub player_index: Option<usize>,
    /// 玩家车是否交给 Autopilot（`--autopilot`）；false 时用外部输入。
    pub player_autopilot: bool,
    accumulator: f32,
}

impl<V: SimVehicle> RaceField<V> {
    /// `racers` 的顺序就是发车顺序；`player_index` 指向玩家（`None` = 全 AI）。
    pub fn new(
        racers: Vec<Racer<V>>,
        config: RaceConfig,
        track_length_m: f32,
        player_index: Option<usize>,
    ) -> Self {
        assert!(track_length_m > 0.0, "赛道长度必须为正");
        assert!(config.laps > 0, "至少一圈");
        if let Some(i) = player_index {
            assert!(i < racers.len(), "player_index 越界");
        }
        let countdown_s = config.countdown_s.max(0.0);
        let phase = if countdown_s > 0.0 {
            RacePhase::Countdown
        } else {
            RacePhase::Running
        };
        let mut field = Self {
            racers,
            config,
            phase,
            race_time_s: 0.0,
            countdown_s,
            track_length_m,
            player_index,
            player_autopilot: false,
            accumulator: 0.0,
        };
        field.place_on_grid();
        field
    }

    /// 两列发车（默认），在起跑线后方；每台车按自己的中心线摆位。
    fn place_on_grid(&mut self) {
        let cols = self.config.grid_columns.max(1) as usize;
        for (i, racer) in self.racers.iter_mut().enumerate() {
            let row = i / cols;
            let col = i % cols;
            let back = (row as f32 + 1.0) * self.config.grid_gap_m + col as f32 * 2.0;
            let s = (self.track_length_m - back).rem_euclid(self.track_length_m);
            let sign = if col % 2 == 0 { -1.0 } else { 1.0 };
            let lateral = sign * self.config.grid_lateral_m;
            // 发车位在起跑线后：过线前是出站圈，不产生第 1 圈成绩。
            // 没有中心线（测试场景可能直接摆好车）时保持原位，只是不做出站圈。
            racer.session.place_on_line(s, lateral, true);
            racer
                .session
                .set_ai_profile(racer.profile.pace, racer.profile.line_offset_m);
            racer.previous_s = racer.session.progress_m();
            // 名次路程以**起跑线**为公共零点：发车位在线后，起始路程是负的。
            // 如果把每台车自己的发车位当 0，后排车（离起跑线更远）会平白多出
            // 几米“进度”，一开赛就显示领先（实测玩家 P4 发车却显示 P1）。
            let s = racer.session.progress_m();
            racer.total_m = if s > self.track_length_m * 0.5 {
                s - self.track_length_m
            } else {
                s
            };
            racer.traffic_m = racer.total_m;
            racer.finished_at_s = None;
            racer.last_lap = None;
        }
    }

    /// `--autopilot`：把玩家车也交给同一套 Autopilot（HUD/名次照常）。
    pub fn set_player_autopilot(&mut self, enabled: bool) {
        self.player_autopilot = enabled;
    }

    pub fn player(&self) -> Option<&Racer<V>> {
        self.player_index.and_then(|i| self.racers.get(i))
    }

    pub fn player_mut(&mut self) -> Option<&mut Racer<V>> {
        let i = self.player_index?;
        self.racers.get_mut(i)
    }

    /// Recover the player while keeping ranking and traffic distance continuous.
    pub fn reset_player(&mut self) -> bool {
        let Some(player) = self.player_mut() else {
            return false;
        };
        if !player.session.reset_to_line() {
            return false;
        }
        player.previous_s = player.session.progress_m();
        true
    }

    /// 名次：已完赛按完赛时间，未完赛按累计路程（远者在前）。
    pub fn standings(&self) -> Vec<Standing> {
        let mut order: Vec<usize> = (0..self.racers.len()).collect();
        order.sort_by(|&a, &b| {
            let ra = &self.racers[a];
            let rb = &self.racers[b];
            match (ra.finished_at_s, rb.finished_at_s) {
                (Some(x), Some(y)) => x.total_cmp(&y),
                (Some(_), None) => Ordering::Less,
                (None, Some(_)) => Ordering::Greater,
                (None, None) => rb.total_m.total_cmp(&ra.total_m),
            }
        });
        let leader_m = order
            .first()
            .map(|&i| self.racers[i].total_m)
            .unwrap_or(0.0);
        order
            .into_iter()
            .enumerate()
            .map(|(rank, i)| {
                let r = &self.racers[i];
                Standing {
                    rank: rank as u32 + 1,
                    name: r.profile.name.clone(),
                    is_player: Some(i) == self.player_index,
                    laps: r.laps().min(self.config.laps),
                    total_m: r.total_m,
                    gap_m: (leader_m - r.total_m).max(0.0),
                    best_lap_s: r.session.laps().best_seconds,
                    last_lap_s: r.session.laps().last_seconds,
                    finished: r.is_finished(),
                    finished_at_s: r.finished_at_s,
                }
            })
            .collect()
    }

    /// Fixed index order, sampled before any pilot can recover or move a vehicle.
    fn traffic_snapshots(&self) -> Vec<Vec<TrafficVehicle>> {
        self.racers
            .iter()
            .enumerate()
            .map(|(i, ego)| {
                self.racers
                    .iter()
                    .enumerate()
                    .filter(|(j, _)| *j != i)
                    .map(|(j, car)| {
                        let extents = car.session.vehicle().params().chassis_half_extents;
                        TrafficVehicle {
                            id: j,
                            gap_m: car.traffic_m - ego.traffic_m,
                            lateral_m: car.session.lateral_m(),
                            speed_mps: car.state().forward_speed_mps.max(0.0),
                            half_width_m: extents.x,
                            half_length_m: extents.z,
                        }
                    })
                    .collect()
            })
            .collect()
    }

    /// 推进一帧：倒计时期间物理冻结；绿色旗后逐车更新，玩家用 `player_input`，AI 用 Autopilot。
    pub fn update(
        &mut self,
        world: &dyn RaceWorld,
        dt_frame: f32,
        player_input: VehicleInput,
    ) -> RaceUpdate {
        let dt = if dt_frame.is_finite() {
            dt_frame.clamp(0.0, 0.1)
        } else {
            0.0
        };
        let mut player_lap = None;
        let mut player_reset = false;

        if self.phase == RacePhase::Countdown {
            self.countdown_s = (self.countdown_s - dt).max(0.0);
            if self.countdown_s <= 0.0 {
                self.countdown_s = 0.0;
                self.phase = RacePhase::Running;
            }
            return RaceUpdate {
                phase: self.phase,
                countdown_s: self.countdown_s,
                race_time_s: 0.0,
                standings: self.standings(),
                player_lap: None,
                player_reset: false,
            };
        }

        self.race_time_s += dt as f64;
        let traffic = self.traffic_snapshots();
        for (racer, snapshot) in self.racers.iter_mut().zip(&traffic) {
            racer.session.set_traffic(snapshot);
        }
        let inputs: Vec<_> = self
            .racers
            .iter_mut()
            .enumerate()
            .map(|(i, racer)| {
                let mode = if Some(i) == self.player_index && !self.player_autopilot {
                    DriveMode::Manual(player_input)
                } else {
                    DriveMode::Autopilot
                };
                racer.session.prepare_frame(world, dt, mode)
            })
            .collect();
        let step = 1.0 / SUBSTEP_HZ;
        self.accumulator = (self.accumulator + dt).min(super::session::MAX_CATCHUP_SECS);
        let mut substeps = 0;
        while self.accumulator >= step && substeps < super::session::MAX_SUBSTEPS_PER_FRAME {
            for (racer, (input, _)) in self.racers.iter_mut().zip(&inputs) {
                racer.session.step_substep(world, input);
            }
            for i in 0..self.racers.len() {
                for j in i + 1..self.racers.len() {
                    let (left, right) = self.racers.split_at_mut(j);
                    left[i]
                        .session
                        .vehicle_mut()
                        .collide_vehicle(right[0].session.vehicle_mut(), step);
                }
            }
            self.accumulator -= step;
            substeps += 1;
        }
        if substeps == super::session::MAX_SUBSTEPS_PER_FRAME {
            self.accumulator = 0.0;
        }
        for (i, &(input, reset)) in inputs.iter().enumerate() {
            let out = self.racers[i]
                .session
                .finish_frame(world, input, reset, substeps);
            if Some(i) == self.player_index {
                player_lap = out.lap;
                player_reset = out.reset;
            }
            if out.lap.is_some() {
                self.racers[i].last_lap = out.lap;
            }

            let racer = &mut self.racers[i];
            let s = racer.session.progress_m();
            let mut delta = (s - racer.previous_s + self.track_length_m * 0.5)
                .rem_euclid(self.track_length_m)
                - self.track_length_m * 0.5;
            if delta.abs() > 20.0 {
                delta = 0.0;
            }
            racer.previous_s = s;
            racer.traffic_m += delta;
            if racer.finished_at_s.is_none() {
                racer.total_m += delta;
            }

            if racer.finished_at_s.is_none()
                && racer.session.laps().completed_laps >= self.config.laps
            {
                racer.finished_at_s = Some(self.race_time_s);
            }
        }

        if self.phase == RacePhase::Running {
            let all_finished = self.racers.iter().all(Racer::is_finished);
            let player_finished = self
                .player_index
                .and_then(|i| self.racers.get(i))
                .is_some_and(Racer::is_finished);
            if player_finished || (self.player_index.is_none() && all_finished) {
                self.phase = RacePhase::Finished;
            }
        }

        RaceUpdate {
            phase: self.phase,
            countdown_s: self.countdown_s,
            race_time_s: self.race_time_s,
            standings: self.standings(),
            player_lap,
            player_reset,
        }
    }
}

#[cfg(test)]
mod traffic_tests {
    use super::*;
    use glam::Vec3;
    use rd3_sim::sim::FlatGround;
    use rd3_vehicle_data::assets::{CarData, Mech, MechFile};

    fn field() -> RaceField {
        let car = CarData {
            car_id: "test".into(),
            mech: MechFile {
                named: Mech {
                    mass_kg: Some(1200.0),
                    ..Default::default()
                },
            },
            sim_mech: None,
            curve: None,
        };
        let racers = (0..2)
            .map(|i| {
                Racer::new(
                    DriverProfile::new(i.to_string()),
                    DriveSession::new(rd3_vehicle_data::resolve::vehicle(&car), None),
                )
            })
            .collect();
        RaceField::new(
            racers,
            RaceConfig {
                countdown_s: 0.0,
                ..Default::default()
            },
            400.0,
            Some(0),
        )
    }

    #[test]
    fn player_reset_synchronizes_distance_without_adding_teleport() {
        let mut field = field();
        let line = crate::centerline::Centerline::from_points(vec![
            Vec3::ZERO,
            Vec3::Z * 100.0,
            Vec3::new(100.0, 0.0, 100.0),
            Vec3::X * 100.0,
        ])
        .unwrap();
        field.racers[0].session = DriveSession::new(
            rd3_vehicle_data::resolve::vehicle(&CarData {
                car_id: "test".into(),
                mech: MechFile {
                    named: Mech::default(),
                },
                sim_mech: None,
                curve: None,
            }),
            Some(line),
        );
        // Reposition the session independently to exercise a stale Racer.previous_s.
        field.racers[0].session.place_on_line(12.0, 8.0, false);
        let total = field.racers[0].total_m;
        let traffic = field.racers[0].traffic_m;
        assert!(field.reset_player());
        assert_eq!(field.racers[0].previous_s, 12.0);
        assert_eq!(field.racers[0].total_m, total);
        assert_eq!(field.racers[0].traffic_m, traffic);
        field.update(
            &FlatGround {
                height: 0.0,
                surface: 0,
            },
            0.0,
            VehicleInput::default(),
        );
        assert!((field.racers[0].total_m - total).abs() < 1e-4);
        assert!((field.racers[0].traffic_m - traffic).abs() < 1e-4);
        field.player_index = None;
        assert!(!field.reset_player());
    }

    #[test]
    fn player_reset_without_centerline_is_a_noop() {
        let mut field = field();
        assert!(!field.reset_player());
        assert_eq!(field.racers[0].session.coverage().resets, 0);
    }

    #[test]
    fn traffic_uses_unwrapped_distance_including_across_start() {
        let mut field = field();
        field.racers[0].traffic_m = -3.0;
        field.racers[1].traffic_m = 2.0;
        let traffic = field.traffic_snapshots();
        assert_eq!(traffic[0][0].gap_m, 5.0);
        assert_eq!(traffic[1][0].gap_m, -5.0);
        // Same projection on another lap must not look like a nearby front car.
        field.racers[1].traffic_m += 400.0;
        assert_eq!(field.traffic_snapshots()[0][0].gap_m, 405.0);
    }

    #[test]
    fn finished_rank_distance_does_not_freeze_traffic_position() {
        let mut field = field();
        field.racers[0].finished_at_s = Some(1.0);
        field.racers[0].total_m = 400.0;
        field.racers[0].traffic_m = 430.0;
        field.racers[1].traffic_m = 390.0;
        assert_eq!(field.traffic_snapshots()[1][0].gap_m, 40.0);
        assert_eq!(field.racers[0].total_m(), 400.0);
    }

    #[test]
    fn manual_player_keeps_supplied_input_while_ai_sees_player() {
        let mut field = field();
        let input = VehicleInput {
            throttle: 0.7,
            brake: 0.2,
            steer: -0.3,
            ..Default::default()
        };
        field.racers[1].traffic_m = -10.0;
        let traffic = field.traffic_snapshots();
        assert_eq!(traffic[1][0].id, 0);
        assert_eq!(traffic[1][0].gap_m, 10.0);
        field.racers[0].session.set_traffic(&traffic[0]);
        let (actual, reset) = field.racers[0].session.prepare_frame(
            &FlatGround {
                height: 0.0,
                surface: 0,
            },
            0.02,
            DriveMode::Manual(input),
        );
        assert_eq!(actual.throttle.to_bits(), input.throttle.to_bits());
        assert_eq!(actual.brake.to_bits(), input.brake.to_bits());
        assert_eq!(actual.steer.to_bits(), input.steer.to_bits());
        assert!(!reset);
    }
}
