//! Renderer-independent pursuit, speed planning, recovery, coverage and lap timing.
//! Time is supplied explicitly in seconds of simulated physics; no frame-dependent filters.

#[derive(Debug, Clone, Default)]
pub struct LapTimer {
    pub completed_laps: u32,
    pub current_seconds: f64,
    pub last_seconds: Option<f64>,
    pub best_seconds: Option<f64>,
    previous_s: Option<f32>,
    progress_m: f32,
    valid: bool,
    initialized: bool,
    /// 发车位在起跑线后时，绿色旗后第一次过线只把计时归零（出站圈），
    /// 不产生一圈成绩。普通单圈测试/单机练习保持 false。
    pending_start: bool,
}

#[derive(Debug, Clone, Copy)]
pub struct LapCompleted {
    pub number: u32,
    pub seconds: f64,
    pub best_seconds: f64,
}

impl LapTimer {
    /// 重置（把车放回**当前 s**）时调用。
    ///
    /// 只清 `previous_s`（避免把传送距离算成行程），**保留进度**：
    /// 调用方本来就是「回到当前进度」，不是回到起点，所以这次重置不构成抄近路。
    ///
    /// 之前这里把 `progress_m` 清零，而实测一圈会触发约 10 次重置
    /// （低速弯出界/失速自救），进度永远攒不到 `length * 0.90`，
    /// 于是**整圈永远不计数**（`laps=0`）。
    /// 诊断用：当前累计进度（米）与是否仍然有效。
    pub fn progress_debug(&self) -> f32 {
        self.progress_m
    }

    /// 诊断用：本圈是否还有效（被判定为抄近路/传送后为 false）。
    pub fn valid_debug(&self) -> bool {
        self.valid
    }

    pub fn invalidate(&mut self) {
        self.previous_s = None;
        self.initialized = true;
    }

    /// 从起跑线**后方**的发车位开始时调用：第一次正向过线是出站圈结束、
    /// 第 1 圈开始，只重置计时，不计一圈成绩。
    pub fn arm_out_lap(&mut self) {
        self.completed_laps = 0;
        self.current_seconds = 0.0;
        self.last_seconds = None;
        self.best_seconds = None;
        self.previous_s = None;
        self.progress_m = 0.0;
        self.valid = true;
        self.initialized = true;
        self.pending_start = true;
    }

    pub fn update(&mut self, dt: f32, s: f32, length: f32, speed_mps: f32) -> Option<LapCompleted> {
        if !dt.is_finite() || dt <= 0.0 || !s.is_finite() || length <= 0.0 {
            return None;
        }
        self.current_seconds += dt as f64;
        let s = s.rem_euclid(length);
        let previous = self.previous_s.replace(s);
        if !self.initialized {
            // Starting in the middle of a circuit must not time a partial lap as a full one.
            self.valid = s < 5.0 || s > length - 5.0;
            self.initialized = true;
        }
        let Some(previous) = previous else {
            return None;
        };
        let delta = (s - previous + length * 0.5).rem_euclid(length) - length * 0.5;
        // Hysteresis: a complete lap must accumulate almost a whole circuit, not just
        // bounce either side of zero. Reverse crossings never finish/re-arm a lap.
        let crosses = previous > length * 0.8 && s < length * 0.2 && delta > 0.0;
        // 大跳变（中心线投影在发夹/平行段切换、或重置后重投影）**只重新同步**，
        // 不作废进度、也不清零。
        //
        // 原实现把 progress_m 清零并置 valid=false，实测一圈内被误伤一次
        // （t≈40 s，prog 468→0.3），导致整圈永远凑不够 0.9×总长、`laps` 恒为 0。
        // 抄近路仍然拦得住：进度只按真实前进累加，跳变不贡献进度。
        //
        // 但**过线优先**：闭合点/直角弯的投影本身就会跳几米，若先按“跳变”拒绝，
        // 会把整次过线吞掉（方块赛道实测：progress 一路涨到 3 圈，laps 恒为 0）。
        if delta.abs() > speed_mps.abs() * dt * 2.0 + 3.0 && !crosses {
            return None;
        }
        self.progress_m += delta;
        if !crosses {
            return None;
        }
        if self.pending_start {
            // 出站圈结束：计时从这一刻（起跑线）重新开始，避免把发车位到
            // 起跑线的距离算进第 1 圈，也避免刚起步就误计一圈。
            self.pending_start = false;
            self.current_seconds = 0.0;
            self.progress_m = 0.0;
            self.valid = true;
            return None;
        }
        let seconds = self.current_seconds;
        let completed =
            self.valid && self.progress_m >= length * 0.90 && (15.0..=600.0).contains(&seconds);
        self.current_seconds = 0.0;
        self.progress_m = 0.0;
        self.valid = true;
        if !completed {
            return None;
        }
        self.completed_laps += 1;
        self.last_seconds = Some(seconds);
        let best = self.best_seconds.map_or(seconds, |b| b.min(seconds));
        self.best_seconds = Some(best);
        Some(LapCompleted {
            number: self.completed_laps,
            seconds,
            best_seconds: best,
        })
    }
}

pub fn format_lap(seconds: f64) -> String {
    let millis = (seconds.max(0.0) * 1000.0).round() as u64;
    format!(
        "{}:{:02}.{:03}",
        millis / 60_000,
        millis / 1000 % 60,
        millis % 1000
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        centerline::Centerline,
        racing::{Autopilot, RoadCoverage},
    };
    use glam::Vec3;
    use rd3_sim::sim::{VehicleState, WheelState};
    fn advance(
        timer: &mut LapTimer,
        seconds: usize,
        offset: usize,
        reverse: bool,
    ) -> Vec<LapCompleted> {
        let mut result = Vec::new();
        for tick in 0..=seconds * 10 {
            let distance = (tick + offset) as f32;
            let s = if reverse { -distance } else { distance };
            if let Some(lap) = timer.update(0.1, s.rem_euclid(200.0), 200.0, 10.0) {
                result.push(lap);
            }
        }
        result
    }
    #[test]
    fn two_forward_laps_and_best() {
        let mut t = LapTimer::default();
        let laps = advance(&mut t, 40, 0, false);
        assert_eq!(laps.len(), 2);
        assert_eq!(t.completed_laps, 2);
        assert!((laps[1].seconds - 20.0).abs() < 0.001);
        assert!(t.best_seconds.unwrap() <= t.last_seconds.unwrap() + 0.001);
        assert_eq!(format_lap(83.456), "1:23.456");
        assert_eq!(format_lap(59.9996), "1:00.000");
    }
    #[test]
    fn jitter_reverse_teleport_partial_and_short_laps_rejected() {
        let mut jitter = LapTimer::default();
        for i in 0..1000 {
            jitter.update(0.1, if i % 2 == 0 { 199.9 } else { 0.1 }, 200.0, 2.0);
        }
        assert_eq!(jitter.completed_laps, 0);
        let mut reverse = LapTimer::default();
        advance(&mut reverse, 60, 0, true);
        assert_eq!(reverse.completed_laps, 0);
        let mut partial = LapTimer::default();
        let laps = advance(&mut partial, 30, 100, false);
        assert_eq!(laps.len(), 1);
        let mut teleport = LapTimer::default();
        teleport.update(0.1, 0.0, 200.0, 1.0);
        teleport.update(0.1, 199.0, 200.0, 1.0);
        teleport.update(20.0, 1.0, 200.0, 1.0);
        assert_eq!(teleport.completed_laps, 0);
        let mut short = LapTimer::default();
        for i in 0..=200 {
            short.update(0.01, i as f32, 200.0, 100.0);
        }
        assert_eq!(short.completed_laps, 0);
    }
    #[test]
    fn reset_keeps_progress_and_stalled_recovery_is_timed() {
        // 重置是"把车放回**当前 s**"，因此**不作废**已跑进度。
        // 这里：重置前跑 0..100 m，重置后跑 100..500 m —— 合计 500 m，
        // 而一圈 200 m，所以应计 **2 整圈**（旧语义清零进度只会计 1 圈，
        // 实测导致整场比赛 `laps=0`）。
        let mut timer = LapTimer::default();
        advance(&mut timer, 10, 0, false);
        timer.invalidate();
        let laps = advance(&mut timer, 40, 100, false);
        assert_eq!(laps.len(), 2);
        let line = Centerline::from_points(vec![
            Vec3::ZERO,
            Vec3::Z * 100.0,
            Vec3::new(100.0, 0.0, 100.0),
            Vec3::X * 100.0,
        ])
        .unwrap();
        let state = VehicleState::default();
        let mut pilot = Autopilot::default();
        for _ in 0..29 {
            assert!(
                pilot
                    .update(&line, &state, 2.5, 0.5, false, 0.1)
                    .reset
                    .is_none()
            );
        }
        assert!(
            pilot
                .update(&line, &state, 2.5, 0.5, false, 0.2)
                .reset
                .is_some()
        );
    }
    #[test]
    fn coverage_denominator_and_braking() {
        let mut coverage = RoadCoverage::default();
        coverage.sample(true, true, false);
        coverage.sample(false, true, false);
        coverage.sample(false, false, true);
        assert_eq!(coverage.frames, 2);
        assert_eq!(coverage.reset_frames, 1);
        assert_eq!(coverage.tarmac_percent(), 50.0);
        let line = Centerline::from_points(vec![
            Vec3::ZERO,
            Vec3::Z * 100.0,
            Vec3::new(100.0, 0.0, 100.0),
            Vec3::X * 100.0,
        ])
        .unwrap();
        // 车轮要真的着地：控制器现在会把"四轮离地"当成腾空，腾空时不给刹车
        // （空转的轮子落地那一下没有制动力）。这个 fixture 以前不设轮子状态，
        // 与"on_tarmac = true"自相矛盾。
        let state = VehicleState {
            position: Vec3::Z * 70.0,
            speed_mps: 60.0,
            wheels: [WheelState {
                contact: true,
                ..Default::default()
            }; 4],
            ..Default::default()
        };
        let output = Autopilot::default().update(&line, &state, 2.5, 0.5, true, 0.02);
        assert!(output.input.brake > 0.0);
        assert_eq!(output.input.throttle, 0.0);
    }
}
