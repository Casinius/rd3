use super::*;
use rd3_core::racing::{DriverProfile, RaceConfig, RaceField, RacePhase, Racer, Standing};

pub const RD3_RACE_CARS: usize = 4;
pub const RD3_RACE_COUNTDOWN: u32 = 0;
pub const RD3_RACE_RUNNING: u32 = 1;
pub const RD3_RACE_FINISHED: u32 = 2;
const PLAYER: usize = 3;
const SEATS: [(&str, &str, f32, f32); RD3_RACE_CARS] = [
    ("AI-1", "gttu", 0.97, 0.5),
    ("AI-2", "bgtx", 0.95, -0.5),
    ("AI-3", "for1", 0.93, 0.3),
    ("YOU", "45gt", 1.0, 0.0),
];

#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Rd3RacerSnapshot {
    pub state: Rd3Snapshot,
    pub car_id: [c_char; 16],
    pub rank: u32,
    pub gap_m: f32,
    pub current_lap_s: f64,
    pub last_lap_s: f64,
    pub best_lap_s: f64,
    pub finished_at_s: f64,
}

#[repr(C)]
#[derive(Clone, Copy, Default, Debug, PartialEq)]
pub struct Rd3RaceSnapshot {
    pub phase: u32,
    pub player_index: u32,
    pub laps: u32,
    pub countdown_s: f32,
    pub race_time_s: f64,
    pub cars: [Rd3RacerSnapshot; RD3_RACE_CARS],
}

pub struct Rd3Race {
    field: RaceField,
    track: TrackData,
    poisoned: bool,
}

impl Rd3Race {
    fn load(root: &str, track: &str, laps: u32) -> Result<Self, String> {
        let root = AssetRoot::new(root);
        let track = root.track(track).map_err(|e| e.to_string())?;
        let mut racers = Vec::with_capacity(RD3_RACE_CARS);
        for (name, id, pace, offset) in SEATS {
            let vehicle = load_vehicle(&root, id).map_err(|e| format!("{id}: {e}"))?;
            let session = DriveSession::start(vehicle, &track)?;
            let profile = DriverProfile::new(name)
                .with_pace(pace)
                .with_line_offset(offset);
            racers.push(Racer::new(profile, session));
        }
        let length = racers[PLAYER]
            .session
            .line()
            .ok_or("missing centerline")?
            .total_length_m;
        if !length.is_finite() || length <= 0.0 {
            return Err("invalid centerline length".into());
        }
        let config = RaceConfig {
            laps,
            countdown_s: 3.0,
            grid_gap_m: 6.0,
            grid_lateral_m: 1.6,
            grid_columns: 2,
        };
        Ok(Self {
            field: RaceField::new(racers, config, length, Some(PLAYER)),
            track,
            poisoned: false,
        })
    }

    fn snapshot(&self, standings: &[Standing]) -> Rd3RaceSnapshot {
        let field = &self.field;
        Rd3RaceSnapshot {
            phase: match field.phase {
                RacePhase::Countdown => RD3_RACE_COUNTDOWN,
                RacePhase::Running => RD3_RACE_RUNNING,
                RacePhase::Finished => RD3_RACE_FINISHED,
            },
            player_index: PLAYER as u32,
            laps: field.config.laps,
            countdown_s: field.countdown_s,
            race_time_s: field.race_time_s,
            cars: std::array::from_fn(|i| {
                let racer = &field.racers[i];
                // Core standings are sorted; the unique driver names identify grid slots.
                let standing = standings
                    .iter()
                    .find(|s| s.name == racer.profile.name)
                    .unwrap();
                let mut car_id = [0; 16];
                for (dst, byte) in car_id.iter_mut().zip(SEATS[i].1.bytes()) {
                    *dst = byte as c_char;
                }
                Rd3RacerSnapshot {
                    state: session_snapshot(&racer.session),
                    car_id,
                    rank: standing.rank,
                    gap_m: standing.gap_m,
                    current_lap_s: racer.session.laps().current_seconds,
                    last_lap_s: standing.last_lap_s.unwrap_or(-1.0),
                    best_lap_s: standing.best_lap_s.unwrap_or(-1.0),
                    finished_at_s: standing.finished_at_s.unwrap_or(-1.0),
                }
            }),
        }
    }
}

/// # Safety
/// Both arguments must point to live NUL-terminated strings.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_race_create(
    root: *const c_char,
    track: *const c_char,
    laps: u32,
) -> *mut Rd3Race {
    if root.is_null() || track.is_null() || laps == 0 {
        error("race requires root, track and positive lap count");
        return ptr::null_mut();
    }
    let result = catch_unwind(AssertUnwindSafe(|| {
        let root = unsafe { CStr::from_ptr(root) }
            .to_str()
            .map_err(|e| e.to_string())?;
        let track = unsafe { CStr::from_ptr(track) }
            .to_str()
            .map_err(|e| e.to_string())?;
        Rd3Race::load(root, track, laps)
    }));
    match result {
        Ok(Ok(race)) => Box::into_raw(Box::new(race)),
        Ok(Err(e)) => {
            error(e);
            ptr::null_mut()
        }
        Err(_) => {
            error("panic while creating race");
            ptr::null_mut()
        }
    }
}

/// # Safety
/// Destroy a live, exclusively owned handle exactly once. Null is allowed.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_race_destroy(race: *mut Rd3Race) {
    if !race.is_null() {
        let _ = catch_unwind(AssertUnwindSafe(|| unsafe {
            drop(Box::from_raw(race));
        }));
    }
}

#[unsafe(no_mangle)]
pub extern "C" fn rd3_race_snapshot_size() -> usize {
    size_of::<Rd3RaceSnapshot>()
}

/// # Safety
/// The handle must be live and thread-confined; out must be writable and disjoint.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_race_snapshot(race: *const Rd3Race, out: *mut Rd3RaceSnapshot) -> i32 {
    if race.is_null() || out.is_null() {
        error("null race snapshot argument");
        return ERROR;
    }
    let race = unsafe { &*race };
    if race.poisoned {
        error("race poisoned; destroy and recreate");
        return ERROR;
    }
    catch_unwind(AssertUnwindSafe(|| {
        unsafe {
            out.write(race.snapshot(&race.field.standings()));
        }
        OK
    }))
    .unwrap_or_else(|_| {
        error("panic reading race snapshot");
        PANIC
    })
}

unsafe fn mutate(race: *mut Rd3Race, f: impl FnOnce(&mut Rd3Race) -> i32) -> i32 {
    let Some(race) = (unsafe { race.as_mut() }) else {
        error("null race handle");
        return ERROR;
    };
    if race.poisoned {
        error("race poisoned; destroy and recreate");
        return ERROR;
    }
    catch_unwind(AssertUnwindSafe(|| f(race))).unwrap_or_else(|_| {
        race.poisoned = true;
        error("panic updating race; race poisoned");
        PANIC
    })
}

/// # Safety
/// Requires an exclusive live handle and valid input/output storage disjoint from it.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_race_step(
    race: *mut Rd3Race,
    dt: f32,
    autopilot: u32,
    input: *const Rd3Input,
    out: *mut Rd3RaceSnapshot,
) -> i32 {
    if input.is_null() || out.is_null() {
        error("null race step argument");
        return ERROR;
    }
    let step = |race: &mut Rd3Race| {
        let Some(input) = checked_input(dt, autopilot, unsafe { input.read() }) else {
            return ERROR;
        };
        let standings = if race.field.phase == RacePhase::Finished {
            race.field.standings()
        } else {
            race.field.set_player_autopilot(autopilot == 1);
            race.field.update(&race.track, dt, input).standings
        };
        unsafe {
            out.write(race.snapshot(&standings));
        }
        OK
    };
    unsafe { mutate(race, step) }
}

/// # Safety
/// Requires an exclusive live handle.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn rd3_race_reset_player(race: *mut Rd3Race) -> i32 {
    unsafe {
        mutate(race, |race| {
            if race.field.phase != RacePhase::Running || !race.field.reset_player() {
                error("player reset unavailable outside running race or without a centerline");
                return ERROR;
            }
            OK
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_race_arguments() {
        unsafe {
            assert!(rd3_race_create(ptr::null(), ptr::null(), 1).is_null());
            assert!(rd3_race_create(c".".as_ptr(), c"don1/rai".as_ptr(), 0).is_null());
            assert_eq!(rd3_race_snapshot(ptr::null(), ptr::null_mut()), ERROR);
            assert_eq!(
                rd3_race_step(ptr::null_mut(), 0.02, 0, ptr::null(), ptr::null_mut()),
                ERROR
            );
            assert_eq!(rd3_race_reset_player(ptr::null_mut()), ERROR);
            rd3_race_destroy(ptr::null_mut());
            assert!(!CStr::from_ptr(rd3_last_error()).to_bytes().is_empty());
        }
    }

    #[test]
    #[ignore = "requires RD3_ASSETS pointing at real assets"]
    fn race_progression_and_reset() {
        let root = CString::new(std::env::var("RD3_ASSETS").unwrap()).unwrap();
        let mut out = Rd3RaceSnapshot::default();
        let input = Rd3Input::default();
        unsafe {
            let race = rd3_race_create(root.as_ptr(), c"don1/rai".as_ptr(), 1);
            assert!(!race.is_null(), "{:?}", CStr::from_ptr(rd3_last_error()));
            assert_eq!(rd3_race_snapshot(race, &mut out), OK);
            assert_eq!(
                (out.phase, out.player_index, out.laps),
                (RD3_RACE_COUNTDOWN, 3, 1)
            );
            assert_eq!(out.countdown_s, 3.0);
            assert_eq!(out.cars.map(|c| c.rank), [1, 2, 3, 4]);
            for (car, id) in out.cars.iter().zip(["gttu", "bgtx", "for1", "45gt"]) {
                assert_eq!(
                    CStr::from_ptr(car.car_id.as_ptr()).to_bytes(),
                    id.as_bytes()
                );
                assert_eq!(
                    (car.last_lap_s, car.best_lap_s, car.finished_at_s),
                    (-1.0, -1.0, -1.0)
                );
            }
            let grid = out;
            assert_eq!(rd3_race_reset_player(race), ERROR);
            assert_eq!(rd3_race_step(race, f32::NAN, 1, &input, &mut out), ERROR);
            assert_eq!(rd3_race_step(race, 0.02, 2, &input, &mut out), ERROR);
            let bad = Rd3Input {
                steer: f32::INFINITY,
                ..input
            };
            assert_eq!(rd3_race_step(race, 0.02, 0, &bad, &mut out), ERROR);
            assert_eq!(rd3_race_snapshot(race, &mut out), OK);
            assert_eq!(out, grid);
            for _ in 0..350 {
                assert_eq!(rd3_race_step(race, 0.02, 1, &input, &mut out), OK);
            }
            assert_eq!(out.phase, RD3_RACE_RUNNING);
            assert!(out.race_time_s > 3.9);
            assert!(out.cars[PLAYER].state.speed_mps > 1.0);
            for (i, standing) in (*race).field.standings().iter().enumerate() {
                let slot = SEATS.iter().position(|s| s.0 == standing.name).unwrap();
                assert_eq!(out.cars[slot].rank, i as u32 + 1);
                assert_eq!(out.cars[slot].gap_m, standing.gap_m);
                assert_eq!(out.cars[slot].car_id, grid.cars[slot].car_id);
            }
            let before = out;
            assert_eq!(rd3_race_reset_player(race), OK);
            assert_eq!(rd3_race_snapshot(race, &mut out), OK);
            assert_eq!(out.race_time_s, before.race_time_s);
            assert_eq!(out.cars[..PLAYER], before.cars[..PLAYER]);
            assert_ne!(out.cars[PLAYER].state, before.cars[PLAYER].state);
            assert_eq!(rd3_race_step(race, 0.02, 0, &input, &mut out), OK);
            assert!(!(*race).field.player_autopilot);

            // Exercise the bridge's finish guard without simulating an entire lap.
            (*race).field.phase = RacePhase::Finished;
            assert_eq!(rd3_race_snapshot(race, &mut out), OK);
            assert_eq!(out.phase, RD3_RACE_FINISHED);
            let frozen = out;
            assert_eq!(rd3_race_reset_player(race), ERROR);
            assert_eq!(rd3_race_step(race, 0.02, 1, &input, &mut out), OK);
            assert_eq!(out, frozen);
            rd3_race_destroy(race);
        }
    }
}
