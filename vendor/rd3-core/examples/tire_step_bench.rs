//! SLS-C-v1 whole-vehicle baseline (no external assets).
//! cargo run --release -p rd3-core --example tire_step_bench

use std::alloc::{GlobalAlloc, Layout, System};
use std::hint::black_box;
use std::sync::atomic::{AtomicUsize, Ordering::Relaxed};
use std::time::Instant;

use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::sim::{FlatGround, SUBSTEP_HZ, Vehicle, VehicleInput};

const DT: f32 = 1.0 / SUBSTEP_HZ;
const GROUND: FlatGround = FlatGround {
    height: 0.0,
    surface: 0,
};
const REPLAYS: usize = 64;
const STEPS: usize = 32;

// Process-wide deltas are meaningful here because this example is single-threaded.
struct CountingAllocator;
#[global_allocator]
static ALLOCATOR: CountingAllocator = CountingAllocator;
static ALLOCS: AtomicUsize = AtomicUsize::new(0);
static LIVE: AtomicUsize = AtomicUsize::new(0);

// SAFETY: all pointers, sizes and layouts pass through unchanged to System.
unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCS.fetch_add(1, Relaxed);
        LIVE.fetch_add(layout.size(), Relaxed);
        unsafe { System.alloc(layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        ALLOCS.fetch_add(1, Relaxed);
        LIVE.fetch_add(layout.size(), Relaxed);
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        ALLOCS.fetch_add(1, Relaxed);
        LIVE.fetch_add(size, Relaxed);
        LIVE.fetch_sub(layout.size(), Relaxed);
        unsafe { System.realloc(ptr, layout, size) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        LIVE.fetch_sub(layout.size(), Relaxed);
        unsafe { System.dealloc(ptr, layout) }
    }
}

#[derive(Clone, Copy, Debug)]
enum Case {
    Straight,
    CombinedSlide,
    RearLock,
    Burnout,
    HighSpeed,
}

fn speeds(case: Case) -> (f32, f32, f32) {
    match case {
        Case::Straight => (20., 0., 20.),
        Case::CombinedSlide => (25., 8., 48.),
        Case::RearLock => (25., 0., 0.),
        Case::Burnout => (3., 0., 35.),
        Case::HighSpeed => (90., 0., 90.),
    }
}

fn prepare(case: Case) -> (Vehicle, VehicleInput) {
    // Rebuild even the private tire and drivetrain history for each short replay.
    let mut car = rd3_core::support::vehicle(&CarData {
        car_id: "45gt".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                drive_layout: Some("Rear".into()),
                front_spring_rate_n_per_mm: Some(60.0),
                rear_spring_rate_n_per_mm: Some(70.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    });
    car.set_traction_control(false);
    car.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    let mut input = VehicleInput::default();
    for _ in 0..1000 {
        car.step(&GROUND, &input, DT);
    }

    // Body forward/lateral speeds and rear tread speed (m/s). Let the solver
    // evolve freely after seeding; short windows prevent slip from dying away.
    let (forward, lateral, rear) = speeds(case);
    match case {
        Case::RearLock => input.handbrake = 1.,
        Case::Burnout => input.throttle = 1.,
        _ => {}
    }
    car.set_velocity(Vec3::new(lateral, 0.0, forward));
    for i in 0..4 {
        let speed = if i < 2 { forward } else { rear };
        let radius = car.params().wheel_radius(i);
        car.state_mut().wheels[i].spin_vel = speed / radius;
    }
    for _ in 0..12 {
        car.step(&GROUND, &input, DT);
    }
    (car, input)
}

fn bench(case: Case) {
    let mut times = Vec::with_capacity(REPLAYS * STEPS);
    let mut allocations = 0;
    let mut counters = [0usize; 6];
    let mut peak_residual = 0.0_f32;
    let mut init_bytes = 0;
    for replay in 0..REPLAYS + 4 {
        let start_bytes = LIVE.load(Relaxed);
        let (mut car, input) = prepare(case);
        init_bytes = init_bytes.max(LIVE.load(Relaxed) - start_bytes);
        for _ in 0..STEPS {
            let before = ALLOCS.load(Relaxed);
            let start = Instant::now();
            car.step(&GROUND, &input, DT);
            let elapsed = start.elapsed();
            let calls = ALLOCS.load(Relaxed) - before;
            let wheels = &black_box(car.state()).wheels;
            assert!(wheels.iter().all(|w| w.contact && w.load_n > 0.0));
            let w = &wheels[2];
            let valid = match case {
                Case::Straight | Case::HighSpeed => wheels
                    .iter()
                    .all(|w| w.slip_ratio.abs() < 0.05 && w.slip_angle.abs() < 0.05),
                Case::CombinedSlide => w.slip_angle.abs() > 0.15 && w.slip_ratio > 0.15,
                Case::RearLock => w.slip_ratio < -0.9,
                Case::Burnout => w.slip_ratio > 0.5,
            };
            assert!(
                valid,
                "{case:?}: {:?}",
                wheels.map(|w| (w.slip_ratio, w.slip_angle))
            );
            if replay >= 4 {
                times.push(elapsed);
                allocations += calls;
                for k in 0..4 {
                    let s = car.tread_solution(k).unwrap();
                    let state = car.tread(k).unwrap();
                    counters[0] += (0..5).map(|i| state.active(i).len()).sum::<usize>();
                    counters[1] += s.step.swept;
                    counters[2] += s.probes as usize;
                    counters[3] += s.iterations as usize;
                    counters[4] += s.step.subdivisions as usize;
                    counters[5] += s.differences as usize;
                    peak_residual = peak_residual.max(s.residual_nms.abs());
                }
            }
        }
    }
    times.sort_unstable();
    let us = |p: usize| times[(times.len() * p).div_ceil(100) - 1].as_secs_f64() * 1e6;
    println!(
        "{case:?}: p50={:.3} us p95={:.3} us alloc+realloc={allocations} total heap={init_bytes} B [active,swept,probes,iters,accepted_splits,fd_pairs]={:?} residual_max={peak_residual:.6} Nms",
        us(50),
        us(95),
        counters.map(|n| n as f64 / times.len() as f64)
    );
}

// Independent four-wheel timing, not a subtraction of vehicle percentiles.
// Fix hub velocities and normal loads. Match the previous contact reaction
// with an external drive torque plus a small speed correction on the drum.
fn bench_wheels(case: Case) {
    use rd3_core::sim::tire::{
        lagrangian::{LagrangianWheel, LaneInput, WheelInput},
        rotation::Rotation,
        tread::STANDARD,
    };
    let (car, _) = prepare(case);
    let (vx, vy, rear) = speeds(case);
    let tire = car.brush();
    let mut wheels = [0, 1, 2, 3].map(|k| {
        let radius = car.params().wheel_radius(k);
        let solver = LagrangianWheel::new(tire, radius, STANDARD).unwrap();
        let target = if k < 2 { vx } else { rear } / radius;
        let frame = WheelInput {
            lanes: [LaneInput {
                load_n: 700.,
                width_m: car.params().wheel_width(k) / 5.,
                v_long: vx,
                v_lat: vy,
                ..Default::default()
            }; 5],
            fz: 3500.,
            spin: k as f32 * 0.017,
            camber: 0.,
            dt: DT,
        };
        let rot = Rotation {
            omega: target,
            inertia: 1.2,
            forward: Vec3::Z,
            torque: 0.,
            brake_capacity: if target == 0. { 4000. } else { 0. },
        };
        (solver, frame, rot, target, radius)
    });
    let n = REPLAYS * STEPS;
    let mut times = Vec::with_capacity(n);
    let mut allocs = 0;
    let mut probes = 0;
    let mut retries = 0;
    for step in 0..n + 120 {
        let before = ALLOCS.load(Relaxed);
        let start = Instant::now();
        for (wheel, frame, rot, target, radius) in &mut wheels {
            let s = black_box(wheel.solve(tire, frame, *rot).unwrap());
            frame.spin = (frame.spin + s.step.delta_angle).rem_euclid(std::f32::consts::TAU);
            rot.omega = s.omega;
            if *target != 0. {
                rot.torque = *radius * s.step.force.fx + 100. * (*target - rot.omega) + 2.;
            }
            if step >= 120 {
                probes += s.probes;
                retries += usize::from(s.differences > 0);
            }
        }
        if step >= 120 {
            times.push(start.elapsed());
            allocs += ALLOCS.load(Relaxed) - before;
        }
    }
    times.sort_unstable();
    let us = |p: usize| times[(n * p).div_ceil(100) - 1].as_secs_f64() * 1e6;
    println!(
        "4x solve {case:?}: p50={:.3} us p95={:.3} us alloc+realloc={allocs} probes/wheel={:.3} FD={retries}/{}",
        us(50),
        us(95),
        probes as f64 / (4 * n) as f64,
        4 * n
    );
}

fn main() {
    assert!(!cfg!(debug_assertions), "run with --release");
    assert_eq!(SUBSTEP_HZ, 1000.0);
    println!(
        "SLS-C-v1 rho={} tau_s={} Vehicle::step, FlatGround, 1 kHz, {REPLAYS} x {STEPS} steps/case, {}",
        rd3_core::sim::tire::sls::RHO,
        rd3_core::sim::tire::sls::TAU_S,
        std::env::consts::ARCH
    );
    for case in [
        Case::Straight,
        Case::CombinedSlide,
        Case::RearLock,
        Case::Burnout,
        Case::HighSpeed,
    ] {
        bench(case);
        bench_wheels(case);
    }
}
