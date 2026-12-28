//! M0 legacy whole-vehicle baseline (no external assets).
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

// SAFETY: all pointers, sizes and layouts pass through unchanged to System.
unsafe impl GlobalAlloc for CountingAllocator {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        ALLOCS.fetch_add(1, Relaxed);
        unsafe { System.alloc(layout) }
    }
    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        ALLOCS.fetch_add(1, Relaxed);
        unsafe { System.alloc_zeroed(layout) }
    }
    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, size: usize) -> *mut u8 {
        ALLOCS.fetch_add(1, Relaxed);
        unsafe { System.realloc(ptr, layout, size) }
    }
    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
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
    let (forward, lateral, rear) = match case {
        Case::Straight => (20.0, 0.0, 20.0),
        Case::CombinedSlide => (25.0, 8.0, 48.0),
        Case::RearLock => {
            input.handbrake = 1.0;
            (25.0, 0.0, 0.0)
        }
        Case::Burnout => {
            input.throttle = 1.0;
            (3.0, 0.0, 35.0)
        }
        Case::HighSpeed => (90.0, 0.0, 90.0),
    };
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
    for replay in 0..REPLAYS + 4 {
        let (mut car, input) = prepare(case);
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
            }
        }
    }
    times.sort_unstable();
    let us = |p: usize| times[(times.len() * p).div_ceil(100) - 1].as_secs_f64() * 1e6;
    println!(
        "{case:?}: p50={:.3} us p95={:.3} us alloc+realloc={allocations} total",
        us(50),
        us(95)
    );
}

fn main() {
    assert!(!cfg!(debug_assertions), "run with --release");
    assert_eq!(SUBSTEP_HZ, 1000.0);
    println!(
        "Legacy Vehicle::step, FlatGround, 1 kHz, {REPLAYS} x {STEPS} steps/case, {}",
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
    }
}
