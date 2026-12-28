//! SLS-C-v1 TC schedule. Rows: Fz/Fnom = 0.25/1/2, columns: 10/20/60 m/s.
//! (Peak fraction of μFz, rising-side slip at 99% peak) from docs/tire/sls/traction.csv.
//! Synthetic class profiles, NOT measured data. No tire evaluations during lookup.
use crate::tire_profile::TireClass;

pub(super) fn target(class: TireClass, load: f32, speed: f32) -> (f32, f32) {
    use TireClass::*;
    let table = match class {
        Street => [
            [(0.9964, 0.075), (0.9961, 0.080), (0.9959, 0.080)],
            [(0.9961, 0.105), (0.9940, 0.120), (0.9938, 0.120)],
            [(0.9949, 0.135), (0.9919, 0.150), (0.9914, 0.145)],
        ],
        Slick => [
            [(0.9975, 0.050), (0.9971, 0.065), (0.9970, 0.065)],
            [(0.9973, 0.070), (0.9963, 0.085), (0.9961, 0.085)],
            [(0.9972, 0.085), (0.9959, 0.090), (0.9957, 0.100)],
        ],
        Rally => [
            [(0.9959, 0.085), (0.9951, 0.100), (0.9949, 0.100)],
            [(0.9950, 0.130), (0.9927, 0.140), (0.9921, 0.140)],
            [(0.9947, 0.165), (0.9908, 0.165), (0.9894, 0.160)],
        ],
        SemiSlick => [
            [(0.9970, 0.060), (0.9967, 0.070), (0.9966, 0.070)],
            [(0.9968, 0.080), (0.9955, 0.095), (0.9952, 0.095)],
            [(0.9964, 0.100), (0.9950, 0.115), (0.9948, 0.115)],
        ],
        PerformanceStreet => [
            [(0.9969, 0.065), (0.9962, 0.075), (0.9957, 0.080)],
            [(0.9963, 0.095), (0.9950, 0.110), (0.9946, 0.105)],
            [(0.9961, 0.120), (0.9935, 0.125), (0.9929, 0.130)],
        ],
        OffRoad => [
            [(0.9944, 0.105), (0.9930, 0.125), (0.9925, 0.120)],
            [(0.9942, 0.155), (0.9913, 0.160), (0.9913, 0.165)],
            [(0.9939, 0.190), (0.9902, 0.190), (0.9893, 0.195)],
        ],
        Small => [
            [(0.9970, 0.065), (0.9968, 0.070), (0.9967, 0.065)],
            [(0.9959, 0.090), (0.9951, 0.105), (0.9949, 0.100)],
            [(0.9953, 0.115), (0.9940, 0.130), (0.9938, 0.130)],
        ],
    };
    let mix = |a: (f32, f32), b: (f32, f32), f: f32| (a.0 + (b.0 - a.0) * f, a.1 + (b.1 - a.1) * f);
    let vx = speed.abs().clamp(10., 60.);
    let by_speed = |[a, b, c]: [(f32, f32); 3]| {
        if vx <= 20. {
            mix(a, b, (vx - 10.) / 10.)
        } else {
            mix(b, c, (vx - 20.) / 40.)
        }
    };
    let [low, mid, high] = table;
    let r = load.clamp(0.25, 2.);
    if r <= 1. {
        mix(by_speed(low), by_speed(mid), (r - 0.25) / 0.75)
    } else {
        mix(by_speed(mid), by_speed(high), r - 1.)
    }
}

#[test]
fn schedule_reproduces_capture() {
    for line in include_str!("../../../../../docs/tire/sls/traction.csv")
        .lines()
        .skip(1)
    {
        let mut fields = line.split(',');
        use TireClass::*;
        let name = fields.next().unwrap();
        let class = [
            Street,
            Slick,
            Rally,
            SemiSlick,
            PerformanceStreet,
            OffRoad,
            Small,
        ]
        .into_iter()
        .find(|c| format!("{c:?}") == name)
        .unwrap();
        let nums: Vec<f32> = fields.map(|x| x.parse().unwrap()).collect();
        let (cap, slip) = target(class, nums[0], -nums[1]);
        assert!((cap - nums[2]).abs() < 1e-6 && (slip - nums[4]).abs() < 1e-6);
    }
}
