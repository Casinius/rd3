use glam::Vec3;
use rd3_core::{
    centerline::Centerline,
    racing::{Autopilot, TrafficVehicle},
    sim::VehicleState,
};

fn line(width: f32) -> Centerline {
    let mut line = Centerline::from_points(vec![
        Vec3::ZERO,
        Vec3::Z * 300.0,
        Vec3::new(300.0, 0.0, 300.0),
        Vec3::X * 300.0,
    ])
    .unwrap();
    line.half_width_m.fill(width);
    line
}

fn car(gap: f32, lateral: f32) -> TrafficVehicle {
    TrafficVehicle {
        id: 1,
        gap_m: gap,
        lateral_m: lateral,
        speed_mps: 8.0,
        half_width_m: 0.95,
        half_length_m: 2.3,
    }
}

fn tick(pilot: &mut Autopilot, line: &Centerline) -> rd3_core::racing::PilotOutput {
    let mut state = VehicleState {
        position: Vec3::Z * 100.0,
        speed_mps: 25.0,
        ..Default::default()
    };
    state.wheels[0].contact = true;
    pilot.update(line, &state, 2.6, 0.5, true, 0.02)
}

#[test]
fn no_traffic_keeps_profile_offset() {
    let mut pilot = Autopilot::default();
    pilot.line_offset_m = -0.5;
    tick(&mut pilot, &line(4.0));
    assert_eq!(
        pilot.target_offset_m.to_bits(),
        pilot.line_offset_m.to_bits()
    );
}

#[test]
fn slower_car_ten_metres_ahead_limits_speed_and_brakes() {
    let mut clear = Autopilot::default();
    let mut traffic = Autopilot::default();
    traffic.set_traffic(&[car(10.0, 0.0)]);
    tick(&mut clear, &line(4.0));
    let output = tick(&mut traffic, &line(4.0));
    assert!(traffic.target_speed_mps < clear.target_speed_mps);
    assert!(traffic.target_speed_mps <= 8.0);
    assert!(output.input.brake > 0.0);
    assert_eq!(output.input.throttle, 0.0);
}

#[test]
fn right_hand_car_selects_left_with_hysteresis_and_bounds() {
    let line = line(4.0);
    let mut pilot = Autopilot::default();
    pilot.set_traffic(&[car(15.0, 0.5)]);
    tick(&mut pilot, &line);
    assert_eq!(pilot.pass_side, -1);
    assert!(pilot.target_offset_m < 0.0);
    pilot.set_traffic(&[car(0.5, -0.1)]);
    tick(&mut pilot, &line);
    assert_eq!(
        pilot.pass_side, -1,
        "keep chosen side when the other car crosses the centre"
    );
    for _ in 0..200 {
        tick(&mut pilot, &line);
    }
    assert!(pilot.target_offset_m.abs() <= 4.0 - 1.15);
    pilot.set_traffic(&[car(-10.0, 0.5)]);
    tick(&mut pilot, &line);
    assert_eq!(
        pilot.pass_side, 0,
        "only merge after clearing the other car"
    );
}

#[test]
fn narrow_or_occupied_lane_falls_back_to_following() {
    let mut pilot = Autopilot::default();
    pilot.set_traffic(&[car(10.0, 0.0)]);
    tick(&mut pilot, &line(1.5));
    assert_eq!(pilot.pass_side, 0);
    assert!(pilot.target_speed_mps <= 8.0);
    let mut adjacent = car(0.0, -2.5);
    adjacent.id = 2;
    let mut right = car(-2.0, 2.5);
    right.id = 3;
    pilot.set_traffic(&[car(10.0, 0.0), adjacent, right]);
    tick(&mut pilot, &line(4.0));
    assert_eq!(pilot.pass_side, 0);
}

#[test]
fn upcoming_narrowing_bounds_the_entire_planned_line() {
    let mut line = line(4.0);
    // Width interpolates down along the current straight and into the horizon.
    line.half_width_m[1] = 1.5;
    let mut pilot = Autopilot::default();
    pilot.line_offset_m = 20.0;
    tick(&mut pilot, &line);
    for distance in 0..=70 {
        assert!(
            pilot.target_offset_m.abs()
                <= (line.half_width_at(100.0 + distance as f32) - 1.15).max(0.0) + 1e-5
        );
    }
}

#[test]
fn waiting_in_a_queue_does_not_trigger_stall_recovery() {
    let line = line(1.5);
    let mut pilot = Autopilot::default();
    let mut ahead = car(5.0, 0.0);
    ahead.speed_mps = 0.0;
    pilot.set_traffic(&[ahead]);
    let mut state = VehicleState {
        position: Vec3::Z * 100.0,
        ..Default::default()
    };
    state.wheels[0].contact = true;
    for _ in 0..500 {
        let out = pilot.update(&line, &state, 2.6, 0.5, true, 0.02);
        assert!(out.reset.is_none());
        assert_eq!(out.input.throttle, 0.0);
    }
}

#[test]
fn pace_cannot_raise_the_following_speed_limit() {
    let mut normal = Autopilot::default();
    let mut fast = Autopilot::default();
    fast.pace = 1.1;
    normal.set_traffic(&[car(10.0, 0.0)]);
    fast.set_traffic(&[car(10.0, 0.0)]);
    tick(&mut normal, &line(4.0));
    tick(&mut fast, &line(4.0));
    assert_eq!(
        normal.target_speed_mps.to_bits(),
        fast.target_speed_mps.to_bits()
    );
}

#[test]
fn traffic_controller_repeats_bit_for_bit() {
    let run = || {
        let mut pilot = Autopilot::default();
        let line = line(4.0);
        (0..200)
            .map(|i| {
                pilot.set_traffic(&[car(20.0 - i as f32 * 0.15, 0.3)]);
                let out = tick(&mut pilot, &line);
                [
                    out.input.steer.to_bits(),
                    out.input.throttle.to_bits(),
                    out.input.brake.to_bits(),
                    pilot.target_offset_m.to_bits(),
                    pilot.target_speed_mps.to_bits(),
                ]
            })
            .collect::<Vec<_>>()
    };
    assert_eq!(run(), run());
}
