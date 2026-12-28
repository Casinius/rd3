//! 只读 0–100 传动轨迹：`cargo run --release -p rd3-core --example accel_trace -- hc06 > /tmp/hc06.csv`
//! 与 proto_bench 使用同一出生、静置和全油门流程；CSV 每 10 ms 输出一次，档位切换额外输出。
use glam::Vec3;
use rd3_core::assets::AssetRoot;
use rd3_core::sim::{FlatGround, SUBSTEP_HZ, Vehicle, VehicleInput};

fn main() {
    let id = std::env::args().nth(1).unwrap_or_else(|| "hc06".into());
    let root = AssetRoot::from_env();
    let car = root.car(&id).expect("car");
    let wheel = root.wheel_geometry(&id).ok().flatten();
    let dims = root.body_dims(&id).ok().flatten();
    let axle_z = root.axle_z_positions(&id).ok().flatten();
    let mut v = rd3_core::support::vehicle_with_wheel_and_body(
        &car,
        wheel,
        dims.map(|d| d.0),
        axle_z,
        dims,
    );
    v.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    let ground = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let dt = 1.0 / SUBSTEP_HZ;
    for _ in 0..1500 {
        v.step(&ground, &VehicleInput::default(), dt);
    }
    let full = VehicleInput {
        throttle: 1.0,
        request_auto_shift: true,
        ..Default::default()
    };
    println!(
        "step,time_s,speed_kmh,gear,rpm,shift_remaining_s,tc_applied,actual_throttle,traction_limit_n,torque_limit_nm,torque_limited,engine_torque_nm,fl_spin,fr_spin,rl_spin,rr_spin,fl_slip,fr_slip,rl_slip,rr_slip,fl_fx,fr_fx,rl_fx,rr_fx,fl_fz,fr_fz,rl_fz,rr_fz"
    );
    let mut last_gear = v.state().gear;
    for step in 1..=30 * SUBSTEP_HZ as usize {
        v.step(&ground, &full, dt);
        let s = v.state();
        let d = v.drivetrain_diagnostics();
        if step % 10 == 0 || s.gear != last_gear || s.speed_mps * 3.6 >= 100.0 {
            print!(
                "{step},{:.3},{:.4},{},{:.3},{:.4},{:.4},{:.4},{:.3},{:.3},{},{:.3}",
                step as f32 * dt,
                s.speed_mps * 3.6,
                s.gear,
                s.rpm,
                d.shift_remaining_s,
                d.tc_applied,
                d.actual_throttle,
                d.traction_limit_n,
                d.torque_limit_nm,
                d.torque_limited as u8,
                d.engine_torque_nm
            );
            for w in &s.wheels {
                print!(",{:.4}", w.spin_vel);
            }
            for w in &s.wheels {
                print!(",{:.4}", w.slip_ratio);
            }
            for w in &s.wheels {
                print!(",{:.3}", w.force_long_n);
            }
            for w in &s.wheels {
                print!(",{:.3}", w.load_n);
            }
            println!();
        }
        last_gear = s.gear;
        if s.speed_mps * 3.6 >= 100.0 {
            break;
        }
    }
}
