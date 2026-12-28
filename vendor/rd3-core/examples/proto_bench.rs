//! 原型车基准：0-100、制动距离、极速、稳态圆周侧向 g（FlatGround）。
//! `cargo run --release -p rd3-core --example proto_bench -- hc06 [hs2k ...]`
use glam::Vec3;
use rd3_core::assets::AssetRoot;
use rd3_core::sim::{FlatGround, SUBSTEP_HZ, Vehicle, VehicleInput};

const DT: f32 = 1.0 / SUBSTEP_HZ;

fn settle(v: &mut Vehicle, g: &FlatGround, steps: usize) {
    for _ in 0..steps {
        v.step(g, &VehicleInput::default(), DT);
    }
}

fn spawn(root: &AssetRoot, id: &str) -> Vehicle {
    let car = root.car(id).expect("car");
    let wheel = root.wheel_geometry(id).ok().flatten();
    let dims = root.body_dims(id).ok().flatten();
    let axle_z = root.axle_z_positions(id).ok().flatten();
    let mut v = rd3_core::support::vehicle_with_wheel_and_body(
        &car,
        wheel,
        dims.map(|d| d.0),
        axle_z,
        dims,
    );
    v.params_mut().auto_shift = true;
    v.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    v
}

fn main() {
    let root = AssetRoot::from_env();
    let g = FlatGround {
        height: 0.0,
        surface: 0,
    };
    let ids: Vec<String> = std::env::args().skip(1).collect();
    let ids = if ids.is_empty() {
        vec!["hc06".into()]
    } else {
        ids
    };
    println!(
        "{:<6} {:>8} {:>10} {:>10} {:>8}",
        "car", "0-100s", "brake100m", "top_kmh", "maxg_lat"
    );
    for id in &ids {
        let mut v = spawn(&root, id);
        settle(&mut v, &g, 1500);
        let full = VehicleInput {
            throttle: 1.0,
            ..Default::default()
        };
        // 0-100
        let mut t = 0.0f32;
        while t < 30.0 {
            v.step(&g, &full, DT);
            t += DT;
            if v.state().speed_mps * 3.6 >= 100.0 {
                break;
            }
        }
        let t0100 = t;
        // top speed: keep full throttle up to 40 s total
        let mut top = v.state().speed_mps;
        let mut t2 = 0.0f32;
        while t2 < 40.0 {
            v.step(&g, &full, DT);
            t2 += DT;
            top = top.max(v.state().speed_mps);
        }
        // braking from 100 km/h
        let brake_dist = {
            let mut v2 = spawn(&root, id);
            settle(&mut v2, &g, 1500);
            while v2.state().speed_mps * 3.6 < 100.0 {
                v2.step(&g, &full, DT);
            }
            let start = v2.state().position;
            let brake = VehicleInput {
                brake: 1.0,
                ..Default::default()
            };
            let mut guard = 0;
            while v2.state().speed_mps > 0.5 && guard < 60000 {
                v2.step(&g, &brake, DT);
                guard += 1;
            }
            (v2.state().position - start).length()
        };
        // 稳态侧向极限（skidpad）：定速 80 km/h，方向盘以 0.01 rad/s 缓慢增加，
        // 用 P 控制器补油门维持车速，记录侧向加速度峰值。
        //
        // 不能用「固定方向盘角 + 固定油门」跑到稳态：方向盘给到 0.3 rad 时
        // 转弯半径只有几米，半油门根本维持不住车速，车掉到 10 km/h 以下，
        // `yaw·v` 于是严重偏低——测出来的是"动力够不够"，不是"抓地够不够"。
        // 定速 + 慢打方向测的才是轮胎侧向极限。
        const TARGET_MPS: f32 = 22.2; // 80 km/h
        let mut v4 = spawn(&root, id);
        settle(&mut v4, &g, 1500);
        while v4.state().speed_mps < TARGET_MPS {
            v4.step(&g, &full, DT);
        }
        let mut max_g = 0.0f32;
        let mut steer = 0.0f32;
        let mut prev_v = v4.state().velocity;
        for _ in 0..40000 {
            let dv = TARGET_MPS - v4.state().speed_mps;
            let inp = VehicleInput {
                throttle: (0.35 + dv * 0.6).clamp(0.0, 1.0),
                steer,
                ..Default::default()
            };
            v4.step(&g, &inp, DT);
            steer = (steer + 1e-5).min(0.7);
            let st = v4.state();
            // 真实的侧向加速度 = 加速度里垂直于速度方向的分量。
            //
            // 不用 `yaw_rate·v`：那只在纯滚动（无侧滑）时等于向心加速度，
            // 甩尾/打转时横摆角速度很大而质心其实在侧滑，会把失控瞬间
            // 当成高侧向 g（1955 年的 W196 一度量出 1.7 g，超过 μ 上限）。
            let a = (st.velocity - prev_v) / DT;
            prev_v = st.velocity;
            let v = st.velocity.length();
            let g_lat = if v > 1.0 {
                let vhat = st.velocity / v;
                let a_perp = a - vhat * a.dot(vhat);
                a_perp.length() / 9.81
            } else {
                0.0
            };
            // β 过滤：真正有意义的"稳态侧向极限"是车身基本对准速度方向时，
            // 侧滑角 >10° 已经是在漂移，不算 skidpad。
            let fwd = st.rotation * Vec3::Z;
            let right = st.rotation * Vec3::X;
            let beta = (st.velocity.dot(right) / st.velocity.dot(fwd).abs().max(0.1))
                .atan()
                .abs();
            if st.speed_mps > 0.7 * TARGET_MPS && beta < 0.30 {
                max_g = max_g.max(g_lat);
            }
        }
        println!(
            "{:<6} {:>8.2} {:>10.1} {:>10.1} {:>8.2}",
            id,
            t0100,
            brake_dist,
            top * 3.6,
            max_g
        );
    }
}
