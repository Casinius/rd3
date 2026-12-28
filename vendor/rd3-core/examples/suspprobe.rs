//! 悬挂行程 / 车身姿态探针：客观量出「悬挂看起来没动」到底动了多少。
//!
//! 两种工况：
//!  1. 定速绕圈（0.10 rad 方向盘）→ 稳态侧倾角、四轮行程；
//!  2. 直线以 25 m/s 过一个 8 cm 高的减速坎 → 行程峰值与车身垂直运动。
//!
//! 用法：`cargo run --release -p rd3-core --example suspprobe -- hc06 [id...]`

use glam::Vec3;
use rd3_core::assets::AssetRoot;
use rd3_core::sim::{DiscPatch, FlatGround, SUBSTEP_HZ, SurfaceProbe, Vehicle, VehicleInput};

const DT: f32 = 1.0 / SUBSTEP_HZ;

/// 平地 + 一个沿 z 的凸起（用于量过坎时的行程）。
struct Bump {
    z0: f32,
    len: f32,
    height: f32,
}

impl SurfaceProbe for Bump {
    fn ray(&self, _origin: Vec3, _dir: Vec3, _max_dist: f32) -> Option<rd3_core::geom::Hit> {
        None
    }
    /// `Hit` 不对外可见，所以这里不用 ray，而是按每个轮子的印迹中心给一个
    /// 水平面高度——足够量「过坎时悬挂走了多少」。
    fn wheel_contact(&self, patch: &mut DiscPatch, _scratch: &mut Vec<u32>) {
        let (mn, mx) = patch.bounds();
        let z = (mn.z + mx.z) * 0.5;
        patch.ground(self.height_at(z), 0);
    }
}

impl Bump {
    fn height_at(&self, z: f32) -> f32 {
        // 余弦包络的凸起，max 在 z0 + len/2。
        if z < self.z0 || z > self.z0 + self.len {
            return 0.0;
        }
        let s = (z - self.z0) / self.len;
        self.height * 0.5 * (1.0 - (s * std::f32::consts::TAU).cos())
    }
}

fn spawn(root: &AssetRoot, id: &str) -> Vehicle {
    let car = root.car(id).expect("car");
    let wheel = root.wheel_geometry(id).ok().flatten();
    let dims = root.body_dims(id).ok().flatten();
    let axle_z = root.axle_z_positions(id).ok().flatten();
    let mut v = rd3_core::support::vehicle_with_wheel_and_body(&car, wheel, None, axle_z, dims);
    v.params_mut().auto_shift = true;
    v.place(Vec3::new(0.0, 1.2, 0.0), 0.0);
    v
}

fn main() {
    let ids: Vec<String> = std::env::args()
        .skip(1)
        .filter(|a| !a.starts_with("--"))
        .collect();
    let ids = if ids.is_empty() {
        vec!["hc06".to_string()]
    } else {
        ids
    };
    let root = AssetRoot::from_env();
    let g = FlatGround {
        height: 0.0,
        surface: 0,
    };

    println!(
        "{:<6} {:>8} {:>8} {:>8} {:>8} {:>8} {:>8} {:>6} {:>7}",
        "car", "sag_mm", "travel", "roll°", "pitch°", "bump_mm", "bumpV", "lat_g", "°/g"
    );

    for id in &ids {
        let mut v = spawn(&root, id);
        // 静止：量静态下沉量（susp_rest_len − 当前长度）。
        for _ in 0..2000 {
            v.step(&g, &Default::default(), DT);
        }
        let pr = v.params().clone();
        if std::env::var("RD3_DBG_STIFF").is_ok() {
            let st = v.state();
            let hub: Vec<f32> = (0..4)
                .map(|i| (st.position.y + pr.wheel_positions[i].y - pr.susp_rest_len[i]) * 1000.0)
                .collect();
            eprintln!(
                "  settled pos_y={:.3} cg={:.3} rest=[{:.3},{:.3}] susp_len=[{:.3},{:.3}] hub_y_mm={hub:?} radius=[{:.3},{:.3}]",
                st.position.y,
                pr.cg_height_m,
                pr.susp_rest_len[0],
                pr.susp_rest_len[2],
                st.wheels[0].suspension_len_m,
                st.wheels[2].suspension_len_m,
                pr.wheel_radius_front_m,
                pr.wheel_radius_rear_m
            );
        }
        let sag_mm = (0..4)
            .map(|i| (pr.susp_rest_len[i] - v.state().wheels[i].suspension_len_m) * 1000.0)
            .sum::<f32>()
            / 4.0;

        // ---- 1. 稳态绕圈 ----
        let mut full = VehicleInput {
            throttle: 1.0,
            ..Default::default()
        };
        let mut v1 = spawn(&root, id);
        while v1.state().speed_mps < 22.0 {
            v1.step(&g, &full, DT);
        }
        full = VehicleInput {
            throttle: 0.45,
            steer: 0.10,
            ..Default::default()
        };
        // 稳态段的实测侧向加速度（速度矢量差分里垂直于速度的分量）。
        let mut prev_v = v1.state().velocity;
        let mut lat_sum = 0.0f32;
        let mut n = 0;
        for i in 0..4000 {
            v1.step(&g, &full, DT);
            let v = v1.state().velocity;
            let speed = v.length();
            if i > 2000 && speed > 1.0 {
                let a = (v - prev_v) / DT;
                let vhat = v / speed;
                lat_sum += (a - vhat * a.dot(vhat)).length();
                n += 1;
            }
            prev_v = v;
        }
        let a_lat = if n > 0 { lat_sum / n as f32 } else { 0.0 };
        let st = v1.state();
        let fwd = st.rotation * Vec3::Z;
        let right = st.rotation * Vec3::X;
        let up = st.rotation * Vec3::Y;
        let roll = right.dot(Vec3::Y).asin().to_degrees();
        let pitch = (-fwd.y).asin().to_degrees();
        let travel_m = (0..4)
            .map(|i| {
                (st.wheels[i].suspension_len_m - (pr.susp_rest_len[i] - sag_mm / 1000.0)).abs()
            })
            .fold(0.0f32, f32::max);
        let travel_mm = travel_m * 1000.0;
        let _ = up;

        // ---- 2. 过坎 ----
        let bump = Bump {
            z0: 40.0,
            len: 1.6,
            height: 0.08,
        };
        let mut v2 = spawn(&root, id);
        let straight = VehicleInput {
            throttle: 1.0,
            ..Default::default()
        };
        let mut peak_mm = 0.0f32;
        let mut peak_vy = 0.0f32;
        let mut passed = false;
        for _ in 0..12000 {
            let z = v2.state().position.z;
            let before = v2.state().velocity.y;
            v2.step(&bump, &straight, DT);
            let after = v2.state().velocity.y;
            if z > bump.z0 && z < bump.z0 + bump.len + 1.0 {
                passed = true;
                for i in 0..4 {
                    let s = v2.state().wheels[i].suspension_len_m;
                    let d = (pr.susp_rest_len[i] - s).abs() * 1000.0;
                    peak_mm = peak_mm.max(d);
                }
                peak_vy = peak_vy.max((after - before).abs() / DT);
            }
            if passed && z > bump.z0 + bump.len + 6.0 {
                break;
            }
        }

        println!(
            "{:<6} {:>8.1} {:>8.1} {:>8.2} {:>8.2} {:>8.1} {:>8.2} {:>6.2} {:>7.2}",
            id,
            sag_mm,
            travel_mm,
            roll,
            pitch,
            peak_mm,
            peak_vy,
            a_lat / 9.81,
            if a_lat > 0.1 {
                roll / (a_lat / 9.81)
            } else {
                0.0
            }
        );
        if std::env::var("RD3_DBG_STIFF").is_ok() {
            let track = pr.half_track_front_m + pr.half_track_rear_m;
            let k_roll = pr.spring_front_n_per_m * track * track * 0.5
                + pr.spring_rear_n_per_m * track * track * 0.5;
            let k_roll_arb = (pr.arb_front_n_per_m + pr.arb_rear_n_per_m) * track * track * 0.5;
            eprintln!(
                "  mass={:.0} cg={:.3} a_f={:.3} a_r={:.3} trk={:.2}  k_f={:.0} k_r={:.0} arb_f={:.0} arb_r={:.0}",
                pr.mass_kg,
                pr.cg_height_m,
                pr.half_track_front_m,
                pr.half_track_rear_m,
                track,
                pr.spring_front_n_per_m,
                pr.spring_rear_n_per_m,
                pr.arb_front_n_per_m,
                pr.arb_rear_n_per_m
            );
            eprintln!(
                "  roll stiffness: springs {:.1} kNm/rad  arb {:.1} kNm/rad  => gradient {:.2} deg/g",
                k_roll / 1000.0,
                k_roll_arb / 1000.0,
                57.3 * (pr.mass_kg * 9.81 * pr.cg_height_m) / (k_roll + k_roll_arb).max(1.0)
            );
        }
    }
}
