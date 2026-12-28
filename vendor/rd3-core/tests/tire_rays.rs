//! 仅提供 ray 的兼容世界，接触采样数：每胎 3 条横向射线 + 车底 1 条防穿地。

use std::cell::Cell;

use glam::Vec3;
use rd3_core::assets::{CarData, Mech, MechFile};
use rd3_core::geom::Hit;
use rd3_core::sim::{SurfaceProbe, Vehicle};

fn test_car() -> CarData {
    CarData {
        car_id: "test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                engine_idle_speed_rad_s: Some(100.0),
                engine_max_speed_rad_s: Some(700.0),
                drive_layout: Some("Rear".into()),
                front_spring_rate_n_per_mm: Some(60.0),
                rear_spring_rate_n_per_mm: Some(70.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

/// 平地，记录 ray 调用次数。
struct CountingGround {
    rays: Cell<u32>,
}

impl SurfaceProbe for CountingGround {
    fn ray(&self, origin: Vec3, dir: Vec3, _max_dist: f32) -> Option<Hit> {
        self.rays.set(self.rays.get() + 1);
        if dir.y >= -1e-6 {
            return None;
        }
        let t = origin.y / -dir.y;
        if t < 0.0 {
            return None;
        }
        Some(Hit {
            t,
            point: origin + dir * t,
            normal: Vec3::Y,
            tri: 0,
            surface: 0,
        })
    }
}

#[test]
fn three_rays_per_wheel_plus_one_belly_ray() {
    let ground = CountingGround { rays: Cell::new(0) };
    let mut vehicle = rd3_core::support::vehicle(&test_car());
    vehicle.place(Vec3::Y * vehicle.params().cg_height_m, 0.0);
    vehicle.step(&ground, &Default::default(), 1.0 / 1000.0);

    // 4 轮 × 3 条 + belly_clamp 1 条
    assert_eq!(ground.rays.get(), 13, "每胎应打 3 条横向射线");
    for (i, wheel) in vehicle.state().wheels.iter().enumerate() {
        assert!(wheel.contact, "轮 {i} 应接触平地");
        assert_eq!(wheel.contact_samples, 3, "轮 {i} 应命中 3 个采样点");
    }
}
