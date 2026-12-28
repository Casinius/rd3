use glam::{Quat, Vec3};
use parry3d::{math::Pose3, query::contact, shape::Triangle};
use rd3_core::{
    assets::{AssetRoot, Bounds, CarData, CollisionMesh, Mech, MechFile},
    geom::{Bvh, Hit},
    sim::{ChassisBox, ChassisContact, SurfaceProbe, Vehicle, VehicleInput},
};

fn car_data() -> CarData {
    CarData {
        car_id: "collision-test".into(),
        mech: MechFile {
            named: Mech {
                mass_kg: Some(1200.0),
                wheelbase_mm: Some(2600.0),
                front_track_width_mm: Some(1600.0),
                front_spring_rate_n_per_mm: Some(60.0),
                rear_spring_rate_n_per_mm: Some(70.0),
                ..Default::default()
            },
        },
        sim_mech: None,
        curve: None,
    }
}

struct Wall;
impl Wall {
    fn triangle() -> Triangle {
        Triangle::new(
            Vec3::new(0.0, -10.0, -10.0),
            Vec3::new(0.0, 10.0, -10.0),
            Vec3::new(0.0, 10.0, 10.0),
        )
    }
}
impl SurfaceProbe for Wall {
    fn ray(&self, _origin: Vec3, _dir: Vec3, _max_dist: f32) -> Option<Hit> {
        None
    }

    fn chassis_contacts(&self, chassis: &ChassisBox, out: &mut Vec<ChassisContact>) {
        let cuboid = chassis.cuboid();
        if let Ok(Some(hit)) = contact(
            &chassis.pose,
            &cuboid,
            &Pose3::identity(),
            &Self::triangle(),
            chassis.prediction,
        ) {
            out.push(ChassisContact {
                point: (hit.point1 + hit.point2) * 0.5,
                normal: -hit.normal1,
                penetration: -hit.dist,
            });
        }
    }
}

#[test]
fn track_collision_bvh_returns_explicit_wall_material_contacts() {
    let positions = vec![
        Vec3::new(0.0, -10.0, -10.0),
        Vec3::new(0.0, 10.0, -10.0),
        Vec3::new(0.0, 10.0, 10.0),
    ];
    let indices = vec![[0, 1, 2]];
    let mut mesh = CollisionMesh {
        positions: positions.clone(),
        indices: indices.clone(),
        tri_surface: vec![6], // ARMCO
        groups: vec![],
        dropped_faces: 0,
        bounds: Bounds {
            min: [0.0, -10.0, -10.0],
            max: [0.0, 10.0, 10.0],
        },
    };
    let bvh = Bvh::build(&positions, &indices);
    let surfaces = AssetRoot::from_env().surfaces().unwrap();
    let chassis = ChassisBox {
        pose: Pose3::from_parts(Vec3::new(-0.8, 0.0, 0.0), Quat::IDENTITY),
        half_extents: Vec3::ONE,
        prediction: 0.0,
    };
    let mut contacts = Vec::new();
    mesh.chassis_contacts(&bvh, &surfaces, &chassis, &mut contacts);
    assert_eq!(contacts.len(), 1);
    assert!(contacts[0].normal.x < -0.99);
    assert!((contacts[0].penetration - 0.2).abs() < 0.02);
    mesh.tri_surface[0] = 0; // TARMAC is never a chassis barrier.
    contacts.clear();
    mesh.chassis_contacts(&bvh, &surfaces, &chassis, &mut contacts);
    assert!(contacts.is_empty());
}

#[test]
fn parry_obb_wall_contact_has_horizontal_wall_to_box_normal_and_depth() {
    let cuboid = parry3d::shape::Cuboid::new(Vec3::splat(1.0));
    let pose = Pose3::from_parts(Vec3::new(-0.8, 0.0, 0.0), Quat::IDENTITY);
    let hit = contact(&pose, &cuboid, &Pose3::identity(), &Wall::triangle(), 0.0)
        .unwrap()
        .expect("overlapping OBB and wall");
    let normal = -hit.normal1;
    assert!(
        normal.x < -0.99,
        "normal should point wall -> box: {normal:?}"
    );
    assert!(normal.y.abs() < 0.01 && normal.z.abs() < 0.01);
    assert!(((-hit.dist) - 0.2).abs() < 0.02, "depth {}", -hit.dist);
}

#[test]
fn chassis_wall_response_is_deterministic_and_stops_crossing() {
    fn run() -> (Vec3, Vec3) {
        let mut vehicle = rd3_core::support::vehicle(&car_data());
        vehicle.place(Vec3::new(-1.5, 0.55, 0.0), 0.0);
        vehicle.set_velocity(Vec3::new(12.0, 0.0, 0.0));
        for _ in 0..300 {
            vehicle.step(&Wall, &VehicleInput::default(), 0.001);
        }
        (vehicle.state().position, vehicle.state().velocity)
    }
    let a = run();
    let b = run();
    assert_eq!(
        a.0.to_array().map(f32::to_bits),
        b.0.to_array().map(f32::to_bits)
    );
    assert_eq!(
        a.1.to_array().map(f32::to_bits),
        b.1.to_array().map(f32::to_bits)
    );
    assert!(a.0.is_finite() && a.1.is_finite());
    assert!(a.0.x < 0.2, "car crossed wall: p={:?}", a.0);
    assert!(
        a.1.x < 1.0,
        "wall failed to remove lateral velocity: v={:?}",
        a.1
    );
}

#[test]
fn overlapping_vehicles_are_separated_without_approach_or_nan() {
    let data = car_data();
    let mut a = rd3_core::support::vehicle(&data);
    let mut b = rd3_core::support::vehicle(&data);
    a.place(Vec3::new(-0.5, 0.55, 0.0), 0.0);
    b.place(Vec3::new(0.5, 0.55, 0.0), 0.0);
    a.set_velocity(Vec3::X * 4.0);
    b.set_velocity(Vec3::ZERO);
    a.collide_vehicle(&mut b, 0.001);
    let relative = a.state().velocity.x - b.state().velocity.x;
    assert!(
        relative <= 1e-4,
        "still approaching along contact normal: {relative}"
    );
    assert!(a.state().position.is_finite() && b.state().position.is_finite());
    assert!(a.state().position.x < b.state().position.x);
    assert!(b.state().position.x - a.state().position.x > 1.0);
}
