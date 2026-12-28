//! Minimal vehicle contract consumed by the race layer.
//!
//! `DriveSession` owns the fixed-step loop, placement/recovery and telemetry;
//! `RaceField` adds pairwise chassis collision between sessions. Everything else
//! the race layer reads from a vehicle is state or parameters.

use glam::Vec3;
use rd3_sim::sim::{SurfaceProbe, Vehicle, VehicleInput, VehicleSpec, VehicleState};

pub trait SimVehicle {
    /// Advance one fixed physics sub-step.
    fn step(&mut self, world: &dyn SurfaceProbe, input: &VehicleInput, dt: f32);

    fn state(&self) -> &VehicleState;

    /// Mutable state is only needed to clear velocities during non-finite recovery.
    fn state_mut(&mut self) -> &mut VehicleState;

    fn params(&self) -> &VehicleSpec;

    /// Peak lateral tire grip (`mu_peak * lat_mu_scale`) used by the autopilot planner.
    fn lateral_grip_mu(&self) -> f32;

    /// Teleport with zeroed motion and static-sag suspension state.
    fn place(&mut self, position: Vec3, yaw_rad: f32);

    /// Teleport, reset drivetrain/rpm/gear and recompute derived state.
    fn respawn(&mut self, position: Vec3, yaw_rad: f32);

    /// Resolve chassis-vs-chassis contact between two vehicles for one sub-step.
    fn collide_vehicle(&mut self, other: &mut Self, dt: f32);
}

impl SimVehicle for Vehicle {
    fn step(&mut self, world: &dyn SurfaceProbe, input: &VehicleInput, dt: f32) {
        Vehicle::step(self, world, input, dt);
    }

    fn state(&self) -> &VehicleState {
        Vehicle::state(self)
    }

    fn state_mut(&mut self) -> &mut VehicleState {
        Vehicle::state_mut(self)
    }

    fn params(&self) -> &VehicleSpec {
        Vehicle::params(self)
    }

    fn lateral_grip_mu(&self) -> f32 {
        let profile = &Vehicle::brush(self).profile;
        profile.mu_peak * profile.lat_mu_scale
    }

    fn place(&mut self, position: Vec3, yaw_rad: f32) {
        Vehicle::place(self, position, yaw_rad);
    }

    fn respawn(&mut self, position: Vec3, yaw_rad: f32) {
        Vehicle::respawn(self, position, yaw_rad);
    }

    fn collide_vehicle(&mut self, other: &mut Self, dt: f32) {
        Vehicle::collide_vehicle(self, other, dt);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::racing::{DriveMode, DriveSession};
    use rd3_sim::sim::FlatGround;
    use rd3_vehicle_data::assets::{CarData, Mech, MechFile};
    use rd3_vehicle_data::resolve::params_from_car;

    struct MockVehicle {
        state: VehicleState,
        params: VehicleSpec,
        steps: usize,
    }

    impl MockVehicle {
        fn new() -> Self {
            let car = CarData {
                car_id: "mock_vehicle".into(),
                mech: MechFile {
                    named: Mech {
                        mass_kg: Some(1200.0),
                        ..Default::default()
                    },
                },
                sim_mech: None,
                curve: None,
            };
            Self {
                state: VehicleState::default(),
                params: params_from_car(&car),
                steps: 0,
            }
        }
    }

    impl SimVehicle for MockVehicle {
        fn step(&mut self, _world: &dyn SurfaceProbe, _input: &VehicleInput, _dt: f32) {
            self.steps += 1;
        }

        fn state(&self) -> &VehicleState {
            &self.state
        }

        fn state_mut(&mut self) -> &mut VehicleState {
            &mut self.state
        }

        fn params(&self) -> &VehicleSpec {
            &self.params
        }

        fn lateral_grip_mu(&self) -> f32 {
            1.0
        }

        fn place(&mut self, position: Vec3, yaw_rad: f32) {
            self.state.position = position;
            self.state.rotation = glam::Quat::from_rotation_y(yaw_rad);
            self.state.velocity = Vec3::ZERO;
            self.state.angular_velocity = Vec3::ZERO;
        }

        fn respawn(&mut self, position: Vec3, yaw_rad: f32) {
            self.place(position, yaw_rad);
        }

        fn collide_vehicle(&mut self, _other: &mut Self, _dt: f32) {}
    }

    #[test]
    fn drive_session_drives_non_sim_vehicle_through_trait_boundary() {
        let world = FlatGround {
            height: 0.0,
            surface: 0,
        };
        let mut session = DriveSession::new(MockVehicle::new(), None);
        assert_eq!(session.vehicle().lateral_grip_mu(), 1.0);
        session.update(&world, 0.01, DriveMode::Manual(VehicleInput::default()));
        assert!(session.vehicle().steps > 0);
    }
}
