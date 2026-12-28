use rd3_core::sim::{Vehicle, VehicleState};
// Hold the chassis and prescribed velocities, not the material phase.
pub fn hold_pose(v: &mut Vehicle, mut pose: VehicleState) {
    for (w, current) in pose.wheels.iter_mut().zip(&v.state().wheels) {
        w.spin = current.spin;
    }
    *v.state_mut() = pose;
}
