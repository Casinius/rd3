//! Parameterized wheel paths. Distances in metres, angles in radians.
use glam::Vec3;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Geometry {
    MacPherson,
    DoubleWishbone,
    MultiLink,
    TrailingArm,
    SemiTrailingArm,
    TorsionBeam,
    SolidAxle,
    Rigid,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct WheelPose {
    pub offset: Vec3,
    /// Signed rotation about local +Z, mirrored between left and right.
    pub tilt: f32,
    pub toe: f32,
}

#[derive(Debug, Clone, Copy)]
pub struct Linkage {
    pub kind: Geometry,
    pub half_track: f32,
    pub camber: f32,
    pub camber_gain: f32,
    pub bump_steer: f32,
}

impl Linkage {
    /// q is travel above ride height. side = -1 on the left, +1 on the right.
    pub fn pose(self, side: f32, q: f32, opposite: f32) -> WheelPose {
        use Geometry::*;
        let arm_arc = |length: f32| length - (length * length - q * q).max(0.0).sqrt();
        let gain = self.camber_gain * q;
        let toe = self.bump_steer * q;
        let diff = 0.5 * (q - opposite);
        let beam = (diff / self.half_track).clamp(-1.0, 1.0).asin();
        // Outboard displacement, forward displacement, inward lean, toe-in.
        let (dx, dz, lean, inward) = match self.kind {
            MacPherson => (0.06 * q - arm_arc(0.38), -0.035 * q, 0.65 * gain, toe),
            DoubleWishbone => (0.025 * q - arm_arc(0.48), -0.02 * q, gain, toe),
            MultiLink => (-0.025 * q, -0.08 * q, 1.1 * gain, toe + 0.06 * q),
            TrailingArm => (0.0, arm_arc(0.52), 0.0, 0.0),
            SemiTrailingArm => (
                -0.2 * arm_arc(0.46),
                0.96 * arm_arc(0.46),
                gain,
                0.12 * q + toe,
            ),
            TorsionBeam => (0.0, arm_arc(0.45), 0.35 * beam, toe + 0.04 * diff),
            SolidAxle => (self.half_track * (beam.cos() - 1.0), 0.0, beam, 0.0),
            Rigid => {
                return WheelPose {
                    tilt: -side * self.camber,
                    ..Default::default()
                };
            }
        };
        WheelPose {
            offset: Vec3::new(side * dx, q, dz),
            tilt: side * (lean - self.camber),
            toe: -side * inward,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn bridge_rolls_as_one_and_preserves_track_length() {
        let link = Linkage {
            kind: Geometry::SolidAxle,
            half_track: 0.8,
            camber: 0.0,
            camber_gain: 0.25,
            bump_steer: 0.03,
        };
        let l = link.pose(-1.0, 0.08, -0.03);
        let r = link.pose(1.0, -0.03, 0.08);
        assert_eq!(l.tilt, r.tilt);
        assert!(((Vec3::X * 1.6 + r.offset - l.offset).length() - 1.6).abs() < 1e-6);
        for kind in [
            Geometry::MacPherson,
            Geometry::DoubleWishbone,
            Geometry::MultiLink,
            Geometry::TrailingArm,
            Geometry::SemiTrailingArm,
            Geometry::TorsionBeam,
            Geometry::Rigid,
        ] {
            let g = Linkage { kind, ..link };
            let l = g.pose(-1.0, 0.04, 0.0);
            let r = g.pose(1.0, 0.04, 0.0);
            assert_eq!(l.tilt, -r.tilt);
            assert_eq!(l.toe, -r.toe);
            assert_eq!(l.offset.x, -r.offset.x);
            assert_eq!(l.offset.y, if kind == Geometry::Rigid { 0.0 } else { 0.04 });
        }
    }
}
