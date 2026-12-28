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
    #[test]
    fn bump_steer_toe_sign_and_magnitude_match_convention() {
        let link = Linkage {
            kind: Geometry::DoubleWishbone,
            half_track: 0.8,
            camber: 0.0,
            camber_gain: 0.8,
            bump_steer: 0.05,
        };
        let q = 0.02f32;
        let r = link.pose(1.0, q, 0.0);
        let l = link.pose(-1.0, q, 0.0);
        // toe = -side * bump_steer * q（左右镜像符号相反）。
        assert!(
            (r.toe + link.bump_steer * q).abs() < 1e-6,
            "right toe={}",
            r.toe
        );
        assert!(
            (l.toe - link.bump_steer * q).abs() < 1e-6,
            "left toe={}",
            l.toe
        );
        assert!(r.toe < 0.0 && l.toe > 0.0);
        // 改变 bump_steer 幅度应线性改变 toe。
        let mut link2 = link;
        link2.bump_steer = 0.10;
        let r2 = link2.pose(1.0, q, 0.0);
        assert!((r2.toe - 2.0 * r.toe).abs() < 1e-6);
    }

    #[test]
    fn macpherson_pose_matches_documented_signs_over_droop_and_bump() {
        let link = Linkage {
            kind: Geometry::MacPherson,
            half_track: 0.8,
            camber: -0.03,
            camber_gain: 0.55,
            bump_steer: 0.02,
        };
        let r0 = link.pose(1.0, 0.0, 0.0);
        assert!((r0.tilt + link.camber).abs() < 1e-6); // right tilt = -camber
        let bump = link.pose(1.0, 0.03, 0.0);
        let droop = link.pose(1.0, -0.03, 0.0);
        assert!((bump.offset.y - 0.03).abs() < 1e-6);
        assert!((droop.offset.y + 0.03).abs() < 1e-6);
        // 压缩时 lean 增加（右轮 tilt 增大，对应 camber 更负的补偿）且前束按
        // bump_steer 符号变化（右轮压缩 toe 为负）。
        assert!(bump.tilt > r0.tilt);
        assert!(bump.toe < 0.0 && droop.toe > 0.0);
    }
}
