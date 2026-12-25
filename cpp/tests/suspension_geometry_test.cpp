#include "../physics/suspension_geometry.hpp"

#include <array>
#include <cassert>
#include <cmath>

namespace {

bool near(float actual, float expected, float tolerance = 1.0e-5F) {
    return std::fabs(actual - expected) <= tolerance;
}

void bridge_rolls_as_one_and_preserves_track_length() {
    using namespace rd3::physics;
    Linkage link{Geometry::SolidAxle, 0.8F, 0.0F, 0.25F, 0.03F};
    const WheelPose left = link.pose(-1.0F, 0.08F, -0.03F);
    const WheelPose right = link.pose(1.0F, -0.03F, 0.08F);
    assert(left.tilt == right.tilt);
    assert(near((Vec3{1.6F, 0.0F, 0.0F} + right.offset - left.offset).length(),
                1.6F, 1.0e-6F));

    for (Geometry kind : {Geometry::MacPherson, Geometry::DoubleWishbone,
                          Geometry::MultiLink, Geometry::TrailingArm,
                          Geometry::SemiTrailingArm, Geometry::TorsionBeam,
                          Geometry::Rigid}) {
        const Linkage geometry{kind, link.half_track, link.camber, link.camber_gain,
                               link.bump_steer};
        const WheelPose l = geometry.pose(-1.0F, 0.04F, 0.0F);
        const WheelPose r = geometry.pose(1.0F, 0.04F, 0.0F);
        assert(l.tilt == -r.tilt);
        assert(l.toe == -r.toe);
        assert(l.offset.x == -r.offset.x);
        assert(l.offset.y == (kind == Geometry::Rigid ? 0.0F : 0.04F));
    }
}

void each_geometry_uses_its_path_and_conventions() {
    using namespace rd3::physics;
    constexpr float q = 0.1F;
    constexpr float side = 1.0F;
    constexpr float camber = 0.02F;
    constexpr float gain = 0.3F * q;
    constexpr float toe = 0.04F * q;
    const float beam = std::asin(0.5F * q / 0.8F);
    const auto arm_arc = [](float length) {
        return length - std::sqrt(length * length - q * q);
    };
    const std::array<Geometry, 8> kinds{
        Geometry::MacPherson, Geometry::DoubleWishbone, Geometry::MultiLink,
        Geometry::TrailingArm, Geometry::SemiTrailingArm, Geometry::TorsionBeam,
        Geometry::SolidAxle, Geometry::Rigid,
    };
    for (Geometry kind : kinds) {
        const Linkage link{kind, 0.8F, camber, 0.3F, 0.04F};
        const WheelPose pose = link.pose(side, q, 0.0F);
        float dx{};
        float dz{};
        float lean{};
        float inward{};
        switch (kind) {
        case Geometry::MacPherson:
            dx = 0.06F * q - arm_arc(0.38F);
            dz = -0.035F * q;
            lean = 0.65F * gain;
            inward = toe;
            break;
        case Geometry::DoubleWishbone:
            dx = 0.025F * q - arm_arc(0.48F);
            dz = -0.02F * q;
            lean = gain;
            inward = toe;
            break;
        case Geometry::MultiLink:
            dx = -0.025F * q;
            dz = -0.08F * q;
            lean = 1.1F * gain;
            inward = toe + 0.06F * q;
            break;
        case Geometry::TrailingArm:
            dz = arm_arc(0.52F);
            break;
        case Geometry::SemiTrailingArm:
            dx = -0.2F * arm_arc(0.46F);
            dz = 0.96F * arm_arc(0.46F);
            lean = gain;
            inward = 0.12F * q + toe;
            break;
        case Geometry::TorsionBeam:
            dz = arm_arc(0.45F);
            lean = 0.35F * beam;
            inward = toe + 0.04F * (0.5F * q);
            break;
        case Geometry::SolidAxle:
            dx = 0.8F * (std::cos(beam) - 1.0F);
            lean = beam;
            break;
        case Geometry::Rigid:
            assert(pose.offset.x == 0.0F && pose.offset.y == 0.0F &&
                   pose.offset.z == 0.0F);
            assert(pose.tilt == -camber && pose.toe == 0.0F);
            continue;
        }
        assert(near(pose.offset.x, dx));
        assert(near(pose.offset.y, q));
        assert(near(pose.offset.z, dz));
        assert(near(pose.tilt, lean - camber));
        assert(near(pose.toe, -inward));
    }
}

void safe_travel_and_rigid_behavior() {
    using namespace rd3::physics;
    const Linkage solid{Geometry::SolidAxle, 0.8F, 0.01F, 0.2F, 0.03F};
    // Extreme differential travel clamps the beam angle instead of passing an
    // out-of-domain value to asin; resulting values remain finite.
    const WheelPose clamped = solid.pose(1.0F, 10.0F, -10.0F);
    assert(std::isfinite(clamped.offset.x));
    assert(std::isfinite(clamped.tilt));
    assert(near(clamped.tilt, 1.57079632679F - 0.01F));

    // Arc geometries clamp a negative radicand to zero at travel beyond arm length.
    const WheelPose beyond_arm = Linkage{Geometry::TrailingArm, 0.8F, 0.0F, 0.0F, 0.0F}
                                     .pose(1.0F, 1.0F, 0.0F);
    assert(near(beyond_arm.offset.z, 0.52F));
    assert(std::isfinite(beyond_arm.offset.z));

    const Linkage rigid{Geometry::Rigid, 0.8F, 0.07F, 10.0F, 10.0F};
    const WheelPose left = rigid.pose(-1.0F, 2.0F, -3.0F);
    const WheelPose right = rigid.pose(1.0F, 2.0F, -3.0F);
    assert(left.offset.length() == 0.0F && right.offset.length() == 0.0F);
    assert(left.toe == 0.0F && right.toe == 0.0F);
    assert(left.tilt == 0.07F && right.tilt == -0.07F);
}

}  // namespace

int main() {
    bridge_rolls_as_one_and_preserves_track_length();
    each_geometry_uses_its_path_and_conventions();
    safe_travel_and_rigid_behavior();
}
