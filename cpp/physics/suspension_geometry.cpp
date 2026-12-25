#include "suspension_geometry.hpp"

#include <algorithm>
#include <cmath>

namespace rd3::physics {

float Vec3::length() const {
    return std::sqrt(x * x + y * y + z * z);
}

WheelPose Linkage::pose(float side, float q, float opposite) const {
    const auto arm_arc = [q](float length) {
        return length - std::sqrt(std::max(0.0F, length * length - q * q));
    };
    const float gain = camber_gain * q;
    const float toe_value = bump_steer * q;
    const float diff = 0.5F * (q - opposite);
    const float beam = std::asin(std::clamp(diff / half_track, -1.0F, 1.0F));

    // Outboard displacement, forward displacement, inward lean, toe-in.
    float dx{};
    float dz{};
    float lean{};
    float inward{};
    switch (kind) {
    case Geometry::MacPherson:
        dx = 0.06F * q - arm_arc(0.38F);
        dz = -0.035F * q;
        lean = 0.65F * gain;
        inward = toe_value;
        break;
    case Geometry::DoubleWishbone:
        dx = 0.025F * q - arm_arc(0.48F);
        dz = -0.02F * q;
        lean = gain;
        inward = toe_value;
        break;
    case Geometry::MultiLink:
        dx = -0.025F * q;
        dz = -0.08F * q;
        lean = 1.1F * gain;
        inward = toe_value + 0.06F * q;
        break;
    case Geometry::TrailingArm:
        dx = 0.0F;
        dz = arm_arc(0.52F);
        lean = 0.0F;
        inward = 0.0F;
        break;
    case Geometry::SemiTrailingArm:
        dx = -0.2F * arm_arc(0.46F);
        dz = 0.96F * arm_arc(0.46F);
        lean = gain;
        inward = 0.12F * q + toe_value;
        break;
    case Geometry::TorsionBeam:
        dx = 0.0F;
        dz = arm_arc(0.45F);
        lean = 0.35F * beam;
        inward = toe_value + 0.04F * diff;
        break;
    case Geometry::SolidAxle:
        dx = half_track * (std::cos(beam) - 1.0F);
        dz = 0.0F;
        lean = beam;
        inward = 0.0F;
        break;
    case Geometry::Rigid: {
        WheelPose result;
        result.tilt = -side * camber;
        return result;
    }
    }

    WheelPose result;
    result.offset = {side * dx, q, dz};
    result.tilt = side * (lean - camber);
    result.toe = -side * inward;
    return result;
}

}  // namespace rd3::physics
