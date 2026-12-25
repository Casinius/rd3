#pragma once

namespace rd3::physics {

struct Vec3 {
    float x{};
    float y{};
    float z{};

    constexpr Vec3() = default;
    constexpr Vec3(float x_value, float y_value, float z_value)
        : x(x_value), y(y_value), z(z_value) {}

    constexpr Vec3 operator+(const Vec3& other) const {
        return {x + other.x, y + other.y, z + other.z};
    }
    constexpr Vec3 operator-(const Vec3& other) const {
        return {x - other.x, y - other.y, z - other.z};
    }
    constexpr Vec3 operator*(float scalar) const {
        return {x * scalar, y * scalar, z * scalar};
    }
    float length() const;
};

constexpr Vec3 operator*(float scalar, const Vec3& vector) {
    return vector * scalar;
}

enum class Geometry {
    MacPherson,
    DoubleWishbone,
    MultiLink,
    TrailingArm,
    SemiTrailingArm,
    TorsionBeam,
    SolidAxle,
    Rigid,
};

struct WheelPose {
    Vec3 offset{};
    // Signed rotation about local +Z, mirrored between left and right.
    float tilt{};
    float toe{};
};

struct Linkage {
    Geometry kind{Geometry::MacPherson};
    float half_track{};
    float camber{};
    float camber_gain{};
    float bump_steer{};

    // q is travel above ride height. side = -1 on the left, +1 on the right.
    WheelPose pose(float side, float q, float opposite) const;
};

}  // namespace rd3::physics
