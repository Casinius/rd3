#pragma once

namespace rd3::physics {

struct Spring {
    virtual ~Spring() = default;
    virtual float force_n(float x_m, float speed_mps) const = 0;
};

struct Linear final : Spring {
    float rate{};

    float force_n(float x_m, float speed_mps) const override;
};

struct Progressive final : Spring {
    float rate{};
    float quadratic{};

    float force_n(float x_m, float speed_mps) const override;
};

struct DualRate final : Spring {
    float initial{};
    float final_rate{};
    float transition_m{};

    float force_n(float x_m, float speed_mps) const override;
};

struct Helper final : Spring {
    float main{};
    float helper{};
    float bind_m{};

    float force_n(float x_m, float speed_mps) const override;
};

struct TorsionBar final : Spring {
    float nm_per_rad{};
    float arm_m{};

    float force_n(float x_m, float speed_mps) const override;
};

struct Leaf final : Spring {
    float rate{};
    float friction_n{};

    float force_n(float x_m, float speed_mps) const override;
};

struct Air final : Spring {
    float pressure_force_n{};
    float height_m{};
    float exponent{};

    float force_n(float x_m, float speed_mps) const override;
};

}  // namespace rd3::physics
