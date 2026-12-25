#include "spring.hpp"

#include <algorithm>
#include <cmath>

namespace rd3::physics {

float Linear::force_n(float x_m, float) const {
    return rate * x_m;
}

float Progressive::force_n(float x_m, float) const {
    const float positive_x = std::fmax(x_m, 0.0F);
    return rate * x_m + quadratic * positive_x * positive_x;
}

float DualRate::force_n(float x_m, float) const {
    const float extra = std::fmax(x_m - transition_m, 0.0F) - std::fmax(-transition_m, 0.0F);
    return initial * x_m + (final_rate - initial) * extra;
}

float Helper::force_n(float x_m, float speed_mps) const {
    DualRate equivalent;
    equivalent.initial = main * helper / (main + helper);
    equivalent.final_rate = main;
    equivalent.transition_m = bind_m;
    return equivalent.force_n(x_m, speed_mps);
}

float TorsionBar::force_n(float x_m, float) const {
    const float sin = std::clamp(x_m / arm_m, -0.95F, 0.95F);
    return nm_per_rad * std::asin(sin) / (arm_m * std::sqrt(1.0F - sin * sin));
}

float Leaf::force_n(float x_m, float speed_mps) const {
    return rate * x_m + friction_n * std::tanh(speed_mps / 0.04F);
}

float Air::force_n(float x_m, float) const {
    const float volume_ratio = std::fmax(1.0F - x_m / height_m, 0.1F);
    return pressure_force_n * (std::pow(volume_ratio, -exponent) - 1.0F);
}

}  // namespace rd3::physics
