#include "differential.hpp"

#include <algorithm>
#include <cmath>

namespace rd3::physics {
namespace {

constexpr float OMEGA_FULL_SCALE = 0.15f;

float clamp_lock_ratio(float value)
{
    return std::clamp(value, 0.0f, 1.0f);
}

}  // namespace

float lock_ratio(const Differential& differential)
{
    return differential.kind == DifferentialKind::Open ? 0.0f : clamp_lock_ratio(differential.lock_ratio);
}

float Differential::coupling_limit_nm(float input_torque_nm) const
{
    if (kind == DifferentialKind::Open) return 0.0f;
    return std::fmax(preload_nm, 0.0f) + clamp_lock_ratio(lock_ratio) * std::fabs(input_torque_nm);
}

DiffOutput Differential::split(const DiffInput& input) const
{
    const float input_omega = (input.omega[0] + input.omega[1]) * 0.5f;
    if (kind == DifferentialKind::Open) {
        return {{input.input_torque_nm * 0.5f, input.input_torque_nm * 0.5f}, 0.0f, input_omega};
    }

    const float half = input.input_torque_nm * 0.5f;
    const float limit = coupling_limit_nm(input.input_torque_nm);
    const float diff = input.omega[0] - input.omega[1];
    const float sat = std::clamp(diff / OMEGA_FULL_SCALE, -1.0f, 1.0f);
    const float coupling = limit * sat;
    return {{half - coupling, half + coupling}, coupling, input_omega};
}

}  // namespace rd3::physics
