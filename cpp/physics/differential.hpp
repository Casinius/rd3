#pragma once

#include <array>

namespace rd3::physics {

enum class DifferentialKind { Open, LimitedSlip };

struct DiffInput;
struct DiffOutput;

struct Differential {
    DifferentialKind kind{DifferentialKind::Open};
    float lock_ratio{};
    float preload_nm{};

    float coupling_limit_nm(float input_torque_nm) const;
    DiffOutput split(const DiffInput& input) const;
};

struct DiffInput {
    float input_torque_nm{};
    std::array<float, 2> omega{};
};

struct DiffOutput {
    std::array<float, 2> output_torque_nm{};
    float coupling_torque_nm{};
    float input_omega{};
};

float lock_ratio(const Differential& differential);

}  // namespace rd3::physics
