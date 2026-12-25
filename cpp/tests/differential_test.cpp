#include "../physics/differential.hpp"

#include <array>
#include <cassert>
#include <cmath>

namespace {

using rd3::physics::Differential;
using rd3::physics::DifferentialKind;
using rd3::physics::DiffInput;
using rd3::physics::DiffOutput;
using rd3::physics::lock_ratio;

constexpr float T = 1200.0f;

bool near(float actual, float expected, float epsilon = 1e-4f)
{
    return std::fabs(actual - expected) < epsilon;
}

Differential lsd(float ratio, float preload)
{
    return {DifferentialKind::LimitedSlip, ratio, preload};
}

void open_splits_equally_regardless_of_speed()
{
    const Differential d{DifferentialKind::Open};
    for (const auto omega : {std::array<float, 2>{10.0f, 10.0f},
                             std::array<float, 2>{10.0f, 60.0f},
                             std::array<float, 2>{-40.0f, -41.0f},
                             std::array<float, 2>{0.0f, 300.0f}}) {
        const DiffOutput o = d.split({T, omega});
        assert((o.output_torque_nm == std::array<float, 2>{T * 0.5f, T * 0.5f}));
        assert(near(o.output_torque_nm[0] + o.output_torque_nm[1], T, 1e-3f));
        assert(o.coupling_torque_nm == 0.0f);
    }
}

void input_omega_is_the_mean_of_both_ends()
{
    const Differential d{DifferentialKind::Open};
    assert(d.split({T, {10.0f, 60.0f}}).input_omega == 35.0f);
    assert(d.split({0.0f, {-40.0f, -42.0f}}).input_omega == -41.0f);
}

void zero_and_negative_inputs_pass_through()
{
    const Differential d{DifferentialKind::Open};
    assert((d.split({0.0f, {5.0f, 5.0f}}).output_torque_nm
        == std::array<float, 2>{0.0f, 0.0f}));
    assert((d.split({-80.0f, {5.0f, 5.0f}}).output_torque_nm
        == std::array<float, 2>{-40.0f, -40.0f}));
}

void center_then_axle_chain_conserves_torque()
{
    const Differential d{DifferentialKind::Open};
    const DiffOutput o = d.split({T, {20.0f, 24.0f}});
    float total = 0.0f;
    for (const float axle_torque : o.output_torque_nm) {
        const DiffOutput a = d.split({axle_torque, {20.0f, 20.0f}});
        assert((a.output_torque_nm == std::array<float, 2>{T * 0.25f, T * 0.25f}));
        total += a.output_torque_nm[0] + a.output_torque_nm[1];
    }
    assert(near(total, T, 1e-3f));
}

void lsd_matches_open_when_omega_equal()
{
    const Differential open{DifferentialKind::Open};
    const Differential d = lsd(0.5f, 50.0f);
    for (const float t : {0.0f, 200.0f, 1200.0f, -300.0f}) {
        const DiffInput input{t, {30.0f, 30.0f}};
        const DiffOutput a = open.split(input);
        const DiffOutput b = d.split(input);
        assert(near(a.output_torque_nm[0], b.output_torque_nm[0]));
        assert(near(a.output_torque_nm[1], b.output_torque_nm[1]));
        assert(b.coupling_torque_nm == 0.0f);
        assert(a.input_omega == b.input_omega);
    }
}

void lsd_moves_torque_from_fast_to_slow_side_and_conserves_sum()
{
    const Differential d = lsd(0.4f, 20.0f);
    const DiffOutput o = d.split({1000.0f, {60.0f, 20.0f}});
    assert(o.coupling_torque_nm > 0.0f);
    assert(o.output_torque_nm[0] < 500.0f);
    assert(o.output_torque_nm[1] > 500.0f);
    assert(near(o.output_torque_nm[0] + o.output_torque_nm[1], 1000.0f, 1e-3f));

    const DiffOutput o2 = d.split({1000.0f, {20.0f, 60.0f}});
    assert(near(o2.coupling_torque_nm, -o.coupling_torque_nm));
    assert(near(o2.output_torque_nm[0], o.output_torque_nm[1]));
    assert(near(o2.output_torque_nm[1], o.output_torque_nm[0]));
}

void lsd_coupling_is_bounded_by_limit()
{
    const Differential d = lsd(0.3f, 25.0f);
    for (const float t : {0.0f, 500.0f, 1500.0f, -800.0f}) {
        for (const float diff : {0.0f, 0.01f, 0.5f, 5.0f, 500.0f}) {
            const DiffOutput o = d.split({t, {diff, 0.0f}});
            const float limit = 25.0f + 0.3f * std::fabs(t);
            assert(std::fabs(o.coupling_torque_nm) <= limit + 1e-3f);
            assert(near(o.output_torque_nm[0] + o.output_torque_nm[1], t, 1e-3f));
        }
    }
    const DiffOutput o = d.split({1000.0f, {5.0f, -5.0f}});
    assert(near(o.coupling_torque_nm, 25.0f + 300.0f, 1e-3f));
}

void lsd_clamps_parameters_and_preload_holds_with_zero_torque()
{
    const Differential d = lsd(5.0f, 40.0f);
    const DiffOutput o = d.split({0.0f, {10.0f, 0.0f}});
    assert(near(lock_ratio(d), 1.0f));
    assert(near(d.coupling_limit_nm(0.0f), 40.0f));
    assert(near(o.coupling_torque_nm, 40.0f));
    assert(near(o.output_torque_nm[0], -40.0f));
    assert(near(o.output_torque_nm[1], 40.0f));
    assert(near(o.output_torque_nm[0] + o.output_torque_nm[1], 0.0f, 1e-6f));
}

void lsd_zero_lock_and_zero_preload_equals_open()
{
    const Differential open{DifferentialKind::Open};
    const Differential d = lsd(0.0f, 0.0f);
    for (const auto omega : {std::array<float, 2>{10.0f, 10.0f},
                             std::array<float, 2>{10.0f, 60.0f},
                             std::array<float, 2>{-40.0f, -41.0f}}) {
        const DiffInput input{T, omega};
        assert(open.split(input).output_torque_nm == d.split(input).output_torque_nm);
        assert(open.split(input).coupling_torque_nm == d.split(input).coupling_torque_nm);
        assert(open.split(input).input_omega == d.split(input).input_omega);
    }
}

}  // namespace

int main()
{
    open_splits_equally_regardless_of_speed();
    input_omega_is_the_mean_of_both_ends();
    zero_and_negative_inputs_pass_through();
    center_then_axle_chain_conserves_torque();
    lsd_matches_open_when_omega_equal();
    lsd_moves_torque_from_fast_to_slow_side_and_conserves_sum();
    lsd_coupling_is_bounded_by_limit();
    lsd_clamps_parameters_and_preload_holds_with_zero_torque();
    lsd_zero_lock_and_zero_preload_equals_open();
}
