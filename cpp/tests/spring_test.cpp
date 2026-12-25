#include "../physics/spring.hpp"

#include <array>
#include <cassert>
#include <cmath>

namespace {

bool near(float actual, float expected, float tolerance = 1.0e-5F) {
    return std::fabs(actual - expected) <= tolerance;
}

void rates_and_continuity() {
    using namespace rd3::physics;

    Linear linear;
    linear.rate = 1000.0F;
    Progressive progressive;
    progressive.rate = 1000.0F;
    progressive.quadratic = 5000.0F;
    DualRate dual;
    dual.initial = 1000.0F;
    dual.final_rate = 2000.0F;
    dual.transition_m = 0.01F;
    Helper helper;
    helper.main = 2000.0F;
    helper.helper = 2000.0F;
    helper.bind_m = -0.01F;
    TorsionBar bar;
    bar.nm_per_rad = 10.0F;
    bar.arm_m = 0.1F;
    Leaf leaf;
    leaf.rate = 1000.0F;
    leaf.friction_n = 10.0F;
    Air air;
    air.pressure_force_n = 100.0F;
    air.height_m = 0.1F;
    air.exponent = 1.3F;

    const std::array<const Spring*, 7> springs{
        &linear, &progressive, &dual, &helper, &bar, &leaf, &air,
    };
    for (const Spring* spring : springs) {
        assert(near(spring->force_n(0.0F, 0.0F), 0.0F));
        assert(spring->force_n(-0.02F, 0.0F) < 0.0F);
        assert(spring->force_n(0.02F, 0.0F) > 0.0F);
    }
    assert(near(dual.force_n(0.02F, 0.0F), 30.0F));
    assert(near(helper.force_n(-0.02F, 0.0F), -30.0F));
    assert(progressive.force_n(0.02F, 0.0F) > linear.force_n(0.02F, 0.0F));
    assert(leaf.force_n(0.02F, 0.1F) > leaf.force_n(0.02F, -0.1F));
    assert(air.force_n(0.02F, 0.0F) > -air.force_n(-0.02F, 0.0F));
}

void edge_semantics() {
    using namespace rd3::physics;

    // Progressive stiffness only adds its quadratic term in bump.
    Progressive progressive;
    progressive.rate = 100.0F;
    progressive.quadratic = 1000.0F;
    assert(near(progressive.force_n(-0.1F, 5.0F), -10.0F));
    assert(near(progressive.force_n(0.1F, -5.0F), 20.0F));

    // The dual-rate expression preserves the initial rate in droop and
    // transitions continuously to final_rate after transition_m.
    DualRate dual;
    dual.initial = 100.0F;
    dual.final_rate = 300.0F;
    dual.transition_m = 0.02F;
    assert(near(dual.force_n(-0.01F, 0.0F), -1.0F));
    assert(near(dual.force_n(0.02F, 0.0F), 2.0F));
    assert(near(dual.force_n(0.03F, 0.0F), 5.0F));

    // A helper bound below rest is already at its main spring rate.
    Helper helper;
    helper.main = 2000.0F;
    helper.helper = 2000.0F;
    helper.bind_m = -0.01F;
    assert(near(helper.force_n(0.02F, 0.0F), 40.0F));

    // The torsion-bar sine argument is clamped to +/-0.95.
    TorsionBar bar;
    bar.nm_per_rad = 10.0F;
    bar.arm_m = 0.1F;
    const float clamp_force = 10.0F * std::asin(0.95F) /
                              (0.1F * std::sqrt(1.0F - 0.95F * 0.95F));
    assert(near(bar.force_n(10.0F, 0.0F), clamp_force));
    assert(near(bar.force_n(-10.0F, 0.0F), -clamp_force));
    assert(near(bar.force_n(10.0F, -100.0F), bar.force_n(10.0F, 0.0F)));

    // Leaf friction opposes motion direction and approaches its bounded term.
    Leaf leaf;
    leaf.rate = 100.0F;
    leaf.friction_n = 10.0F;
    assert(near(leaf.force_n(0.0F, 0.0F), 0.0F));
    assert(leaf.force_n(0.0F, 100.0F) > 9.9F);
    assert(leaf.force_n(0.0F, -100.0F) < -9.9F);

    // Air force has a 0.1 minimum volume ratio, avoiding singular compression.
    Air air;
    air.pressure_force_n = 100.0F;
    air.height_m = 0.1F;
    air.exponent = 1.3F;
    const float max_force = 100.0F * (std::pow(0.1F, -1.3F) - 1.0F);
    assert(near(air.force_n(0.1F, 0.0F), max_force));
    assert(near(air.force_n(1.0F, 0.0F), max_force));
    assert(near(air.force_n(1.0F, -5.0F), air.force_n(1.0F, 0.0F)));
}

}  // namespace

int main() {
    rates_and_continuity();
    edge_semantics();
}
