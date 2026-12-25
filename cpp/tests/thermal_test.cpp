#include "../physics/thermal.hpp"

#include <cassert>
#include <cmath>

namespace {

using namespace rd3::physics;

bool near(float actual, float expected, float tolerance = 1.0e-4F) {
    return std::fabs(actual - expected) < tolerance;
}

void cold_state_is_unity() {
    const ThermalState s = ThermalState::cold();
    assert(near(s.tire_mu_multiplier(), 1.0F));
    assert(near(s.brake_fade_multiplier(), 1.0F));
    assert(near(s.tire_pressure_ratio(), 1.0F));
    const ThermalState default_state;
    assert(default_state.tire_temp_c == AMBIENT_C);
    assert(default_state.tire_base_c == AMBIENT_C);
    assert(default_state.brake_temp_c == AMBIENT_C);
}

void mu_rises_to_peak_then_falls_when_overheated() {
    ThermalState s = ThermalState::cold();
    s.tire_temp_c = MU_PEAK_TEMP_C;
    const float peak = s.tire_mu_multiplier();
    assert(std::fabs(peak - MU_PEAK_GAIN) < 0.05F);
    s.tire_temp_c = 50.0F;
    assert(s.tire_mu_multiplier() > 1.0F);
    assert(s.tire_mu_multiplier() < peak);
    s.tire_temp_c = 200.0F;
    assert(s.tire_mu_multiplier() < 1.0F);
}

void pressure_ratio_tracks_absolute_temperature() {
    ThermalState s = ThermalState::cold();
    s.tire_temp_c = 60.0F;
    assert(std::fabs(s.tire_pressure_ratio() - 1.136F) < 0.01F);
}

void heat_cools_back_toward_ambient() {
    ThermalState s = ThermalState::cold();
    for (int i = 0; i < 1000; ++i) {
        s.step(100'000.0F, 0.0F, 0.001F);
    }
    assert(s.tire_temp_c > AMBIENT_C + 30.0F);
    for (int i = 0; i < 600'000; ++i) {
        s.step(0.0F, 0.0F, 0.001F);
    }
    assert(std::fabs(s.tire_temp_c - AMBIENT_C) < 1.0F);
}

void brake_fade_is_monotonic() {
    const auto sample = [](float temperature) {
        ThermalState s = ThermalState::cold();
        s.brake_temp_c = temperature;
        return s.brake_fade_multiplier();
    };
    assert(sample(BRAKE_FADE_START_C) >= 0.999F);
    const float mid = sample(0.5F * (BRAKE_FADE_START_C + BRAKE_FADE_FULL_C));
    assert(mid < 1.0F && mid > 0.55F);
    assert(std::fabs(sample(BRAKE_FADE_FULL_C) - 0.55F) < 1.0e-3F);
}

void pressure_and_temperature_clamps_match_contract() {
    ThermalState s = ThermalState::cold();
    s.tire_temp_c = -100.0F;
    s.tire_base_c = -100.0F;
    assert(near(s.tire_pressure_ratio(), 1.0F));
    s.tire_base_c = 500.0F;
    s.tire_temp_c = -1000.0F;
    assert(near(s.tire_pressure_ratio(), 0.5F));
    s.tire_base_c = 20.0F;
    s.tire_temp_c = 1000.0F;
    assert(near(s.tire_pressure_ratio(), 2.0F));

    s = ThermalState::cold();
    s.step(1.0e10F, 1.0e10F, 1.0F);
    assert(s.tire_temp_c == 400.0F);
    assert(s.brake_temp_c == 1400.0F);
    s = ThermalState::cold();
    s.tire_temp_c += 1.0F;
    s.brake_temp_c += 1.0F;
    s.step(0.0F, 0.0F, 1.0e6F);
    assert(s.tire_temp_c == AMBIENT_C - 40.0F);
    assert(s.brake_temp_c == AMBIENT_C - 40.0F);
}

void negative_power_is_ignored() {
    ThermalState negative = ThermalState::cold();
    ThermalState zero = ThermalState::cold();
    negative.tire_temp_c = zero.tire_temp_c = 100.0F;
    negative.brake_temp_c = zero.brake_temp_c = 500.0F;
    negative.step(-100'000.0F, -100'000.0F, 0.01F);
    zero.step(0.0F, 0.0F, 0.01F);
    assert(negative.tire_temp_c == zero.tire_temp_c);
    assert(negative.brake_temp_c == zero.brake_temp_c);
}

}  // namespace

int main() {
    cold_state_is_unity();
    mu_rises_to_peak_then_falls_when_overheated();
    pressure_ratio_tracks_absolute_temperature();
    heat_cools_back_toward_ambient();
    brake_fade_is_monotonic();
    pressure_and_temperature_clamps_match_contract();
    negative_power_is_ignored();
}
