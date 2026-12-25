#include "thermal.hpp"

#include <algorithm>
#include <cmath>

namespace rd3::physics {
namespace {

constexpr float TIRE_HEAT_CAPACITY_J_PER_K = 2000.0F;
constexpr float TIRE_COOLING_W_PER_K = 20.0F;
constexpr float BRAKE_HEAT_CAPACITY_J_PER_K = 1200.0F;
constexpr float BRAKE_COOLING_W_PER_K = 30.0F;
constexpr float MU_HOT_FLOOR = 0.70F;
constexpr float MU_OVERHEAT_SCALE_C = 70.0F;
constexpr float BRAKE_FADE_FLOOR = 0.55F;
constexpr float PRESSURE_DEV_SCALE = 0.25F;
constexpr float PRESSURE_MU_LOSS = 0.10F;

}  // namespace

ThermalState::ThermalState()
    : tire_temp_c(AMBIENT_C), tire_base_c(AMBIENT_C), brake_temp_c(AMBIENT_C) {}

ThermalState ThermalState::cold() {
    return ThermalState{};
}

float ThermalState::tire_pressure_ratio() const {
    const float t = std::fmax(tire_temp_c, -60.0F) + 273.15F;
    const float t0 = std::fmax(tire_base_c, -60.0F) + 273.15F;
    return std::clamp(t / t0, 0.5F, 2.0F);
}

float ThermalState::tire_mu_multiplier() const {
    const float t = std::fmax(tire_temp_c, AMBIENT_C);
    const float warm = std::clamp((t - AMBIENT_C) / (MU_PEAK_TEMP_C - AMBIENT_C), 0.0F, 1.0F);
    const float smooth_warm = warm * warm * (3.0F - 2.0F * warm);
    const float mu_temp = 1.0F + (MU_PEAK_GAIN - 1.0F) * smooth_warm;
    const float over = std::clamp((t - MU_PEAK_TEMP_C) / MU_OVERHEAT_SCALE_C, 0.0F, 1.0F);
    const float mu_hot = MU_PEAK_GAIN + (MU_HOT_FLOOR - MU_PEAK_GAIN) * over;
    return std::fmin(mu_temp, mu_hot) * tire_pressure_multiplier();
}

float ThermalState::tire_pressure_multiplier() const {
    const float dev = std::fabs(tire_pressure_ratio() - 1.0F);
    const float excess = std::clamp((dev - PRESSURE_DEV_SCALE) / PRESSURE_DEV_SCALE, 0.0F, 1.0F);
    return 1.0F - PRESSURE_MU_LOSS * excess;
}

float ThermalState::brake_fade_multiplier() const {
    const float hot = std::clamp((brake_temp_c - BRAKE_FADE_START_C) /
                                     (BRAKE_FADE_FULL_C - BRAKE_FADE_START_C),
                                 0.0F, 1.0F);
    return 1.0F - (1.0F - BRAKE_FADE_FLOOR) * hot;
}

void ThermalState::step(float tire_slip_power_w, float brake_power_w, float dt) {
    const float p_tire = std::fmax(tire_slip_power_w, 0.0F);
    const float p_brake = std::fmax(brake_power_w, 0.0F);
    tire_temp_c += ((p_tire - TIRE_COOLING_W_PER_K * (tire_temp_c - AMBIENT_C)) /
                    TIRE_HEAT_CAPACITY_J_PER_K) * dt;
    brake_temp_c += ((p_brake - BRAKE_COOLING_W_PER_K * (brake_temp_c - AMBIENT_C)) /
                     BRAKE_HEAT_CAPACITY_J_PER_K) * dt;
    tire_temp_c = std::clamp(tire_temp_c, AMBIENT_C - 40.0F, 400.0F);
    brake_temp_c = std::clamp(brake_temp_c, AMBIENT_C - 40.0F, 1400.0F);
}

}  // namespace rd3::physics
