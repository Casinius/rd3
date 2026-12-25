#pragma once

namespace rd3::physics {

inline constexpr float AMBIENT_C = 20.0F;
inline constexpr float MU_PEAK_TEMP_C = 80.0F;
inline constexpr float MU_PEAK_GAIN = 1.12F;
inline constexpr float BRAKE_FADE_START_C = 400.0F;
inline constexpr float BRAKE_FADE_FULL_C = 700.0F;

struct ThermalState {
    float tire_temp_c{};
    float tire_base_c{};
    float brake_temp_c{};

    ThermalState();
    static ThermalState cold();
    float tire_pressure_ratio() const;
    float tire_mu_multiplier() const;
    float tire_pressure_multiplier() const;
    float brake_fade_multiplier() const;
    void step(float tire_slip_power_w, float brake_power_w, float dt);
};

}  // namespace rd3::physics
