#pragma once

#include <algorithm>
#include <cmath>

namespace rd3 {

// Rate means an intention to move the virtual steering control, not a wheel angle.
// Position is an absolute calibrated axis (wheel/gamepad); it must NOT be integrated.
enum class SteeringMode { Rate, Position };
struct SteeringIntent
{
    SteeringMode mode{SteeringMode::Rate};
    float value{}; // [-1,1], positive right; zero Rate requests return to centre
};
struct DeviceFrame
{
    SteeringIntent steering;
    float throttle{}, brake{}, handbrake{};
    bool shiftUp{}, shiftDown{};
};

class DrivingDevice
{
public:
    virtual ~DrivingDevice() = default;
    virtual DeviceFrame Read() = 0;
};

// Device-independent virtual control. Rates are normalized travel per second,
// not physical self-aligning torque or a fabricated vehicle steering ratio.
// Vehicle-specific road-wheel limits and Ackermann remain in the physics core.
class SteeringControl
{
public:
    float Advance(SteeringIntent intent, float dt)
    {
        if (intent.mode == SteeringMode::Position)
        {
            // Absolute axes apply even on a zero-dt frame. Ignore non-finite
            // samples instead of snapping to centre.
            if (std::isfinite(intent.value))
                position_ = std::clamp(intent.value, -1.0f, 1.0f);
            return position_;
        }
        if (!std::isfinite(dt) || dt <= 0.0f)
            return position_;
        const float value = std::isfinite(intent.value) ? std::clamp(intent.value, -1.0f, 1.0f) : 0.0f;
        if (value == 0.0f)
            {
                const float distance = returnRate_ * dt;
                position_ += std::clamp(-position_, -distance, distance);
            }
            else
                position_ += value * turnRate_ * dt;
            position_ = std::clamp(position_, -1.0f, 1.0f);
        return position_;
    }
    void Reset() { position_ = 0.0f; }
    float Position() const { return position_; }

private:
    float position_{};
    // Centre to full lock in 0.5 s; release returns from full lock in 1/3 s.
    static constexpr float turnRate_ = 2.0f;
    static constexpr float returnRate_ = 3.0f;
};

// Both DriveSession and RaceField cap accumulated physics time at 0.05 s.
// Keep this input budget synchronized with racing/session.rs MAX_CATCHUP_SECS.
inline float SteeringFrameTime(float dt)
{
    return std::isfinite(dt) ? std::clamp(dt, 0.0f, 0.05f) : 0.0f;
}

// Pure calibration helper, shared by axis adapters and numerical tests.
inline float CalibratedSteeringAxis(float raw, float deadzone = 0.02f, bool invert = false)
{
    if (!std::isfinite(raw))
        return 0.0f;
    deadzone = std::isfinite(deadzone) ? std::clamp(deadzone, 0.0f, 0.95f) : 0.02f;
    raw = std::clamp(raw, -1.0f, 1.0f) * (invert ? -1.0f : 1.0f);
    const float magnitude = std::max(0.0f, std::fabs(raw) - deadzone) / (1.0f - deadzone);
    return std::copysign(magnitude, raw);
}

} // namespace rd3
