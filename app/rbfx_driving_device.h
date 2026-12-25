#pragma once

#include "drive_input.h"
#include <Urho3D/Input/Input.h>
#include <cerrno>
#include <cstdlib>
#include <limits>

namespace rd3 {

// rbfx/keyboard knowledge ends here. Neither SteeringControl nor Rust sees keys.
class KeyboardDrivingDevice final : public DrivingDevice
{
public:
    explicit KeyboardDrivingDevice(Urho3D::Input& input) : input_(input) {}
    DeviceFrame Read() override
    {
        using namespace Urho3D;
        DeviceFrame out;
        if (!input_.HasFocus())
            return out;
        out.steering = {SteeringMode::Rate,
            float(input_.GetKeyDown(KEY_D)) - float(input_.GetKeyDown(KEY_A))};
        out.throttle = input_.GetKeyDown(KEY_W) ? 1.0f : 0.0f;
        out.brake = input_.GetKeyDown(KEY_S) ? 1.0f : 0.0f;
        out.handbrake = input_.GetKeyDown(KEY_SPACE) ? 1.0f : 0.0f;
        out.shiftUp = input_.GetKeyPress(KEY_E);
        out.shiftDown = input_.GetKeyPress(KEY_Q);
        return out;
    }
private:
    Urho3D::Input& input_;
};

// Explicit opt-in: never silently take steering from a random connected controller.
// Other controls remain keyboard-backed until pedal/button bindings are configured.
// RD3_STEERING_JOYSTICK=<index> RD3_STEERING_AXIS=<index, default 0>
// RD3_STEERING_INVERT=1. The axis must already be centred and span [-1,1].
class AxisDrivingDevice final : public DrivingDevice
{
public:
    AxisDrivingDevice(Urho3D::Input& input, unsigned joystick, unsigned axis, bool invert)
        : input_(input), keyboard_(input), axis_(axis), invert_(invert)
    {
        // Resolve once: enumeration indices shift when another device disconnects.
        // A disconnected controller stays neutral until this adapter is recreated.
        if (const auto* device = input_.GetJoystickByIndex(joystick))
            joystickId_ = device->joystickID_;
    }
    DeviceFrame Read() override
    {
        DeviceFrame out = keyboard_.Read();
        out.steering = {SteeringMode::Position, 0.0f};
        if (input_.HasFocus())
            if (const auto* joystick = input_.GetJoystick(joystickId_))
                if (axis_ < joystick->GetNumAxes())
                    out.steering.value = CalibratedSteeringAxis(joystick->GetAxisPosition(axis_), 0.02f, invert_);
        return out;
    }
private:
    Urho3D::Input& input_;
    KeyboardDrivingDevice keyboard_;
    SDL_JoystickID joystickId_{-1};
    unsigned axis_;
    bool invert_;
};

inline bool EnvironmentIndex(const char* key, unsigned& index)
{
    const char* value = std::getenv(key);
    if (!value || *value < '0' || *value > '9')
        return false;
    char* end{};
    errno = 0;
    const unsigned long parsed = std::strtoul(value, &end, 10);
    if (errno == ERANGE || *end || parsed > std::numeric_limits<unsigned>::max())
        return false;
    index = static_cast<unsigned>(parsed);
    return true;
}

} // namespace rd3
