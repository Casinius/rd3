#include "drive_input.h"
#include <cassert>
#include <cmath>
#include <limits>

using namespace rd3;
static bool near(float a, float b) { return std::fabs(a - b) < 2e-5f; }
class FakeWheel final : public DrivingDevice
{
public:
    DeviceFrame Read() override { return {{SteeringMode::Position, 0.37f}}; }
};
int main()
{
    SteeringControl control;
    assert(near(control.Advance({SteeringMode::Rate, 1}, 0.1f), 0.2f));
    assert(near(control.Advance({SteeringMode::Rate, 1}, 0.4f), 1.0f));
    assert(near(control.Advance({SteeringMode::Rate, -1}, 0.25f), 0.5f));
    assert(near(control.Advance({SteeringMode::Rate, -1}, 1.0f), -1.0f));
    assert(near(control.Advance({SteeringMode::Rate, 0}, 0.1f), -0.7f));
    assert(near(control.Advance({SteeringMode::Rate, 0}, 1), 0));
    for (int fps : {30, 60, 120, 240}) {
        control.Reset();
        for (int i = 0; i < fps; ++i)
            control.Advance({SteeringMode::Rate, 1}, 0.25f / fps);
        assert(near(control.Position(), 0.5f));
        for (int i = 0; i < fps; ++i)
            control.Advance({SteeringMode::Rate, 0}, 0.1f / fps);
        assert(near(control.Position(), 0.2f));
    }
    control.Reset();
    for (int i = 0; i < 40; ++i)
        control.Advance({SteeringMode::Rate, 0.25f}, 0.05f);
    assert(near(control.Position(), 1.0f)); // rate amplitude is not a target
    for (int i = 0; i < 40; ++i)
        control.Advance({SteeringMode::Rate, -0.25f}, 0.05f);
    assert(near(control.Position(), 0.0f));
    assert(near(SteeringFrameTime(0.2f), 0.05f));
    assert(near(SteeringFrameTime(1.0f / 60), 1.0f / 60));
    assert(SteeringFrameTime(-1) == 0);
    assert(SteeringFrameTime(std::numeric_limits<float>::quiet_NaN()) == 0);
    FakeWheel wheel;
    control.Reset();
    assert(near(control.Advance(wheel.Read().steering, 0.01f), 0.37f));
    assert(near(control.Advance(wheel.Read().steering, 0.5f), 0.37f));
    assert(near(control.Advance({SteeringMode::Position, -2}, 0.01f), -1));
    assert(near(control.Advance({SteeringMode::Position, 1}, 0), -1));
    assert(near(control.Advance({SteeringMode::Rate, 1}, -1), -1));
    // Position applies even with zero/NaN dt, and keeps the last value on a
    // non-finite sample instead of snapping to centre.
    const float nan = std::numeric_limits<float>::quiet_NaN();
    assert(near(control.Advance({SteeringMode::Position, 1}, 0), 1));
    assert(near(control.Advance({SteeringMode::Position, 1}, nan), 1));
    assert(near(control.Advance({SteeringMode::Position, nan}, 0.01f), 1));
    control.Reset();
    assert(control.Position() == 0);
    assert(CalibratedSteeringAxis(0.01f) == 0);
    assert(near(CalibratedSteeringAxis(1), 1));
    assert(near(CalibratedSteeringAxis(-1), -1));
    assert(near(CalibratedSteeringAxis(0.51f), 0.5f));
    assert(near(CalibratedSteeringAxis(0.51f, 0.02f, true), -0.5f));
    assert(CalibratedSteeringAxis(nan) == 0);
}
