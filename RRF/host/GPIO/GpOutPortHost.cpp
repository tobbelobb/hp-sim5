#include <GPIO/GpOutPort.h>

bool GpOutputPort::IsUnused() const noexcept { return lastPwm == 0.0f; }
GCodeResult GpOutputPort::WriteAnalog(uint32_t, bool, float pwm, const GCodeBuffer&, const StringRef&) noexcept
{
    lastPwm = pwm;
    return GCodeResult::ok;
}
void GpOutputPort::WriteAnalog(float pwm) noexcept { lastPwm = pwm; }

constexpr ObjectModelTableEntry GpOutputPort::objectModelTable[] = {};
constexpr uint8_t GpOutputPort::objectModelTableDescriptor[] = {0};
DEFINE_GET_OBJECT_MODEL_TABLE(GpOutputPort)
