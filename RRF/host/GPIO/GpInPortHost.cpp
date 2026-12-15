#include <GPIO/GpInPort.h>

bool GpInputPort::GetState() const noexcept { return currentState; }

constexpr ObjectModelTableEntry GpInputPort::objectModelTable[] = {};
constexpr uint8_t GpInputPort::objectModelTableDescriptor[] = {0};
DEFINE_GET_OBJECT_MODEL_TABLE(GpInputPort)
