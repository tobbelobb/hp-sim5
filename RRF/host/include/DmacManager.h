#pragma once

#include "CoreIO.h"
#include "CoreTypes.h"

enum class DmaCallbackReason : uint8_t { none = 0, complete = 1 };
using DmaCallbackFunction = void (*)(CallbackParameter, DmaCallbackReason) noexcept;

namespace DmacManager
{
inline void SetInterruptCallback(DmaChannel, DmaCallbackFunction, CallbackParameter) noexcept {}
}  // namespace DmacManager
