#pragma once

#include "CoreIO.h"

enum class InterruptMode : uint8_t
{
    none = 0,
    low,
    high,
    change,
    falling,
    rising,
    debounce = 0x80
};

inline bool AttachPinInterrupt(Pin, StandardCallbackFunction, InterruptMode,
                               CallbackParameter, bool = true) noexcept { return false; }
inline void DetachPinInterrupt(Pin) noexcept {}

class BasePriorityBooster
{
public:
    explicit BasePriorityBooster(int) noexcept {}
};
