#pragma once

#include "CoreIO.h"

namespace Cache
{
inline void Init() noexcept {}
inline void Enable() noexcept {}
inline bool Disable() noexcept { return false; }
inline void Flush(const volatile void*, size_t) noexcept {}
inline void Invalidate(const volatile void*, size_t) noexcept {}
}  // namespace Cache
