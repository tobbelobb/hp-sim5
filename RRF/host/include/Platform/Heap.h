#pragma once

#include <Platform/Heap.h.orig>

namespace Heap
{
inline void CheckSlotGood(IndexSlot*) noexcept
{
}
inline void GarbageCollect() noexcept
{
}
inline bool CheckIntegrity(const StringRef&) noexcept
{
    return true;
}
inline void Diagnostics(const StringRef&, Platform&) noexcept
{
}
}  // namespace Heap
