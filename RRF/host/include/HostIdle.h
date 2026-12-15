#pragma once

#include <atomic>
#include <cstdint>

namespace HostIdle
{
void SetServerMode(bool enabled) noexcept;
bool IsServerMode() noexcept;
void SetServerIdle(bool idle) noexcept;
bool IsServerIdle() noexcept;
void PublishNetworkIdle(bool idle) noexcept;
bool IsNetworkIdle() noexcept;
uint64_t GetActivitySeq() noexcept;
void NotifyActivity() noexcept;
void WaitWhileIdle(uint64_t observedSeq, int timeoutMs) noexcept;
}


