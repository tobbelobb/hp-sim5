#include <HostIdle.h>

#include <chrono>
#include <condition_variable>
#include <mutex>

namespace HostIdle
{
namespace
{
std::atomic<bool> serverMode{false};
std::atomic<bool> serverIdle{false};
std::atomic<bool> networkIdle{false};
std::atomic<uint64_t> activitySeq{0};
std::mutex idleMutex;
std::condition_variable idleCv;
}  // namespace

void SetServerMode(bool enabled) noexcept
{
    {
        std::lock_guard<std::mutex> lock(idleMutex);
        serverMode.store(enabled, std::memory_order_release);
        if (!enabled)
        {
            serverIdle.store(false, std::memory_order_release);
        }
    }
    idleCv.notify_all();
}

bool IsServerMode() noexcept
{
    return serverMode.load(std::memory_order_acquire);
}

void SetServerIdle(bool idle) noexcept
{
    const bool mode = serverMode.load(std::memory_order_acquire);
    serverIdle.store(mode && idle, std::memory_order_release);
}

bool IsServerIdle() noexcept
{
    return serverMode.load(std::memory_order_acquire) &&
           serverIdle.load(std::memory_order_acquire);
}

void PublishNetworkIdle(bool idle) noexcept
{
    if (idle != IsNetworkIdle())
    {
        networkIdle.store(idle, std::memory_order_release);
        if (!idle)
        {
            NotifyActivity();
        }
    }
}

bool IsNetworkIdle() noexcept
{
    return networkIdle.load(std::memory_order_acquire);
}

uint64_t GetActivitySeq() noexcept
{
    return activitySeq.load(std::memory_order_acquire);
}

void NotifyActivity() noexcept
{
    {
        std::lock_guard<std::mutex> lock(idleMutex);
        serverIdle.store(false, std::memory_order_release);
        activitySeq.fetch_add(1, std::memory_order_acq_rel);
    }
    idleCv.notify_all();
}

void WaitWhileIdle(uint64_t observedSeq, int timeoutMs) noexcept
{
    std::unique_lock<std::mutex> lock(idleMutex);
    if (!serverMode.load(std::memory_order_acquire) ||
        !IsNetworkIdle() ||
        activitySeq.load(std::memory_order_acquire) != observedSeq)
    {
        serverIdle.store(false, std::memory_order_release);
        return;
    }
    serverIdle.store(true, std::memory_order_release);
    idleCv.wait_for(lock, std::chrono::milliseconds(timeoutMs), [observedSeq]() noexcept {
        return !serverMode.load(std::memory_order_acquire) ||
               activitySeq.load(std::memory_order_acquire) != observedSeq;
    });
}
}  // namespace HostIdle

