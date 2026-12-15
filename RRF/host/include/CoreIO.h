#pragma once

#include "Core.h"

#include <chrono>
#include <cstdint>

constexpr unsigned int NumTotalPins = (4 * 32) + 6;

enum class GpioPinFunction : uint8_t { A = 0, B, C, D, E, F, G, H, I, J, K, L, M, N };

inline void SetPinFunction(Pin, GpioPinFunction) noexcept {}
inline void SetPinMode(Pin, PinMode, bool = false) noexcept {}
inline void digitalWrite(Pin, bool) noexcept {}
inline bool digitalRead(Pin) noexcept { return false; }
inline AnalogChannelNumber PinToAdcChannel(Pin) noexcept { return 0; }

class MillisTimer
{
public:
    void Start(uint32_t delayMs = 0) noexcept
    {
        startTime = Clock::now();
        expiryTime = startTime + std::chrono::milliseconds(delayMs);
        running = true;
    }
    bool IsRunning() const noexcept { return running; }
    bool HasExpired() const noexcept { return running && Clock::now() >= expiryTime; }
    void Stop() noexcept { running = false; }
    void Cancel() noexcept { running = false; }

    bool CheckNoStop(uint32_t timeoutMs) const noexcept
    {
        return running && (Clock::now() - startTime) >= std::chrono::milliseconds(timeoutMs);
    }
    bool CheckAndStop(uint32_t timeoutMs) noexcept
    {
        if (!CheckNoStop(timeoutMs)) return false;
        running = false;
        return true;
    }

private:
    using Clock = std::chrono::steady_clock;
    Clock::time_point startTime{};
    Clock::time_point expiryTime{};
    bool running{false};
};

class AtomicCriticalSectionLocker
{
public:
    AtomicCriticalSectionLocker() noexcept : flags(IrqSave()) {}
    ~AtomicCriticalSectionLocker() { IrqRestore(flags); }
    void Cancel() noexcept { IrqRestore(flags); }

private:
    coreIrqflags_t flags;
};

inline void memcpyi32(int32_t* _ecv_array dst, const int32_t* _ecv_array src, size_t n) noexcept
{
    memcpyu32(reinterpret_cast<uint32_t* _ecv_array>(dst),
              reinterpret_cast<const uint32_t* _ecv_array>(src), n);
}
inline void memcpyf(float* _ecv_array dst, const float* _ecv_array src, size_t n) noexcept
{
    memcpyu32(reinterpret_cast<uint32_t* _ecv_array>(dst),
              reinterpret_cast<const uint32_t* _ecv_array>(src), n);
}

union CallbackParameter
{
    void* vp;
    uint32_t u32;
    int32_t i32;

    explicit CallbackParameter(void* pp) noexcept : vp(pp) {}
    explicit CallbackParameter(uint32_t pp) noexcept : u32(pp) {}
    explicit CallbackParameter(int32_t pp) noexcept : i32(pp) {}
    CallbackParameter() noexcept : u32(0) {}
};

using StandardCallbackFunction = void (*)(CallbackParameter) noexcept;

inline void WatchdogInit() noexcept {}
inline void WatchdogReset() noexcept {}
inline void WatchdogResetSecondary() noexcept {}
