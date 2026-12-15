#include <HostTiming.h>
#include <RepRapFirmware.h>

#include <array>
#include <atomic>
#include <cstdlib>
#include <iostream>

namespace HostTiming
{
namespace
{
std::atomic<uint64_t> g_virtualClockTicks{0};
thread_local ClockStatKind g_currentClockStat = ClockStatKind::Other;

struct ClockStats
{
    std::atomic<uint64_t> calls{0};
    std::atomic<uint64_t> ticks{0};
};

constexpr size_t kClockStatCount = static_cast<size_t>(ClockStatKind::Count);
constexpr const char* kClockStatNames[kClockStatCount] = {"simulation", "wait_loop", "delay", "other"};
std::array<ClockStats, kClockStatCount> g_clockStats{};

constexpr uint64_t StepClocksPerMillisecond = StepClockRate / 1'000ULL;
}  // namespace

ClockTagScope::ClockTagScope(ClockStatKind kind) noexcept : previous(g_currentClockStat)
{
    g_currentClockStat = kind;
}

ClockTagScope::~ClockTagScope() { g_currentClockStat = previous; }

uint64_t StepClocks64() noexcept { return g_virtualClockTicks.load(std::memory_order_relaxed); }
uint64_t Millis64() noexcept { return StepClocks64() / StepClocksPerMillisecond; }
uint32_t Millis() noexcept { return static_cast<uint32_t>(Millis64()); }

void Reset(uint64_t stepClocks) noexcept
{
    g_virtualClockTicks.store(stepClocks, std::memory_order_relaxed);
    for (auto& s : g_clockStats)
    {
        s.calls.store(0, std::memory_order_relaxed);
        s.ticks.store(0, std::memory_order_relaxed);
    }
}

void AdvanceStepClocks(uint64_t value) noexcept
{
    if (value == 0) return;
    g_virtualClockTicks.fetch_add(value, std::memory_order_relaxed);
    const size_t idx = static_cast<size_t>(g_currentClockStat);
    if (idx < g_clockStats.size())
    {
        g_clockStats[idx].calls.fetch_add(1, std::memory_order_relaxed);
        g_clockStats[idx].ticks.fetch_add(value, std::memory_order_relaxed);
    }
}

void DelayMilliseconds(uint32_t) noexcept {}
void ReportSimulationClocks(uint64_t) noexcept {}
void RegisterPlatform(Platform&) noexcept { Reset(); }
void UnregisterPlatform() noexcept {}

void DumpClockStats() noexcept
{
    const char* env = std::getenv("HP_CLOCK_STATS");
    if (env == nullptr || env[0] == '\0' || env[0] == '0') return;

    std::cout << "Clock advance stats:\n";
    for (size_t i = 0; i < kClockStatCount; ++i)
    {
        const auto calls = g_clockStats[i].calls.load(std::memory_order_relaxed);
        if (calls == 0) continue;
        std::cout << "  " << kClockStatNames[i] << ": calls=" << calls
                  << " ticks=" << g_clockStats[i].ticks.load(std::memory_order_relaxed) << '\n';
    }
}
}  // namespace HostTiming
