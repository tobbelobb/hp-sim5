#pragma once

#ifdef RRF_HOST_BUILD

#include <GCodeResult.h>
#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <General/StringRef.h>
#include <RTOSIface/RTOSIface.h>
#include <RepRapFirmware.h>

#include <array>

class Fan;
class FileStore;

// Minimal host stub for FansManager (the simulator does not model cooling fans).
class FansManager
{
public:
    FansManager() noexcept = default;
    FansManager(const FansManager&) = delete;

    void Init() noexcept {}
    void Exit() noexcept {}

    GCodeResult ConfigureFanPort(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::warningNotSupported; }

    bool ConfigureFan(unsigned int, size_t fanNum, GCodeBuffer& gb,
                      const StringRef& reply, bool& error) THROWS(GCodeException)
    {
        error = false;
        if (fanNum >= MaxFans)
        {
            reply.printf("Fan number %u out of range", static_cast<unsigned>(fanNum));
            error = true;
            return true;
        }
        if (gb.SeenAny("TBLXHC"))
        {
            reply.copy("Fan hardware settings are not supported");
            return true;
        }
        if (!gb.Seen('S'))
        {
            reply.printf("Fan %u speed: %.1f%%", static_cast<unsigned>(fanNum), (double)speeds[fanNum] * 100.0);
            return true;
        }
        return false;  // Let GCodes update the selected tool's virtual fan speed.
    }

    GCodeResult SetFanValue(size_t fan, float speed, const StringRef&) noexcept
    {
        SetFanValue(fan, speed);
        return GCodeResult::ok;
    }
    float SetFanValue(size_t fan, float speed) noexcept
    {
        if (fan < speeds.size()) speeds[fan] = speed;
        return speed;
    }
    float SetFansValue(FansBitmap fans, float speed) noexcept
    {
        fans.Iterate([this, speed](unsigned int fan, unsigned int) noexcept { SetFanValue(fan, speed); });
        return speed;
    }

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
    bool WriteFanSettings(FileStore*) const noexcept { return true; }
#endif

    size_t GetNumFansToReport() const noexcept { return 0; }
    ReadLockedPointer<Fan> FindFan(size_t) const noexcept { return {nullptr, nullptr}; }

    static inline ReadWriteLock fansLock{};

private:
    std::array<float, MaxFans> speeds{};
};

#endif
