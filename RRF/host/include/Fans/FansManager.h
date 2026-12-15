#pragma once

#ifdef RRF_HOST_BUILD

#include <GCodeResult.h>
#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <General/StringRef.h>
#include <RTOSIface/RTOSIface.h>
#include <RepRapFirmware.h>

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

    GCodeResult ConfigureFanPort(GCodeBuffer&, const StringRef&) THROWS(GCodeException)
    {
        return GCodeResult::ok;
    }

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
        return gb.SeenAny("STBLXHC");
    }

    GCodeResult SetFanValue(size_t, float, const StringRef&) noexcept { return GCodeResult::ok; }
    float SetFanValue(size_t, float speed) noexcept { return speed; }
    float SetFansValue(FansBitmap, float speed) noexcept { return speed; }

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
    bool WriteFanSettings(FileStore*) const noexcept { return false; }
#endif

    size_t GetNumFansToReport() const noexcept { return 0; }
    ReadLockedPointer<Fan> FindFan(size_t) const noexcept { return {nullptr, nullptr}; }

    static inline ReadWriteLock fansLock{};
};

#endif
