#pragma once

#ifdef RRF_HOST_BUILD

#include <Endstops/EndstopDefs.h>
#include <Endstops/ZProbe.h>
#include <General/Bitmap.h>
#include <RTOSIface/RTOSIface.h>
#include <RepRapFirmware.h>

class EndstopsManager
{
public:
    EndstopsManager() noexcept : defaultProbe(0) { defaultProbe.SetDefaults(); }

    void Init() noexcept {}
    void ClearEndstops() noexcept {}
    void EnableAxisEndstops(AxesBitmap, const float*, bool, bool&) noexcept {}
    bool EnableZProbe(size_t, bool = false) noexcept { return false; }
    void EnableExtruderEndstops(ExtrudersBitmap, const float*, bool&) noexcept {}

    EndstopHitDetails CheckEndstops() noexcept { return EndstopHitDetails{}; }
    bool AnyEndstopsActive() const noexcept { return false; }
    void DisableRemoteStallEndstops() noexcept {}
    bool HomingZWithProbe() const noexcept { return false; }

    void GetM119report(const StringRef& reply) noexcept { reply.copy("No Endstops or zprobes on Host"); }
    GCodeResult HandleM558(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }
    GCodeResult HandleG31(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }
    GCodeResult HandleM574(GCodeBuffer&, const StringRef&, OutputBuffer* _ecv_null&) { return GCodeResult::warningNotSupported; }
    GCodeResult ProgramZProbe(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }

    bool Stopped(size_t) const noexcept { return true; }
    EndStopPosition GetEndStopPosition(size_t) const noexcept { return EndStopPosition::noEndStop; }

    void SetZProbeDefaults() noexcept { defaultProbe.SetDefaults(); }
    ReadLockedPointer<ZProbe> GetZProbe(size_t index) const noexcept
    {
        return {nullptr, (index == 0) ? &defaultProbe : nullptr};
    }
    ReadLockedPointer<ZProbe> GetZProbeOrDefault(size_t) const noexcept { return {nullptr, &defaultProbe}; }

#if SUPPORT_CAN_EXPANSION
    void HandleRemoteAnalogZProbeValueChange(CanAddress, uint8_t, uint8_t, uint16_t, uint32_t) noexcept {}
#endif

private:
    mutable DummyZProbe defaultProbe;
};

#endif
