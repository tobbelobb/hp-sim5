#pragma once

#ifdef RRF_HOST_BUILD

#include <General/NamedEnum.h>
#include <ObjectModel/ObjectModel.h>
#include <RepRapFirmware.h>

NamedEnum(SpindleState, uint8_t, unconfigured, stopped, forward, reverse);

class Spindle INHERIT_OBJECT_MODEL
{
public:
    SpindleState GetState() const noexcept { return SpindleState::unconfigured; }
    void SetState(SpindleState) noexcept {}
    void SetConfiguredRpm(uint32_t, bool) noexcept {}
    bool IsValidRpm(uint32_t) const noexcept { return true; }
    uint32_t GetRpm() const noexcept { return 100; }

protected:
    DECLARE_OBJECT_MODEL
};

#endif
