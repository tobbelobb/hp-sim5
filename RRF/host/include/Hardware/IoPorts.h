#pragma once

#ifdef RRF_HOST_BUILD

#include <General/String.h>
#include <General/StringRef.h>
#include <Interrupts.h>
#include <PinDescription.h>
#include <RepRapFirmware.h>

class GCodeBuffer;

// Minimal host placeholder for IoPort / PwmPort (no physical GPIO on host).
class IoPort
{
public:
    IoPort() noexcept = default;
    ~IoPort() { Release(); }

    void Release() noexcept
    {
        logicalPin = NoLogicalPin;
        totalInvert = false;
        state = false;
        analogValue = 0.0f;
        assignedName.Clear();
    }

    bool AssignPort(GCodeBuffer&, const StringRef&, PinUsedBy, PinAccess) noexcept
    {
        return Allocate(nullptr);
    }
    bool AssignPort(const char* _ecv_array pinName, const StringRef&, PinUsedBy, PinAccess) noexcept
    {
        return Allocate(pinName);
    }

    void AppendPinName(const StringRef& str) const noexcept
    {
        (void)str.cat(assignedName.IsEmpty() ? "none" : assignedName.c_str());
    }

    bool IsValid() const noexcept { return logicalPin != NoLogicalPin; }
    bool ReadDigital() const noexcept { return totalInvert ? !state : state; }
    void WriteDigital(bool high) const noexcept { state = high; }

    static void Init() noexcept {}
    static void AppendPinNames(const StringRef& str, size_t numPorts, const IoPort* const ports[]) noexcept
    {
        for (size_t i = 0; i < numPorts; ++i)
        {
            if (i != 0) (void)str.cat("+");
            if (ports[i] != nullptr) ports[i]->AppendPinName(str);
            else (void)str.cat("none");
        }
    }

#if SUPPORT_CAN_EXPANSION
    static CanAddress RemoveBoardAddress(const StringRef&) noexcept { return 0; }
#else
    static bool RemoveBoardAddress(const StringRef&) noexcept { return true; }
#endif

    static void SetPinMode(Pin, PinMode, bool = false) noexcept {}
    static void WriteDigital(Pin, bool) noexcept {}
    static void WriteAnalog(Pin, float, uint16_t) noexcept {}

protected:
    bool Allocate(const char* _ecv_array pinName) noexcept
    {
        assignedName.copy((pinName != nullptr && pinName[0] != 0) ? pinName : "virtual");
        static Pin nextLogical = 0;
        logicalPin = nextLogical++;
        return true;
    }

    mutable bool state{false};
    mutable float analogValue{0.0f};
    Pin logicalPin{NoLogicalPin};
    bool totalInvert{false};
    String<32> assignedName;
};

class PwmPort : public IoPort
{
public:
    void SetFrequency(PwmFrequency freq) noexcept { frequency = freq; }
    PwmFrequency GetFrequency() const noexcept { return frequency; }
    void WriteAnalog(float pwm) const noexcept { analogValue = pwm; WriteDigital(pwm > 0.5f); }

private:
    mutable PwmFrequency frequency{0};
};

#endif
