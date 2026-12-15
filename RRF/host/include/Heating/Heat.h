#pragma once

#include <General/NamedEnum.h>
#include <General/String.h>
#include <Heating/HeaterCollection.h>
#include <ObjectModel/ObjectModel.h>
#include <RTOSIface/RTOSIface.h>
#include <RepRapFirmware.h>

#include <array>

class FileStore;
class GCodeBuffer;
class Tool;

#ifndef RRF_HOST_HEATER_STATUS_DEFINED
#define RRF_HOST_HEATER_STATUS_DEFINED
NamedEnum(HeaterStatus, uint8_t, off, standby, active, fault, tuning, offline);
#endif

// The host tracks setpoints and assumes an enabled heater reaches its target immediately.
class Heat : public ObjectModel
{
public:
    Heat() noexcept = default;
    Heat(const Heat&) = delete;

    void Init() noexcept {}
    void Exit() noexcept { SwitchOffAll(true); }
    void ResetHeaterModels() noexcept;

    bool ColdExtrude() const noexcept { return coldExtrude; }
    void AllowColdExtrude(bool b) noexcept { coldExtrude = b; }
    float GetExtrusionMinTemp() const noexcept { return extrusionMinTemp; }
    float GetRetractionMinTemp() const noexcept { return retractionMinTemp; }
    void SetExtrusionMinTemp(float t) noexcept { extrusionMinTemp = t; }
    void SetRetractionMinTemp(float t) noexcept { retractionMinTemp = t; }

    int GetBedHeater(size_t i) const noexcept { return GetBedHeaterAt(i, 0); }
    void SetBedHeaters(size_t i, const int32_t h[], size_t n) noexcept;
    void ClearBedHeaters(size_t i) noexcept;
    size_t GetBedHeaterCount(size_t i) const noexcept { return i < MaxBedHeaters ? bedHeaters.GetHeaterCount(i) : 0; }
    int GetBedHeaterAt(size_t i, size_t pos) const noexcept { return i < MaxBedHeaters ? bedHeaters.GetHeaterAt(i, pos) : -1; }

    int GetChamberHeater(size_t i) const noexcept { return GetChamberHeaterAt(i, 0); }
    void SetChamberHeaters(size_t i, const int32_t h[], size_t n) noexcept;
    void ClearChamberHeaters(size_t i) noexcept;
    size_t GetChamberHeaterCount(size_t i) const noexcept { return i < MaxChamberHeaters ? chamberHeaters.GetHeaterCount(i) : 0; }
    int GetChamberHeaterAt(size_t i, size_t pos) const noexcept { return i < MaxChamberHeaters ? chamberHeaters.GetHeaterAt(i, pos) : -1; }

    HeaterFunction GetHeaterFunction(int heater) const noexcept;
    void SetAsToolHeater(int8_t) const noexcept {}

    bool SlowHeatersAtSetTemperatures(float tolerance, bool waitOnFault) const noexcept;
    bool HeaterAtSetTemperature(int h, bool waitWhenCooling, float tolerance, bool) const noexcept;
    void SwitchOffAll(bool includingBedAndChamber) noexcept;
    void SwitchOffAllLocalFromISR() noexcept { SwitchOffAll(true); }
    void SuspendHeaters(bool) noexcept {}
    GCodeResult ResetFault(int, const StringRef&) noexcept { return GCodeResult::ok; }

    GCodeResult SetOrReportHeaterModel(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::warningNotSupported; }
    GCodeResult TuneHeater(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::warningNotSupported; }
    bool IsTuningHeater() const noexcept { return false; }
    GCodeResult ConfigureSensor(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::warningNotSupported; }
    GCodeResult HandleM143(GCodeBuffer&, const StringRef&) THROWS(GCodeException);
    GCodeResult ConfigureHeater(GCodeBuffer&, const StringRef&) THROWS(GCodeException);
    GCodeResult ConfigureHeaterMonitoring(size_t, GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::warningNotSupported; }

    float GetHighestTemperatureLimit() const noexcept;
    float GetHighestTemperatureLimit(int h) const noexcept;
    float GetLowestTemperatureLimit(int h) const noexcept;
    void Diagnostics(const StringRef& reply) noexcept { reply.cat("Heat: host setpoint model\n"); }
    const Tool* _ecv_null GetLastStandbyTool(int h) const noexcept { return Valid(h) ? heaters[h].lastStandbyTool : nullptr; }

    float GetActiveTemperature(int h) const noexcept { return Configured(h) ? heaters[h].active : ABS_ZERO; }
    float GetStandbyTemperature(int h) const noexcept { return Configured(h) ? heaters[h].standby : ABS_ZERO; }
    float GetTargetTemperature(int h) const noexcept;
    float GetHeaterTemperature(int h) const noexcept;

    void SetActiveTemperature(int h, float t) THROWS(GCodeException) { SetTemperature(h, t, true); }
    void SetStandbyTemperature(int h, float t) THROWS(GCodeException) { SetTemperature(h, t, false); }
    void SetTemperature(int h, float t, bool active) THROWS(GCodeException);

    GCodeResult SetActiveOrStandby(int h, const Tool* _ecv_null, bool active, const StringRef&) noexcept;
    void SwitchOff(int h) noexcept;
    void SetFanFeedForwardPwm(unsigned int, float) const noexcept {}
    void SetExtrusionFeedForward(unsigned int, float, float, bool = false) const noexcept {}

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
    bool WriteModelParameters(FileStore*) const noexcept { return true; }
    bool WriteBedAndChamberTempSettings(FileStore*) const noexcept { return true; }
#endif

    static TaskHandle GetHeatTask() noexcept { return nullptr; }
    static inline ReadWriteLock sensorsLock{};
    static inline ReadWriteLock heatersLock{};

protected:
    const ObjectModelClassDescriptor* _ecv_null GetObjectModelClassDescriptor() const noexcept override { return nullptr; }
    const ObjectModelArrayTableEntry* _ecv_null GetObjectModelArrayEntry(unsigned int) const noexcept override { return nullptr; }

private:
    struct Limit
    {
        float temperature = 0.0f;
        int trigger = -1;  // M143 C: disabled (-1), high (0), low (1)
        unsigned action = 0;
        int sensor = -1;
    };

    struct HeaterState
    {
        String<StringLength50> pin;
        int sensor = -1;
        float active = 0.0f;
        float standby = 0.0f;
        HeaterStatus mode = HeaterStatus::off;
        const Tool* _ecv_null lastStandbyTool = nullptr;
        std::array<Limit, MaxMonitorsPerHeater> limits{};
        bool customLimits = false;
    };

    static bool Valid(int h) noexcept { return h >= 0 && static_cast<size_t>(h) < MaxHeaters; }
    bool Configured(int h) const noexcept { return Valid(h) && heaters[h].sensor >= 0; }

    template<class Slots>
    void ClearSlot(Slots& slots, size_t i) noexcept
    {
        for (size_t j = 0; j < slots.GetHeaterCount(i); ++j)
        {
            SwitchOff(slots.GetHeaterAt(i, j));
        }
        slots.ClearHeaters(i);
    }

    std::array<HeaterState, MaxHeaters> heaters{};
    HeaterCollection<MaxBedHeaters, MaxHeatersPerBed> bedHeaters;
    HeaterCollection<MaxChamberHeaters, MaxHeatersPerChamber> chamberHeaters;
    float extrusionMinTemp = DefaultMinExtrusionTemperature;
    float retractionMinTemp = DefaultMinRetractionTemperature;
    bool coldExtrude = false;
};
