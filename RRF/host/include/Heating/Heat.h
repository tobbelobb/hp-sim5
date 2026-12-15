#pragma once

#include <General/NamedEnum.h>
#include <General/StringRef.h>
#include <RTOSIface/RTOSIface.h>
#include <RepRapFirmware.h>
#include <TemperatureError.h>

#include <array>

class FileStore;
class GCodeBuffer;
class Heater;
class TemperatureSensor;
class Tool;

#ifndef RRF_HOST_HEATER_STATUS_DEFINED
#define RRF_HOST_HEATER_STATUS_DEFINED
NamedEnum(HeaterStatus, uint8_t, off, standby, active, fault, tuning, offline);
#endif

// Minimal host stub for Heat: accepts heater/sensor G-codes and reports heaters at target.
class Heat : public ObjectModel
{
public:
    Heat() noexcept { bedHeaters.fill(-1); chamberHeaters.fill(-1); }
    Heat(const Heat&) = delete;

    void Init() noexcept {}
    void Exit() noexcept { SwitchOffAll(true); }
    void ResetHeaterModels() noexcept {}

    bool ColdExtrude() const noexcept { return coldExtrude; }
    void AllowColdExtrude(bool b) noexcept { coldExtrude = b; }
    float GetExtrusionMinTemp() const noexcept { return extrusionMinTemp; }
    float GetRetractionMinTemp() const noexcept { return retractionMinTemp; }
    void SetExtrusionMinTemp(float t) noexcept { extrusionMinTemp = t; }
    void SetRetractionMinTemp(float t) noexcept { retractionMinTemp = t; }

    int GetBedHeater(size_t i) const noexcept { return i < bedHeaters.size() ? bedHeaters[i] : -1; }
    void SetBedHeaters(size_t i, const int32_t h[], size_t n) noexcept
    {
        if (i < bedHeaters.size()) bedHeaters[i] = (n > 0 && Valid(h[0])) ? static_cast<int8_t>(h[0]) : -1;
    }
    void ClearBedHeaters(size_t i) noexcept { if (i < bedHeaters.size()) bedHeaters[i] = -1; }
    size_t GetBedHeaterCount(size_t i) const noexcept { return GetBedHeater(i) >= 0 ? 1 : 0; }
    int GetBedHeaterAt(size_t i, size_t pos) const noexcept { return pos == 0 ? GetBedHeater(i) : -1; }

    int GetChamberHeater(size_t i) const noexcept { return i < chamberHeaters.size() ? chamberHeaters[i] : -1; }
    void SetChamberHeaters(size_t i, const int32_t h[], size_t n) noexcept
    {
        if (i < chamberHeaters.size()) chamberHeaters[i] = (n > 0 && Valid(h[0])) ? static_cast<int8_t>(h[0]) : -1;
    }
    void ClearChamberHeaters(size_t i) noexcept { if (i < chamberHeaters.size()) chamberHeaters[i] = -1; }
    size_t GetChamberHeaterCount(size_t i) const noexcept { return GetChamberHeater(i) >= 0 ? 1 : 0; }
    int GetChamberHeaterAt(size_t i, size_t pos) const noexcept { return pos == 0 ? GetChamberHeater(i) : -1; }

    HeaterFunction GetHeaterFunction(int heater) const noexcept
    {
        for (int8_t h : bedHeaters) { if (h == heater) return HeaterFunction::bed; }
        for (int8_t h : chamberHeaters) { if (h == heater) return HeaterFunction::chamber; }
        return HeaterFunction::tool;
    }
    void SetAsToolHeater(int8_t) const noexcept {}

    bool SlowHeatersAtSetTemperatures(float, bool) const noexcept { return true; }
    bool HeaterAtSetTemperature(int, bool, float, bool) const noexcept { return true; }
    void SwitchOffAll(bool) noexcept { activeTemps.fill(0.0f); standbyTemps.fill(0.0f); currentTemps.fill(AmbientTemp); }
    void SwitchOffAllLocalFromISR() noexcept { SwitchOffAll(true); }
    void SuspendHeaters(bool) noexcept {}
    GCodeResult ResetFault(int, const StringRef&) noexcept { return GCodeResult::ok; }

    GCodeResult SetOrReportHeaterModel(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::ok; }
    GCodeResult TuneHeater(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::ok; }
    bool IsTuningHeater() const noexcept { return false; }
    GCodeResult ConfigureSensor(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::ok; }
    GCodeResult HandleM143(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::ok; }
    GCodeResult ConfigureHeater(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::ok; }
    GCodeResult ConfigureHeaterMonitoring(size_t, GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::ok; }

    float GetHighestTemperatureLimit() const noexcept { return 500.0f; }
    float GetHighestTemperatureLimit(int) const noexcept { return 500.0f; }
    float GetLowestTemperatureLimit(int) const noexcept { return NEARLY_ABS_ZERO; }
    void Diagnostics(const StringRef& reply) noexcept { reply.cat("Heat: host stub\n"); }
    const Tool* _ecv_null GetLastStandbyTool(int) const noexcept { return nullptr; }

    float GetActiveTemperature(int h) const noexcept { return Valid(h) ? activeTemps[h] : 0.0f; }
    float GetStandbyTemperature(int h) const noexcept { return Valid(h) ? standbyTemps[h] : 0.0f; }
    float GetTargetTemperature(int h) const noexcept { return Valid(h) ? currentTemps[h] : 0.0f; }
    float GetHeaterTemperature(int h) const noexcept { return Valid(h) ? currentTemps[h] : AmbientTemp; }

    void SetActiveTemperature(int h, float t) THROWS(GCodeException) { SetTemperature(h, t, true); }
    void SetStandbyTemperature(int h, float t) THROWS(GCodeException) { SetTemperature(h, t, false); }
    void SetTemperature(int h, float t, bool active) THROWS(GCodeException)
    {
        if (!Valid(h)) return;
        (active ? activeTemps[h] : standbyTemps[h]) = t;
    }

    GCodeResult SetActiveOrStandby(int h, const Tool* _ecv_null, bool active, const StringRef&) noexcept
    {
        if (Valid(h)) currentTemps[h] = active ? activeTemps[h] : standbyTemps[h];
        return GCodeResult::ok;
    }
    void SwitchOff(int h) noexcept { if (Valid(h)) currentTemps[h] = AmbientTemp; }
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
    static constexpr float AmbientTemp = 25.0f;
    static bool Valid(int h) noexcept { return h >= 0 && static_cast<size_t>(h) < MaxHeaters; }

    std::array<float, MaxHeaters> activeTemps{};
    std::array<float, MaxHeaters> standbyTemps{};
    std::array<float, MaxHeaters> currentTemps{};
    std::array<int8_t, MaxBedHeaters> bedHeaters{};
    std::array<int8_t, MaxChamberHeaters> chamberHeaters{};
    float extrusionMinTemp{0.0f};
    float retractionMinTemp{0.0f};
    bool coldExtrude{false};
};
