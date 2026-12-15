#include <Heating/Heat.h>

#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <General/StringFunctions.h>
#include <Platform/RepRap.h>

#include <cmath>

void Heat::ResetHeaterModels() noexcept
{
    for (auto& heater : heaters)
    {
        heater.limits = {};
        heater.customLimits = false;
    }
}

void Heat::SetBedHeaters(size_t i, const int32_t h[], size_t n) noexcept
{
    ClearSlot(bedHeaters, i);
    bedHeaters.SetHeaters(i, h, n);
    reprap.HeatUpdated();
}

void Heat::ClearBedHeaters(size_t i) noexcept
{
    ClearSlot(bedHeaters, i);
    reprap.HeatUpdated();
}

void Heat::SetChamberHeaters(size_t i, const int32_t h[], size_t n) noexcept
{
    ClearSlot(chamberHeaters, i);
    chamberHeaters.SetHeaters(i, h, n);
    reprap.HeatUpdated();
}

void Heat::ClearChamberHeaters(size_t i) noexcept
{
    ClearSlot(chamberHeaters, i);
    reprap.HeatUpdated();
}

HeaterFunction Heat::GetHeaterFunction(int h) const noexcept
{
    if (bedHeaters.ContainsHeater(h)) return HeaterFunction::bed;
    if (chamberHeaters.ContainsHeater(h)) return HeaterFunction::chamber;
    return HeaterFunction::tool;
}

float Heat::GetHighestTemperatureLimit(int h) const noexcept
{
    if (!Configured(h)) return BadErrorTemperature;
    if (!heaters[h].customLimits)
    {
        switch (GetHeaterFunction(h))
        {
        case HeaterFunction::bed: return DefaultBedTemperatureLimit;
        case HeaterFunction::chamber: return DefaultChamberTemperatureLimit;
        default: return DefaultHotEndTemperatureLimit;
        }
    }

    float limit = ABS_ZERO;
    for (const auto& monitor : heaters[h].limits)
    {
        if (monitor.trigger == 0) limit = max<float>(limit, monitor.temperature);
    }
    return limit == ABS_ZERO ? BadErrorTemperature : limit;
}

float Heat::GetLowestTemperatureLimit(int h) const noexcept
{
    float limit = BadErrorTemperature;
    if (Configured(h))
    {
        for (const auto& monitor : heaters[h].limits)
        {
            if (monitor.trigger == 1) limit = min<float>(limit, monitor.temperature);
        }
    }
    return limit == BadErrorTemperature ? ABS_ZERO : limit;
}

float Heat::GetHighestTemperatureLimit() const noexcept
{
    float limit = ABS_ZERO;
    for (size_t h = 0; h < heaters.size(); ++h)
    {
        if (Configured(h)) limit = max<float>(limit, GetHighestTemperatureLimit(h));
    }
    return limit;
}

GCodeResult Heat::ConfigureHeater(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
    const size_t h = gb.GetLimitedUIValue('H', MaxHeaters);
    if (gb.Seen('C'))
    {
        HeaterState heater;
        gb.GetReducedString(heater.pin.GetRef());
        if (!StringEqualsIgnoreCase(heater.pin.c_str(), NoPinName))
        {
            heater.sensor = gb.GetLimitedUIValue('T', MaxSensors);
        }
        heaters[h] = heater;
        reprap.HeatUpdated();
        return GCodeResult::ok;
    }

    if (!Configured(h))
    {
        reply.printf("Heater %u does not exist", (unsigned)h);
        return GCodeResult::error;
    }
    if (gb.SeenAny("TB"))
    {
        reply.copy("Can't change sensor number of existing heater");
        return GCodeResult::error;
    }
    if (gb.Seen('Q')) return GCodeResult::warningNotSupported;

    reply.printf("Heater %u uses pin %s and sensor %d", (unsigned)h, heaters[h].pin.c_str(), heaters[h].sensor);
    return GCodeResult::ok;
}

GCodeResult Heat::HandleM143(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
    const size_t h = gb.Seen('H') ? gb.GetLimitedUIValue('H', MaxHeaters) : 1;
    if (!Configured(h))
    {
        reply.printf("Heater %u does not exist", (unsigned)h);
        return GCodeResult::error;
    }
    const bool seenIndex = gb.Seen('P');
    const size_t index = seenIndex ? gb.GetLimitedUIValue('P', MaxMonitorsPerHeater) : 0;
    auto& heater = heaters[h];
    const Limit prior = !heater.customLimits && index == 0
                      ? Limit{GetHighestTemperatureLimit(h), 0, 0, heater.sensor} : heater.limits[index];
    if (!gb.SeenAny("SCTA"))
    {
        if (seenIndex)
        {
            reply.printf("Heater %u monitor %u: S%.1f C%d T%d A%u", (unsigned)h, (unsigned)index,
                         (double)prior.temperature, prior.trigger, prior.sensor, prior.action);
        }
        else
        {
            reply.printf("Heater %u limits %.1f to %.1fC", (unsigned)h,
                         (double)GetLowestTemperatureLimit(h), (double)GetHighestTemperatureLimit(h));
        }
        return GCodeResult::ok;
    }

    const float temperature = gb.Seen('S') ? gb.GetFValue() : prior.temperature;
    if (!(temperature > BadLowTemperature && temperature < BadErrorTemperature))
    {
        reply.copy("Invalid temperature limit");
        return GCodeResult::error;
    }
    const int trigger = gb.Seen('C') ? gb.GetLimitedIValue('C', -1, 1) : 0;
    const auto action = gb.Seen('A') ? gb.GetLimitedUIValue('A', 4) : 0;
    const int sensor = gb.Seen('T') ? (int)gb.GetLimitedUIValue('T', MaxSensors) : heater.sensor;
    if (!heater.customLimits)
    {
        heater.limits[0] = {GetHighestTemperatureLimit(h), 0, 0, heater.sensor};
        heater.customLimits = true;
    }
    // Keep monitor settings for setpoint validation and reports. The host has no sensor faults.
    heater.limits[index] = {temperature, trigger, action, sensor};
    reprap.HeatUpdated();
    return GCodeResult::ok;
}

float Heat::GetTargetTemperature(int h) const noexcept
{
    if (!Configured(h)) return 0.0f;
    const auto& heater = heaters[h];
    if (heater.mode == HeaterStatus::active) return heater.active;
    if (heater.mode == HeaterStatus::standby) return heater.standby;
    return 0.0f;
}

float Heat::GetHeaterTemperature(int h) const noexcept
{
    if (!Configured(h)) return ABS_ZERO;
    const float target = min<float>(GetTargetTemperature(h), GetHighestTemperatureLimit(h));
    return max<float>(NormalAmbientTemperature, target);
}

bool Heat::HeaterAtSetTemperature(int h, bool waitWhenCooling, float tolerance, bool) const noexcept
{
    const float target = GetTargetTemperature(h);
    if (target < TemperatureSoLowDontCare) return true;

    const float current = GetHeaterTemperature(h);
    return std::fabs(current - target) <= tolerance || (!waitWhenCooling && current > target);
}

bool Heat::SlowHeatersAtSetTemperatures(float tolerance, bool waitOnFault) const noexcept
{
    for (size_t h = 0; h < heaters.size(); ++h)
    {
        if (GetHeaterFunction(h) != HeaterFunction::tool && !HeaterAtSetTemperature(h, true, tolerance, waitOnFault))
        {
            return false;
        }
    }
    return true;
}

void Heat::SetTemperature(int h, float temperature, bool active) THROWS(GCodeException)
{
    if (!Configured(h)) return;
    if (!(temperature <= GetHighestTemperatureLimit(h) && temperature >= GetLowestTemperatureLimit(h)))
    {
        throw GCodeException(-1, -1, "Requested temperature out of range for heater %d", h);
    }
    (active ? heaters[h].active : heaters[h].standby) = temperature;
}

GCodeResult Heat::SetActiveOrStandby(int h, const Tool* _ecv_null tool, bool active, const StringRef& reply) noexcept
{
    if (!Configured(h))
    {
        reply.printf("Heater %d not found", h);
        return GCodeResult::error;
    }
    heaters[h].mode = active ? HeaterStatus::active : HeaterStatus::standby;
    if (!active) heaters[h].lastStandbyTool = tool;
    return GCodeResult::ok;
}

void Heat::SwitchOff(int h) noexcept
{
    if (!Configured(h)) return;
    heaters[h].mode = HeaterStatus::off;
    heaters[h].lastStandbyTool = nullptr;
}

void Heat::SwitchOffAll(bool includingBedAndChamber) noexcept
{
    for (size_t h = 0; h < heaters.size(); ++h)
    {
        if (includingBedAndChamber || GetHeaterFunction(h) == HeaterFunction::tool) SwitchOff(h);
    }
}
