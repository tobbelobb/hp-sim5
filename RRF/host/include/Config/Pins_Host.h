#pragma once

#include <CoreTypes.h>
#include <PinDescription.h>
#include <cstddef>
#include <cstdint>
#include <type_traits>

enum class TcOutput : uint8_t { none = 0 };
enum class PwmOutput : uint8_t { none = 0 };

#define FIRMWARE_NAME "RepRapFirmware for x86_64 (host)"
#define IAP_FIRMWARE_FILE "Duet3Firmware_MB6HC_host.bin"
#define IAP_UPDATE_FILE "Duet3_SDiap_host.bin"
#define IAP_CAN_LOADER_FILE "Duet3_CANiap_host.bin"
constexpr uint32_t IAP_IMAGE_START = 0;

constexpr std::size_t NumDirectDrivers = 6;
constexpr std::size_t MaxSmartDrivers = NumDirectDrivers;
constexpr std::size_t MaxCanDrivers = 30;
constexpr std::size_t MaxCanBoards = 20;
constexpr std::size_t MaxPortsPerHeater = 3;
constexpr std::size_t MaxBedHeaters = 12;
constexpr std::size_t MaxChamberHeaters = 8;
constexpr std::size_t MaxHeatersPerBed = 4;
constexpr std::size_t MaxHeatersPerChamber = 4;
constexpr std::size_t MinAxes = 3;
constexpr std::size_t MaxAxes = 30;
constexpr std::size_t MaxDriversPerAxis = 8;
constexpr std::size_t MaxExtruders = 8;
constexpr std::size_t MaxAxesPlusExtruders = 32;
constexpr std::size_t MaxHeatersPerTool = 20;
constexpr std::size_t MaxExtrudersPerTool = 12;
constexpr unsigned int MaxTriggers = 32;
constexpr unsigned int NumSerialChannels = 3;
constexpr unsigned int FirstAuxChannel = 1;
constexpr unsigned int NumAuxChannels = NumSerialChannels - FirstAuxChannel;
constexpr std::size_t NumNamedPins = 1;
constexpr uint32_t DefaultStandstillCurrentPercent = 75;

inline constexpr Pin STEP_PINS[NumDirectDrivers] = {NoPin, NoPin, NoPin, NoPin, NoPin, NoPin};
inline constexpr Pin DIRECTION_PINS[NumDirectDrivers] = {NoPin, NoPin, NoPin, NoPin, NoPin, NoPin};
inline constexpr Pin DriverEnablePins[NumDirectDrivers] = {NoPin, NoPin, NoPin, NoPin, NoPin, NoPin};

namespace StepPins
{
inline constexpr uint32_t CalcBitmapFromIndex(size_t driver) noexcept
{
    return (driver < 32) ? (1u << driver) : 0u;
}

template <typename DriverLike>
inline constexpr uint32_t CalcDriverBitmap(const DriverLike& driver) noexcept
{
    if constexpr (std::is_integral_v<DriverLike>)
    {
        return CalcBitmapFromIndex(static_cast<size_t>(driver));
    }
    else
    {
        return CalcBitmapFromIndex(static_cast<size_t>(driver.localDriver));
    }
}

inline constexpr uint32_t AllDriversBitmap = (1u << NumDirectDrivers) - 1u;
inline void StepDriversHigh(uint32_t) noexcept {}
inline void StepDriversLow(uint32_t) noexcept {}
}  // namespace StepPins

#ifndef NUM_CAN_PORTS
#define NUM_CAN_PORTS 2
#endif

struct CanParameters
{
    unsigned int instanceNumber;
    Pin txPin;
    Pin rxPin;
#if SAME70
    GpioPinFunction txPinFunction;
    GpioPinFunction rxPinFunction;
#else
    GpioPinFunction pinsFunction;
#endif
};

inline constexpr CanParameters CanBusParams[NUM_CAN_PORTS] = {
    {1, NoPin, NoPin, GpioPinFunction::A, GpioPinFunction::A},
    {0, NoPin, NoPin, GpioPinFunction::A, GpioPinFunction::A},
};
