#pragma once

#include <cstdint>
#include <filesystem>
#include <string>

class CanMessageBuffer;

namespace HostCanCapture
{
bool Configure(const std::filesystem::path& filePath) noexcept;
void LogMotion(const CanMessageBuffer& buffer) noexcept;
void LogTorqueModeChange(uint8_t driverAddress, float torqueNm) noexcept;
void LogDriverDirection(uint8_t canAddress, uint8_t driver, bool forwards, uint32_t whenTicks) noexcept;
void LogRemoteDriverDirections() noexcept;
uint64_t Now() noexcept;  // step clocks, on the time axis of the logged rows
void StartCapture() noexcept;
void StopCapture() noexcept;
std::string FlushCapture();
void Reset() noexcept;
bool Shutdown() noexcept;
}  // namespace HostCanCapture
