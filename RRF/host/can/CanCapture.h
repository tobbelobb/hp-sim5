#pragma once

#include <cstdint>
#include <filesystem>
#include <string>

class CanMessageBuffer;

namespace HostCanCapture
{
// Configure the capture sink. When filePath is empty, capture is disabled.
// Returns true on success.
bool Configure(const std::filesystem::path& filePath) noexcept;

// Record a motion CAN message. No effect if Configure() has not enabled capture.
void LogMotion(const CanMessageBuffer& buffer) noexcept;

// Record a torque mode change event (driver address, torque Nm).
void LogTorqueModeChange(uint8_t driverAddress, float torqueNm) noexcept;

// Record the direction (M569 S) that a remote driver uses for the moves it starts at or after whenTicks
// (step clock). A remote board applies its direction when it starts a move, so a change also reaches moves
// that were sent earlier but start later. Row format: D,<board>.<driver>,<1 forwards|0 reversed>,<when>,
// with <when> on the same normalised clock as the motion rows.
void LogDriverDirection(uint8_t canAddress, uint8_t driver, bool forwards, uint32_t whenTicks) noexcept;

// Record the direction of every remote axis and extruder driver now, as the firmware itself will use it
// (ExpansionManager::GetDriverDirection). Called at the start of each captured command, so that every
// capture states the directions its moves start from. Defined in CanInterfaceHost.cpp.
void LogRemoteDriverDirections() noexcept;

// Begin capturing to in-memory buffer (used for HTTP responses).
void StartCapture() noexcept;

// Stop capturing to in-memory buffer without clearing it.
void StopCapture() noexcept;

// Return true if memory capture is active.
bool IsCapturing() noexcept;

// Return captured data and clear the buffer.
std::string FlushCapture();

// Return the total number of captured movement messages.
uint64_t GetCaptureCount() noexcept;

// Reset capture state (counters and base clock) without closing the file.
// This allows running multiple prints in the same process with deterministic timing.
void Reset() noexcept;

// Flush any pending output and release resources.
bool Shutdown() noexcept;
}  // namespace HostCanCapture
