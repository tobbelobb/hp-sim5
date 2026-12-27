#pragma once

#include <cstdint>
#include <string>

class CanMessageBuffer;

// Connects the host build to simulated motor drives, so that the firmware can read encoders and command torques itself.
// A line-based protocol over a Unix socket; integrations/shared/driveLink.mjs is the other end.
//
//   C <row>                      a row of the CAN log: motion, driver directions
//   F <ticks> <id> <hex>         a frame sent to an ODrive (CANSimple), at this time on the log's time axis
//   R <ticks> <id>               a remote frame: asks the ODrive for data
//   B <ticks>                    wait for the simulated probe to publish its height map
//
// Each F and R line is answered with "<hex>" ("-" if there is no reply), once the drives have been simulated up to its time.
// To test how the firmware copes, the answer can also be "undelivered" or "emergency stop", as if M112 came just then.
namespace HostDriveLink
{
enum class Event { none, undelivered, emergencyStop };
bool Connect(const std::string& path) noexcept;
bool Connected() noexcept;
void SendRow(const std::string& row) noexcept;
bool RequestBedMap() noexcept;
Event Send(const CanMessageBuffer& frame) noexcept;
bool Receive(CanMessageBuffer* frame) noexcept;  // the oldest reply that has not been received yet
}  // namespace HostDriveLink
