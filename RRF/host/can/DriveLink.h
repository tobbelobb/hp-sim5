#pragma once

#include <cstdint>
#include <string>

class CanMessageBuffer;

// Connects the host build to simulated motor drives, so that the firmware can read encoders and command torques itself.
// A line-based protocol over a Unix or TCP socket; integrations/shared/driveLink.mjs is the other end.
//
//   C <row>                      a row of the CAN log: motion, driver directions
//   F <ticks> <id> <hex>         a frame sent to an ODrive (CANSimple), at this time on the log's time axis
//   R <ticks> <id>               a remote frame: asks the ODrive for data
//
// Each F and R line is answered with "<hex>" ("-" if there is no reply), once the drives have been simulated up to its time.
namespace HostDriveLink
{
bool Connect(const std::string& address) noexcept;  // "host:port" or the path of a Unix socket
bool Connected() noexcept;
void SendRow(const std::string& row) noexcept;
void Send(const CanMessageBuffer& frame) noexcept;
bool Receive(CanMessageBuffer& frame, uint32_t id) noexcept;  // the reply to the last remote frame
}  // namespace HostDriveLink
