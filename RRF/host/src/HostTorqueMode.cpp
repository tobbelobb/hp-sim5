#include <HostTorqueMode.h>

#include <cmath>
#include <cstdio>
#include <utility>

HostTorqueMode& HostTorqueMode::Instance()
{
    static HostTorqueMode instance;
    return instance;
}

const char* HostTorqueMode::SetTorqueMode(uint8_t driverAddress, float torqueNm)
{
    return SetTorqueModeExplicit(driverAddress, torqueNm, std::fabs(torqueNm) < MIN_TORQUE_THRESHOLD);
}

const char* HostTorqueMode::SetTorqueModeExplicit(uint8_t driverAddress, float torqueNm, bool positionMode)
{
    if (driverAddress < MIN_DRIVER || driverAddress > MAX_DRIVER)
    {
        std::snprintf(responseBuffer_, sizeof(responseBuffer_), "Error: Invalid driver %d", driverAddress);
        return responseBuffer_;
    }

    const float applied = positionMode ? 0.0f : torqueNm;
    torques_[driverAddress - MIN_DRIVER] = applied;
    if (positionMode) std::snprintf(responseBuffer_, sizeof(responseBuffer_), "pos_mode, ");
    else std::snprintf(responseBuffer_, sizeof(responseBuffer_), "%.6f Nm, ", torqueNm);

    if (callback_) callback_(driverAddress, applied);
    return responseBuffer_;
}

void HostTorqueMode::SetCallback(TorqueModeCallback callback)
{
    callback_ = std::move(callback);
}
