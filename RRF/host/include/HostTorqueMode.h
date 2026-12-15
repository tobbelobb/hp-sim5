#pragma once

#include <array>
#include <cstdint>
#include <functional>

// Callback fired when torque mode changes; torqueNm == 0 means position mode
using TorqueModeCallback = std::function<void(uint8_t driverAddress, float torqueNm)>;

class HostTorqueMode
{
public:
    static HostTorqueMode& Instance();

    const char* SetTorqueMode(uint8_t driverAddress, float torqueNm);
    const char* SetTorqueModeExplicit(uint8_t driverAddress, float torqueNm, bool positionMode);
    void SetCallback(TorqueModeCallback callback);

private:
    HostTorqueMode() = default;

    static constexpr uint8_t MIN_DRIVER = 40;
    static constexpr uint8_t MAX_DRIVER = 49;
    static constexpr size_t NUM_DRIVERS = MAX_DRIVER - MIN_DRIVER + 1;
    static constexpr float MIN_TORQUE_THRESHOLD = 0.0001f;

    std::array<float, NUM_DRIVERS> torques_{};
    TorqueModeCallback callback_;
    char responseBuffer_[32]{};
};
