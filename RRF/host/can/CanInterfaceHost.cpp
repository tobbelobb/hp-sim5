#include <CAN/CanInterface.h>

#include <CAN/ExpansionManager.h>
#include <CanMessageBuffer.h>
#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <GCodes/GCodes.h>
#include <HostTorqueMode.h>
#include <Movement/Move.h>
#include <Platform/RepRap.h>
#include <RepRapFirmware.h>
#include "CanCapture.h"
#include "DriveLink.h"
#if SUPPORT_HANGPRINTER
#include <Movement/Kinematics/HangprinterKinematics.h>
#endif

#if SUPPORT_CAN_EXPANSION

namespace CanInterface
{
namespace
{
void FreeBuffer(CanMessageBuffer*& buf) noexcept
{
    if (buf != nullptr)
    {
        CanMessageBuffer::Free(buf);
        buf = nullptr;
    }
}

void EnsureHostExpansionBoard(CanAddress address) noexcept
{
    static bool announced[CanId::MaxCanAddress + 1] = {false};
    if (address > CanId::MaxCanAddress || announced[address]) return;

    CanMessageBuffer buf;
    auto* msg = buf.SetupBroadcastMessage<CanMessageAnnounceV1>(address);
    msg->timeSinceStarted = 0;
    memset(msg->uniqueId, 0, sizeof(msg->uniqueId));
    msg->numDrivers = MaxLinearDriversPerCanSlave;
    msg->usesUf2Binary = false;
    SafeSnprintf(msg->boardTypeAndFirmwareVersion, ARRAY_SIZE(msg->boardTypeAndFirmwareVersion), "HostRemote|sim");
    buf.dataLength = msg->GetActualDataLength();
    reprap.GetExpansion().ProcessAnnouncement(&buf, true);
    announced[address] = true;
}
}  // namespace

void Init() noexcept {}
static bool gShutDown = false;
void Shutdown() noexcept { gShutDown = true; }
CanAddress GetCanAddress() noexcept { return 0; }
void WakeAsyncSender() noexcept {}
CanRequestId AllocateRequestId(CanAddress, CanMessageBuffer*) noexcept { return 0; }
CanMessageBuffer* AllocateBuffer(const GCodeBuffer*) THROWS(GCodeException) { return CanMessageBuffer::Allocate(); }
uint32_t Convert16bitReceivedTimeStampTo32bits(uint16_t ts) noexcept { return ts; }

void SendMotion(CanMessageBuffer* buf) noexcept
{
    if (buf != nullptr)
    {
        HostCanCapture::LogMotion(*buf);
        CanMessageBuffer::Free(buf);
    }
}

GCodeResult SendRequestAndGetStandardReply(CanMessageBuffer* buf, CanRequestId,
                                           const StringRef&, uint8_t*, uint32_t*) noexcept
{
    FreeBuffer(buf);
    return GCodeResult::ok;
}

void SendBroadcastNoFree(CanMessageBuffer* buf) noexcept { FreeBuffer(buf); }
void SendMessageNoReplyNoFree(CanMessageBuffer* buf) noexcept { FreeBuffer(buf); }

void Diagnostics(const StringRef& reply) noexcept { reply.copy("CAN diagnostics unavailable on host"); }
GCodeResult SetRemotePhaseStepParam(DriverId, char, float, const StringRef&) noexcept { return GCodeResult::ok; }
GCodeResult SetRemoteDriverStepMode(DriverId, unsigned int, const StringRef&) noexcept { return GCodeResult::ok; }
GCodeResult GetRemoteFirmwareDetails(uint32_t, GCodeBuffer&, const StringRef& reply) THROWS(GCodeException)
{
    reply.copy("No remote boards present (host build)");
    return GCodeResult::ok;
}
GCodeResult RemoteDiagnostics(MessageType, uint32_t, unsigned int, GCodeBuffer&, const StringRef&) THROWS(GCodeException)
{
    return GCodeResult::warningNotSupported;
}
GCodeResult HandleM111(uint32_t, GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::ok; }
void EnableRemoteDrivers(const CanDriversList&) noexcept {}
void DisableRemoteDrivers(const CanDriversList&) noexcept {}
void SetRemoteDriversIdle(const CanDriversList&, float) noexcept {}
GCodeResult SetRemoteStandstillCurrentPercent(const CanDriversData<float>&, const StringRef&) noexcept { return GCodeResult::ok; }
GCodeResult SetRemoteDriverCurrents(const CanDriversData<float>&, const StringRef&) noexcept { return GCodeResult::ok; }
GCodeResult SetRemotePressureAdvance(const CanDriversData<ShortPressureAdvanceParameters>&, const StringRef&) noexcept { return GCodeResult::ok; }
GCodeResult SetRemoteDriverStepsPerMmAndMicrostepping(const CanDriversData<StepsPerUnitAndMicrostepping>&, const StringRef&) noexcept { return GCodeResult::ok; }
GCodeResult EnableCan(GCodeBuffer&, const StringRef&) THROWS(GCodeException)
{
    return GCodeResult::warningNotSupported;
}
GCodeResult GetSetRemoteDriverStallParameters(const CanDriversList&, GCodeBuffer&,
                                              const StringRef&, OutputBuffer*& buf) THROWS(GCodeException)
{
    buf = nullptr;
    return GCodeResult::ok;
}
GCodeResult ChangeAddressAndNormalTiming(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::warningNotSupported; }
GCodeResult StartClosedLoopDataCollection(DriverId, uint16_t, uint16_t, uint16_t, uint8_t,
                                          uint8_t, const GCodeBuffer&, const StringRef&) THROWS(GCodeException)
{
    return GCodeResult::warningNotSupported;
}
GCodeResult ProcessM655(GCodeBuffer&, const StringRef&) THROWS(GCodeException) { return GCodeResult::warningNotSupported; }

GCodeResult ConfigureRemoteDriver(DriverId driver, GCodeBuffer& gb, const StringRef& reply)
    THROWS(GCodeException)
{
    const int commandFraction = gb.GetCommandFraction();
    if (commandFraction == -1 || commandFraction == 0)
    {
        if (gb.Seen('S')) EnsureHostExpansionBoard(driver.boardAddress);
        bool forwards;
        bool seen = false;
        if (gb.TryGetBValue('S', forwards, seen))
        {
            HostCanCapture::LogDriverDirection(driver.boardAddress, driver.localDriver,
                                               forwards, StepTimer::GetTimerTicks());
        }
    }

    if (commandFraction == 4)
    {
        if (!gb.Seen('T'))
        {
            reply.copy("Error: M569.4 missing parameter 'T'");
            return GCodeResult::error;
        }

#if SUPPORT_HANGPRINTER
        Kinematics& kin = reprap.GetMove().GetKinematics();
        if (kin.GetLegacyType() == KinematicsType::hangprinter)
        {
            gb.MustSee('P');
            size_t drivesCount = reprap.GetGCodes().GetVisibleAxes();
            DriverId driverIds[drivesCount];
            gb.GetDriverIdArray(driverIds, drivesCount);

            gb.MustSee('T');
            float forces[drivesCount];
            size_t forceCount = drivesCount;
            gb.GetFloatArray(forces, forceCount, true);
            if (forceCount != drivesCount)
            {
                reply.copy("M569.4 requires one T value per P");
                return GCodeResult::error;
            }

            size_t driverIndex = drivesCount;
            for (size_t i = 0; i < drivesCount; ++i)
            {
                if (driverIds[i] == driver) { driverIndex = i; break; }
            }
            if (driverIndex == drivesCount)
            {
                reply.copy("M569.4 driver not found in P list");
                return GCodeResult::error;
            }

            float motorTorqueNm = 0.0F;
            bool positionMode = false;
            const GCodeResult conversion =
                static_cast<HangprinterKinematics&>(kin).ComputeODrive3TorqueFromForce(
                    driver, forces[driverIndex], motorTorqueNm, positionMode, reply);
            if (conversion != GCodeResult::ok) return conversion;
            reply.cat(HostTorqueMode::Instance().SetTorqueModeExplicit(
                driver.boardAddress, positionMode ? 0.0F : motorTorqueNm, positionMode));
            return GCodeResult::ok;
        }
#endif
        reply.cat(HostTorqueMode::Instance().SetTorqueMode(driver.boardAddress, gb.GetFValue()));
        return GCodeResult::ok;
    }

    return GCodeResult::ok;
}

#if DUAL_CAN
uint32_t SendPlainMessageNoFree(CanMessageBuffer* buf, uint32_t) noexcept
{
    if (buf == nullptr || gShutDown) return 0;
    switch (HostDriveLink::Send(*buf))
    {
    case HostDriveLink::Event::undelivered:
        return buf->id.GetWholeId();  // the hardware reports the message that it gave up on
    case HostDriveLink::Event::emergencyStop:
        reprap.EmergencyStop();
        return 0;
    default:
        return 0;
    }
}

bool ReceivePlainMessage(CanMessageBuffer* buf, uint32_t) noexcept { return HostDriveLink::Receive(buf); }

namespace ODrive
{
CanId ArbitrationId(DriverId driver, uint8_t cmd) noexcept
{
    CanId id;
    id.SetReceivedId((static_cast<uint32_t>(driver.boardAddress) << 5) + cmd);
    return id;
}

CanMessageBuffer* PrepareSimpleMessage(DriverId const, const StringRef& reply) noexcept
{
    CanMessageBuffer* buf = CanMessageBuffer::Allocate();
    if (buf == nullptr) reply.copy("no CAN buffer");
    return buf;
}

void FlushCanReceiveHardware() noexcept
{
    while (ReceivePlainMessage(nullptr, 0)) {}
}

bool GetExpectedSimpleMessage(CanMessageBuffer* buf, DriverId const driver, uint8_t const cmd,
                              const StringRef& reply) noexcept
{
    while (ReceivePlainMessage(buf, 0))
    {
        if (buf->id == ArbitrationId(driver, cmd)) return true;
    }
    reply.copy("Message not received");
    return false;
}
}  // namespace ODrive
#endif
}  // namespace CanInterface

void HostCanCapture::LogRemoteDriverDirections() noexcept
{
    const Move& move = reprap.GetMove();
    const ExpansionManager& expansion = reprap.GetExpansion();
    const uint32_t now = StepTimer::GetTimerTicks();
    auto log = [&expansion, now](DriverId driver) noexcept
    {
        if (driver.IsRemote())
        {
            LogDriverDirection(driver.boardAddress, driver.localDriver,
                               expansion.GetDriverDirection(driver), now);
        }
    };
    const GCodes& gcodes = reprap.GetGCodes();
    for (size_t axis = 0; axis < gcodes.GetTotalAxes(); ++axis)
    {
        const AxisDriversConfig& config = move.GetAxisDriversConfig(axis);
        for (size_t i = 0; i < config.numDrivers; ++i) log(config.driverNumbers[i]);
    }
    for (size_t extruder = 0; extruder < gcodes.GetNumExtruders(); ++extruder)
    {
        log(move.GetExtruderDriver(extruder));
    }
}

#endif
