#pragma once

#ifdef RRF_HOST_BUILD

#include <cstdarg>
#include <ctime>

#include <Config/Configuration.h>
#include <Endstops/EndstopsManager.h>
#include <Fans/FansManager.h>
#include <GPIO/GpInPort.h>
#include <GPIO/GpOutPort.h>
#include <General/IPAddress.h>
#include <General/String.h>
#include <General/StringRef.h>
#include <Hardware/IoPorts.h>
#include <ObjectModel/ObjectModel.h>
#include <Platform/MessageType.h>
#include <Platform/OutputMemory.h>
#include <Platform/UniqueId.h>
#include <RRF3Common.h>
#include <RTOSIface/RTOSIface.h>
#include <Storage/FileStore.h>
#include <Tools/Spindle.h>

enum class BoardType : uint8_t { Host };

enum class ErrorCode : uint32_t
{
    BadTemp = 1u << 0,
    BadMove = 1u << 1,
    OutputStarvation = 1u << 2,
    OutputStackOverflow = 1u << 3,
    HsmciTimeout = 1u << 4
};

class Platform final INHERIT_OBJECT_MODEL
{
public:
    Platform() noexcept;
    Platform(const Platform&) = delete;

    void Init() noexcept;
    void Spin() noexcept {}
    void Exit() noexcept;

    GCodeResult DiagnosticTest(GCodeBuffer&, const StringRef&, OutputBuffer* _ecv_null&, unsigned int)
    {
        return GCodeResult::warningNotSupported;
    }
    static constexpr unsigned int NumPlatformDiagnosticParts = 7;
    static bool SetDebugBufferSize(unsigned int) noexcept { return true; }
    static bool HasDebugBuffer() noexcept { return false; }
    static bool IsrDebugPutc(char) noexcept { return true; }

    void Tick() noexcept {}
    bool IsDateTimeSet() const noexcept { return true; }
    time_t GetDateTime() const noexcept;
    bool GetDateTime(struct tm& rslt) const noexcept;
    bool SetDateTime(time_t) noexcept { return true; }

    void AppendUsbReply(OutputBuffer*, bool) noexcept {}
    void DisconnectUsb() noexcept {}
    bool IsAuxPanelDue(size_t) const noexcept { return false; }
    void AppendAuxReply(size_t, OutputBuffer*, bool) noexcept {}
    void AppendAuxReply(size_t, const char* _ecv_array, bool) noexcept {}

    void Message(MessageType type, const char* message) noexcept;
    void Message(const GCodeBuffer*, MessageType type, OutputBuffer* buffer) noexcept { Message(type, buffer); }
    void MessageF(const GCodeBuffer*, MessageType type, const char* fmt, ...) noexcept
        __attribute__((format(printf, 4, 5)));
    void MessageF(MessageType type, const char* fmt, ...) noexcept
        __attribute__((format(printf, 3, 4)));
    void MessageV(MessageType type, const char* fmt, va_list vargs) noexcept;
    void Message(MessageType type, OutputBuffer* buffer) noexcept;
    void DebugMessage(const char* fmt, va_list vargs) noexcept { MessageV(GenericMessage, fmt, vargs); }
    void LogError(ErrorCode) noexcept {}

    EndstopsManager& GetEndstops() noexcept { return endstops; }
    ReadLockedPointer<ZProbe> GetZProbeOrDefault(size_t n) noexcept { return endstops.GetZProbeOrDefault(n); }

    bool SysFileExists(const char* filename) const noexcept;
#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
    bool Delete(const char* _ecv_array folder, const char* _ecv_array filename) const noexcept;
    bool DeleteSysFile(const char* _ecv_array filename) const noexcept;
#endif
    FileStore* OpenSysFile(const char* filename, OpenMode mode) const noexcept;
    bool MakeSysFileName(const StringRef& result, const char* filename) const noexcept;
    FileStore* OpenFile(const char* directory, const char* filename, OpenMode mode,
                        uint32_t preAllocSize = 0) const noexcept;
    bool FileExists(const char* directory, const char* filename) const noexcept;

    static const char* _ecv_array GetGCodeDir() noexcept { return GCODE_DIR; }
    static const char* _ecv_array GetMacroDir() noexcept { return MACRO_DIR; }

    ReadLockedPointer<const char> GetSysDir() const noexcept { return {nullptr, sysDir.c_str()}; }
    void AppendSysDir(const StringRef& path) const noexcept { path.cat(sysDir.c_str()); }
    GCodeResult SetSysDir(const char* _ecv_array dir, const StringRef& reply) noexcept;
    ReadLockedPointer<const char> GetWebDir() const noexcept { return {nullptr, webDir.c_str()}; }
    void AppendWebDir(const StringRef& path) const noexcept { path.cat(webDir.c_str()); }
    GCodeResult SetWebDir(const char* _ecv_array dir, const StringRef& reply) noexcept;

    GCodeResult ConfigureLogging(GCodeBuffer&, const StringRef& reply) THROWS(GCodeException);
    void StopLogging() noexcept {}
    const char* GetLogLevel() const noexcept { return "off"; }
    const char* GetLogFileName() const noexcept { return nullptr; }

    bool GetAtxPowerState() const noexcept { return true; }
    bool IsAtxPowerControlled() const noexcept { return false; }
    bool IsDeferredPowerDown() const noexcept { return false; }
    GCodeResult HandleM80(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }
    GCodeResult HandleM81(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }
    GCodeResult HandleM575(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }
    GCodeResult SendI2cOrModbus(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }
    GCodeResult ReceiveI2cOrModbus(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }

    float GetFilamentWidth() const noexcept { return filamentWidth; }
    void SetFilamentWidth(float width) noexcept { filamentWidth = width; }
    BoardType GetBoardType() const noexcept { return BoardType::Host; }
    const char* GetBoardString() const noexcept { return "rrf-host"; }
    const char* GetElectronicsString() const noexcept { return "RRF_Host"; }
    void SetIPAddress(IPAddress) noexcept {}
    void SetNetMask(IPAddress) noexcept {}
    IPAddress NetMask() const noexcept { return IPAddress(); }
    void SetGateWay(IPAddress) noexcept {}
    IPAddress GateWay() const noexcept { return IPAddress(); }

    GCodeResult SetBuzzerPort(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }
    bool Beep(unsigned int, unsigned int) noexcept { return false; }
    bool IsChanEnabled(size_t) const noexcept { return false; }
    bool IsChanRaw(size_t) const noexcept { return false; }
    void PanelDueBeep(int, int) noexcept {}
    void SendPanelDueMessage(size_t, const char* _ecv_array) noexcept {}
    const IoPort& GetAtxPowerPort() const noexcept { static IoPort p; return p; }
    size_t GetNumGpInputsToReport() const noexcept { return 0; }
    size_t GetNumGpOutputsToReport() const noexcept { return 0; }
    void ResetVoltageMonitors() noexcept {}
    void Diagnostics(unsigned int, const StringRef&) noexcept {}
    const UniqueId& GetUniqueId() const noexcept { return uniqueId; }

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
    bool WritePlatformParameters(FileStore*, bool) const noexcept { return true; }
#endif

    struct OutputOnExtrudeConfig
    {
        int32_t ports[2] = {-1, -1};
        float pwm[2] = {0.0f, 0.0f};
    };
    OutputOnExtrudeConfig ReconfigureOutputOnExtrude(const OutputOnExtrudeConfig& cfg) noexcept
    {
        const auto old = outputOnExtrude;
        outputOnExtrude = cfg;
        return old;
    }
    bool IsOutputOnExtrudeActive() const noexcept
    {
        return (outputOnExtrude.ports[0] >= 0) || (outputOnExtrude.ports[1] >= 0);
    }
    void SetOutputsOnExtrude(bool, bool) noexcept {}
    void ExtrudeOn() noexcept {}
    void ExtrudeOff() noexcept {}

    GCodeResult GetSetAncillaryPwm(GCodeBuffer&, const StringRef&) { return GCodeResult::warningNotSupported; }
    Spindle& AccessSpindle(size_t slot) noexcept { return spindles[slot]; }
    GCodeResult ConfigurePort(GCodeBuffer&, const StringRef&) THROWS(GCodeException);

    GpOutputPort stubbedGpoutPort;
    GpOutputPort& GetGpOutPort(size_t) noexcept { return stubbedGpoutPort; }
    GpInputPort stubbedGpinPort;
    const GpInputPort& GetGpInPort(size_t) const noexcept { return stubbedGpinPort; }

    static inline bool shouldTurnOffHeaters{false};
    static inline bool hasGenericDebug{false};
    static inline String<StringLength256> genericDebugBufferStorage;
    static inline String<StringLength256>* genericDebugBuffer{&genericDebugBufferStorage};
    static inline bool hasMoveWarning{false};
    static inline String<StringLength256> moveWarningBufferStorage;
    static inline String<StringLength256>* moveWarningBuffer{&moveWarningBufferStorage};
    static void EnsureDebugBuffers() noexcept {}

protected:
    DECLARE_OBJECT_MODEL_WITH_ARRAYS

private:
    GCodeResult ConfigureDirectory(String<MaxFilenameLength>& target,
                                   const char* dir, const StringRef& reply) noexcept;

    EndstopsManager endstops;
    String<MaxFilenameLength> sysDir;
    String<MaxFilenameLength> webDir;
    Spindle spindles[MaxSpindles];
    float filamentWidth{0.0f};
    UniqueId uniqueId;
    OutputOnExtrudeConfig outputOnExtrude;
};

#endif
