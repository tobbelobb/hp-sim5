#include <GCodes/GCodeBuffer/GCodeBuffer.h>
#include <General/SafeVsnprintf.h>
#include <Heating/Heat.h>
#include <HostTiming.h>
#include <Platform/OutputMemory.h>
#include <Platform/Platform.h>
#include <Platform/RepRap.h>
#include <Storage/MassStorage.h>

#include <cctype>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <mutex>
#include <string>
#include <string_view>

namespace
{
std::mutex logMutex;

void WriteLine(MessageType type, const char* message) noexcept
{
    if (message == nullptr) return;
    FILE* out = ((type & ErrorMessageFlag) != 0) ? stderr : stdout;
    if ((type & ErrorMessageFlag) != 0) std::fputs("Error: ", out);
    else if ((type & WarningMessageFlag) != 0) std::fputs("Warning: ", out);
    std::fputs(message, out);
    const size_t len = std::strlen(message);
    if (len == 0 || message[len - 1] != '\n') std::fputc('\n', out);
    std::fflush(out);
}
}  // namespace

Platform::Platform() noexcept
{
    sysDir.copy(DEFAULT_SYS_DIR);
    webDir.copy(DEFAULT_WEB_DIR);
    uniqueId.SetFromCurrentBoard();
}

void Platform::Init() noexcept
{
    MessageF(GenericMessage, "Host Platform Initialized.\n");
    HostTiming::RegisterPlatform(*this);
}

void Platform::Exit() noexcept
{
    MessageF(GenericMessage, "Host Platform Shutdown.\n");
    HostTiming::UnregisterPlatform();
}

time_t Platform::GetDateTime() const noexcept { return std::time(nullptr); }

bool Platform::GetDateTime(struct tm& rslt) const noexcept
{
    const time_t now = std::time(nullptr);
    return localtime_r(&now, &rslt) != nullptr;
}

#if HAS_MASS_STORAGE || HAS_SBC_INTERFACE
bool Platform::Delete(const char* _ecv_array folder, const char* _ecv_array filename) const noexcept
{
    String<MaxFilenameLength> location;
    return MassStorage::CombineName(location.GetRef(), folder, filename) &&
           MassStorage::Delete(location.GetRef(), ErrorMessageMode::messageUnlessMissing);
}

bool Platform::DeleteSysFile(const char* _ecv_array filename) const noexcept
{
    String<MaxFilenameLength> location;
    return MakeSysFileName(location.GetRef(), filename) &&
           MassStorage::Delete(location.GetRef(), ErrorMessageMode::messageUnlessMissing);
}
#endif

bool Platform::SysFileExists(const char* filename) const noexcept
{
    String<MaxFilenameLength> fullPath;
    return MakeSysFileName(fullPath.GetRef(), filename) && MassStorage::FileExists(fullPath.c_str());
}

FileStore* Platform::OpenSysFile(const char* filename, OpenMode mode) const noexcept
{
    String<MaxFilenameLength> fullPath;
    return MakeSysFileName(fullPath.GetRef(), filename)
               ? MassStorage::OpenFile(fullPath.c_str(), mode, 0)
               : nullptr;
}

bool Platform::MakeSysFileName(const StringRef& result, const char* filename) const noexcept
{
    return MassStorage::CombineName(result, sysDir.c_str(), filename);
}

FileStore* Platform::OpenFile(const char* directory, const char* filename, OpenMode mode,
                              unsigned int preAllocSize) const noexcept
{
    String<MaxFilenameLength> fullPath;
    return MassStorage::CombineName(fullPath.GetRef(), directory, filename)
               ? MassStorage::OpenFile(fullPath.c_str(), mode, preAllocSize)
               : nullptr;
}

bool Platform::FileExists(const char* folder, const char* filename) const noexcept
{
    String<MaxFilenameLength> fullPath;
    return MassStorage::CombineName(fullPath.GetRef(), folder, filename) &&
           MassStorage::FileExists(fullPath.c_str());
}

GCodeResult Platform::ConfigureLogging(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
    if (gb.Seen('S'))
    {
        return gb.GetUIValue() == 0 ? GCodeResult::ok : GCodeResult::warningNotSupported;
    }
    reply.copy("Event logging is disabled");
    return GCodeResult::ok;
}

GCodeResult Platform::ConfigurePort(GCodeBuffer& gb, const StringRef& reply) THROWS(GCodeException)
{
    char kind = 0;
    for (const char c : std::string_view("DEFHJPRS"))
    {
        if (!gb.Seen(c)) continue;
        if (kind != 0)
        {
            reply.copy("Exactly one of DEFHJPRS must be given");
            return GCodeResult::error;
        }
        kind = c;
    }
    switch (kind)
    {
    case 'H': return reprap.GetHeat().ConfigureHeater(gb, reply);
    case 'F': return reprap.GetFansManager().ConfigureFanPort(gb, reply);
    case 0:
        reply.copy("Exactly one of DEFHJPRS must be given");
        return GCodeResult::error;
    default: return GCodeResult::warningNotSupported;
    }
}

GCodeResult Platform::ConfigureDirectory(String<MaxFilenameLength>& target,
                                         const char* dir, const StringRef& reply) noexcept
{
    const char* frag = (dir != nullptr) ? dir : "";
    const bool isRelative =
        frag[0] != '/' &&
        (std::strlen(frag) < 2 || !std::isdigit(static_cast<unsigned char>(frag[0])) || frag[1] != ':');

    String<MaxFilenameLength> newDir;
    bool err = false;
    if (isRelative && !target.IsEmpty())
    {
        err = newDir.copy(target.c_str());
        if (!err && !newDir.EndsWith('/')) err = newDir.cat('/');
    }
    if (!err) err = newDir.cat(frag);
    if (!err && !newDir.EndsWith('/')) err = newDir.cat('/');
    if (err)
    {
        reply.copy("Path name too long");
        return GCodeResult::error;
    }
    if (!MassStorage::DirectoryExists(newDir.c_str()))
    {
        reply.printf("Path \"%s\" not found", newDir.c_str());
        return GCodeResult::error;
    }
    if (!target.Equals(newDir.c_str()) && !target.copy(newDir.c_str()))
    {
        reprap.DirectoriesUpdated();
    }
    return GCodeResult::ok;
}

GCodeResult Platform::SetSysDir(const char* _ecv_array dir, const StringRef& reply) noexcept
{
    return ConfigureDirectory(sysDir, dir, reply);
}

GCodeResult Platform::SetWebDir(const char* _ecv_array dir, const StringRef& reply) noexcept
{
    return ConfigureDirectory(webDir, dir, reply);
}

void Platform::MessageV(MessageType type, const char* fmt, va_list vargs) noexcept
{
    char buffer[512];
    SafeVsnprintf(buffer, sizeof(buffer), fmt, vargs);
    Message(type, buffer);
}

void Platform::MessageF(MessageType type, const char* fmt, ...) noexcept
{
    va_list vargs;
    va_start(vargs, fmt);
    MessageV(type, fmt, vargs);
    va_end(vargs);
}

void Platform::MessageF(const GCodeBuffer*, MessageType type, const char* fmt, ...) noexcept
{
    va_list vargs;
    va_start(vargs, fmt);
    MessageV(type, fmt, vargs);
    va_end(vargs);
}

void Platform::Message(MessageType type, const char* message) noexcept
{
    if (message == nullptr) return;
    std::lock_guard<std::mutex> lock(logMutex);
    WriteLine(type, message);
}

void Platform::Message(MessageType type, OutputBuffer* buffer) noexcept
{
    if (buffer == nullptr) return;
    std::string combined;
    combined.reserve(FormatStringLength);
    for (const OutputBuffer* cur = buffer; cur != nullptr; cur = cur->Next())
    {
        combined.append(cur->Data(), cur->DataLength());
    }
    Message(type, combined.c_str());
}

constexpr ObjectModelTableEntry Platform::objectModelTable[] = {};
constexpr uint8_t Platform::objectModelTableDescriptor[] = {0};
constexpr ObjectModelArrayTableEntry Platform::objectModelArrayTable[] = {};

DEFINE_GET_OBJECT_MODEL_TABLE(Platform)

const ObjectModelArrayTableEntry* _ecv_null
Platform::GetObjectModelArrayEntry(unsigned int) const noexcept
{
    return nullptr;
}
