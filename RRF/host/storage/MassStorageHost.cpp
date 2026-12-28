#include <Storage/MassStorage.h>

#include <Storage/CRC32.h>
#include <cctype>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace fs = std::filesystem;

namespace
{
fs::path providedFile;
MassStorage::FileProvider fileProvider = nullptr;

fs::path& RootPath() noexcept
{
    static fs::path root = fs::absolute("host/vsd");
    return root;
}

std::string& RootString() noexcept
{
    static std::string rootString = RootPath().string();
    return rootString;
}

std::mutex& FilesMutex() noexcept
{
    static std::mutex mtx;
    return mtx;
}

std::vector<std::unique_ptr<FileStore>>& OpenFiles() noexcept
{
    static std::vector<std::unique_ptr<FileStore>> files;
    return files;
}

std::optional<fs::path>& ConfigOverridePath() noexcept
{
    static std::optional<fs::path> overridePath;
    return overridePath;
}

bool IsSysConfigPath(const fs::path& candidate) noexcept
{
    return candidate.lexically_normal() == (RootPath() / "sys/config.g").lexically_normal();
}

bool PathWithinRoot(const fs::path& candidate) noexcept
{
    auto candIt = candidate.begin();
    for (auto rootIt = RootPath().begin(); rootIt != RootPath().end(); ++rootIt, ++candIt)
    {
        if (candIt == candidate.end() || *candIt != *rootIt) return false;
    }
    return true;
}

struct DirectoryIteratorState
{
    fs::directory_iterator iter;
    fs::directory_iterator end;
    bool active{false};
};

DirectoryIteratorState& DirState() noexcept
{
    static DirectoryIteratorState state;
    return state;
}

bool ResolvePath(const char* rrfPath, fs::path& resolved) noexcept
{
    const fs::path& root = RootPath();
    if (!rrfPath || rrfPath[0] == '\0') { resolved = root; return true; }

    fs::path candidate(rrfPath);
    if (candidate.is_absolute())
    {
        candidate = candidate.lexically_normal();
        if (!PathWithinRoot(candidate)) return false;
        resolved = candidate;
        return true;
    }

    std::string path(rrfPath);
    for (char& c : path) if (c == '\\') c = '/';
    if (path.size() >= 3 && std::isdigit(static_cast<unsigned char>(path[0])) &&
        path[1] == ':' && path[2] == '/')
    {
        if (path[0] != '0') return false;
        path.erase(0, 3);
    }
    while (!path.empty() && path.front() == '/') path.erase(path.begin());

    fs::path normalised = (root / fs::path(path)).lexically_normal();
    if (!PathWithinRoot(normalised)) return false;
    resolved = normalised;
    return true;
}

bool EnsureParentPath(const fs::path& p) noexcept
{
    std::error_code ec;
    fs::create_directories(p.parent_path(), ec);
    return !ec;
}

time_t ToTimeT(const fs::file_time_type& ft) noexcept
{
    using namespace std::chrono;
    const auto sctp = time_point_cast<system_clock::duration>(
        ft - fs::file_time_type::clock::now() + system_clock::now());
    return system_clock::to_time_t(sctp);
}

void FillFileInfo(const fs::directory_entry& entry, FileInfo& info) noexcept
{
    info.fileName.copy(entry.path().filename().string().c_str());
    info.isDirectory = entry.is_directory();
    std::error_code ec;
    info.size = entry.is_directory() ? 0 : static_cast<uint32_t>(entry.file_size(ec));
    if (ec) info.size = 0;
    info.lastModified = ToTimeT(entry.last_write_time(ec));
}

FileStore* GetFreeFileStore() noexcept
{
    auto& files = OpenFiles();
    for (auto& file : files) if (file->IsFree()) return file.get();
    files.emplace_back(std::make_unique<FileStore>());
    return files.back().get();
}

bool EnsureRootSubdirs() noexcept
{
    std::error_code ec;
    for (const char* sub : {"sys", "gcodes", "firmware"})
    {
        fs::create_directories(RootPath() / sub, ec);
        if (ec) return false;
    }
    return true;
}
}  // namespace

void MassStorage::SetHostRoot(const std::string& absolutePath) noexcept
{
    std::lock_guard<std::mutex> lock(FilesMutex());
    fileProvider = nullptr;
    RootPath() = fs::absolute(absolutePath);
    RootString() = RootPath().string();
    EnsureRootSubdirs();
}

void MassStorage::SetFileProvider(const char* relativePath, FileProvider prepare) noexcept
{
    std::lock_guard<std::mutex> lock(FilesMutex());
    fileProvider = ResolvePath(relativePath, providedFile) ? prepare : nullptr;
}

void MassStorage::SetSysConfigOverride(const std::string& absolutePath) noexcept
{
    std::lock_guard<std::mutex> lock(FilesMutex());
    if (absolutePath.empty()) { ConfigOverridePath().reset(); return; }
    std::error_code ec;
    fs::path resolved = fs::absolute(absolutePath, ec);
    ConfigOverridePath() = (ec ? fs::path(absolutePath) : resolved).lexically_normal();
}

void MassStorage::ClearSysConfigOverride() noexcept
{
    std::lock_guard<std::mutex> lock(FilesMutex());
    ConfigOverridePath().reset();
}

bool MassStorage::CombineName(const StringRef& outbuf, const char* directory,
                              const char* fileName) noexcept
{
    fs::path base;
    if (!ResolvePath(directory, base)) return false;
    outbuf.copy((base / (fileName ? fileName : "")).lexically_normal().string().c_str());
    return true;
}

void MassStorage::Init() noexcept
{
    std::lock_guard<std::mutex> lock(FilesMutex());
    EnsureRootSubdirs();
}

FileStore* MassStorage::OpenFile(const char* filePath, OpenMode mode,
                                 uint32_t preAllocSize) noexcept
{
    std::unique_lock<std::mutex> lock(FilesMutex());
    fs::path hostPath;
    if (!ResolvePath(filePath, hostPath)) return nullptr;

    if (mode == OpenMode::read && fileProvider && hostPath == providedFile)
    {
        const auto prepare = fileProvider;
        lock.unlock();
        if (!prepare()) return nullptr;
        lock.lock();
    }

    if (mode == OpenMode::read)
    {
        if (const auto& overridePath = ConfigOverridePath(); overridePath && IsSysConfigPath(hostPath))
        {
            hostPath = *overridePath;
        }
    }
    else if (!EnsureParentPath(hostPath))
    {
        return nullptr;
    }

    FileStore* store = GetFreeFileStore();
    return (store != nullptr && store->Open(hostPath.string().c_str(), mode, preAllocSize))
               ? store
               : nullptr;
}

FileStore* MassStorage::DuplicateOpenHandle(const FileStore* f) noexcept
{
    if (f == nullptr || !f->IsOpen()) return nullptr;
    std::lock_guard<std::mutex> lock(FilesMutex());
    FileStore* store = GetFreeFileStore();
    return (store != nullptr && store->CopyFrom(f)) ? store : nullptr;
}

bool MassStorage::FileExists(const char* filePath) noexcept
{
    fs::path hostPath;
    if (!ResolvePath(filePath, hostPath)) return false;
    if (const auto& overridePath = ConfigOverridePath(); overridePath && IsSysConfigPath(hostPath))
    {
        std::error_code ec;
        return fs::exists(*overridePath, ec) && !ec;
    }
    return fs::exists(hostPath);
}

void MassStorage::CloseAllFiles() noexcept
{
    std::lock_guard<std::mutex> lock(FilesMutex());
    for (auto& file : OpenFiles()) file->ForceClose();
}

void MassStorage::Spin() noexcept {}
size_t MassStorage::GetNumVolumes() noexcept { return 1; }

bool MassStorage::Delete(const StringRef& filePath, ErrorMessageMode, bool recursive) noexcept
{
    fs::path hostPath;
    if (!ResolvePath(filePath.c_str(), hostPath)) return false;
    std::error_code ec;
    if (recursive) fs::remove_all(hostPath, ec);
    else fs::remove(hostPath, ec);
    return !ec;
}

bool MassStorage::DirectoryExists(const char* path) noexcept
{
    fs::path hostPath;
    return ResolvePath(path, hostPath) && fs::is_directory(hostPath);
}

bool MassStorage::FindFirst(const char* directory, FileInfo& file_info) noexcept
{
    auto& state = DirState();
    fs::path hostPath;
    if (!ResolvePath(directory, hostPath)) { state.active = false; return false; }

    std::error_code ec;
    state.iter = fs::directory_iterator(hostPath, ec);
    state.end = fs::directory_iterator();
    state.active = !ec && state.iter != state.end;
    if (!state.active) return false;
    FillFileInfo(*state.iter, file_info);
    return true;
}

bool MassStorage::FindNext(FileInfo& file_info) noexcept
{
    auto& state = DirState();
    if (!state.active) return false;
    if (++state.iter == state.end) { state.active = false; return false; }
    FillFileInfo(*state.iter, file_info);
    return true;
}

void MassStorage::AbandonFindNext() noexcept { DirState().active = false; }

GCodeResult MassStorage::GetFileInfo(const char* filePath, GCodeFileInfo& info,
                                     bool quitEarly, GlobalVariables*) noexcept
{
    info.Init();
    fs::path hostPath;
    if (!ResolvePath(filePath, hostPath) || !fs::exists(hostPath)) return GCodeResult::warning;

    std::error_code ec;
    info.fileSize = static_cast<FilePosition>(fs::file_size(hostPath, ec));
    if (ec) return GCodeResult::warning;

    info.lastModifiedTime = ToTimeT(fs::last_write_time(hostPath, ec));
    info.isValid = true;
    info.incomplete = false;
    info.generatedBy.copy("RRF host");

    if (!quitEarly)
    {
        if (std::ifstream in(hostPath, std::ios::binary); in)
        {
            std::vector<char> buffer(8192);
            CRC32 crc;
            while (in.read(buffer.data(), static_cast<std::streamsize>(buffer.size())) || in.gcount() > 0)
            {
                crc.Update(buffer.data(), static_cast<size_t>(in.gcount()));
            }
            info.generatedBy.catf(" crc:%08X", crc.Get());
        }
    }
    return GCodeResult::ok;
}

GCodeResult MassStorage::Mount(size_t, const StringRef& reply, bool reportSuccess) noexcept
{
    if (!EnsureRootSubdirs())
    {
        if (reportSuccess) reply.cat("Failed to prepare host VSD");
        return GCodeResult::error;
    }
    if (reportSuccess) reply.cat("Virtual SD mounted");
    return GCodeResult::ok;
}

GCodeResult MassStorage::Unmount(size_t, const StringRef& reply) noexcept
{
    reply.cat("Virtual SD unmounted");
    return GCodeResult::ok;
}

void MassStorage::Diagnostics(const StringRef& reply) noexcept
{
    reply.catf("Host VSD root: %s", RootString().c_str());
}

bool MassStorage::EnsurePath(const char* filePath, bool) noexcept
{
    fs::path hostPath;
    return ResolvePath(filePath, hostPath) && EnsureParentPath(hostPath);
}

bool MassStorage::MakeDirectory(const char* directory, bool) noexcept
{
    fs::path hostPath;
    if (!ResolvePath(directory, hostPath)) return false;
    std::error_code ec;
    fs::create_directories(hostPath, ec);
    return !ec;
}

bool MassStorage::Rename(const char* oldFilePath, const char* newFilePath,
                         bool deleteExisting, bool) noexcept
{
    fs::path oldPath, newPath;
    if (!ResolvePath(oldFilePath, oldPath) || !ResolvePath(newFilePath, newPath)) return false;
    std::error_code ec;
    if (deleteExisting && fs::exists(newPath))
    {
        fs::remove(newPath, ec);
        if (ec) return false;
    }
    fs::rename(oldPath, newPath, ec);
    return !ec;
}

bool MassStorage::SetLastModifiedTime(const char* file, time_t t) noexcept
{
    fs::path hostPath;
    if (!ResolvePath(file, hostPath)) return false;
    std::error_code ec;
    const auto ftime = fs::file_time_type::clock::now() +
                       (std::chrono::system_clock::from_time_t(t) - std::chrono::system_clock::now());
    fs::last_write_time(hostPath, ftime, ec);
    return !ec;
}

bool MassStorage::CheckDriveMounted(const char*) noexcept { return true; }

void MassStorage::RecordSimulationTime(const char* printingFilePath, uint32_t simSeconds) noexcept
{
    fs::path hostPath;
    if (!ResolvePath(printingFilePath, hostPath)) return;
    if (std::ofstream out(hostPath, std::ios::app); out)
    {
        out << "\n; Simulated printing time (s): " << simSeconds << '\n';
    }
}

uint16_t MassStorage::GetVolumeSeq(unsigned int) noexcept { return 1; }

MassStorage::InfoResult MassStorage::GetCardInfo(size_t, SdCardReturnedInfo& returnedInfo) noexcept
{
    std::error_code ec;
    const auto capacity = fs::space(RootPath(), ec);
    if (ec) return InfoResult::noCard;
    returnedInfo = {capacity.capacity, capacity.capacity, capacity.available, 4096, 0};
    return InfoResult::ok;
}

const ObjectModel* MassStorage::GetVolume(size_t) noexcept { return nullptr; }
