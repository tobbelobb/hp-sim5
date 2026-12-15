#pragma once

#include <GCodeResult.h>
#include <RTOSIface/RTOSIface.h>
#include <RepRapFirmware.h>

class GCodeBuffer;
class StringRef;

class FilamentMonitor
{
public:
    virtual ~FilamentMonitor() noexcept = default;
    FilamentMonitor(const FilamentMonitor&) = delete;
    FilamentMonitor& operator=(const FilamentMonitor&) = delete;

    static void InitStatic() noexcept {}
    static void Spin() noexcept {}
    static bool CheckDriveAssignments(const StringRef&) noexcept { return false; }
    static void Exit() noexcept {}
    static GCodeResult Configure(GCodeBuffer&, const StringRef&, unsigned int) noexcept
    {
        return GCodeResult::warningNotSupported;
    }
    static void AllDiagnostics(const StringRef&) noexcept {}
    static size_t GetNumMonitorsToReport() noexcept { return 0; }
    static FilamentMonitor* GetMonitorAlreadyLocked(size_t) noexcept { return nullptr; }

    static inline ReadWriteLock filamentMonitorsLock{};

protected:
    FilamentMonitor() noexcept = default;
};
