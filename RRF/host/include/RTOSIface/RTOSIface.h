#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <mutex>

#include "FreeRTOS.h"
#include "task.h"

class TaskBase;
using TaskHandle = TaskBase*;

inline void EnableInterrupts() noexcept {}
inline void DisableInterrupts() noexcept {}

class Mutex
{
public:
    Mutex() noexcept = default;
    void Create(const char*) noexcept {}

    bool Take(uint32_t timeout = TimeoutUnlimited) noexcept
    {
        if (timeout == 0) return lock.try_lock();
        if (timeout == TimeoutUnlimited) { lock.lock(); return true; }
        return lock.try_lock_for(std::chrono::milliseconds(timeout));
    }
    bool Release() noexcept { lock.unlock(); return true; }
    TaskHandle GetHolder() const noexcept { return nullptr; }

    static constexpr uint32_t TimeoutUnlimited = 0xFFFFFFFFu;

private:
    std::recursive_timed_mutex lock;
};

class MutexLocker
{
public:
    explicit MutexLocker(Mutex* m, uint32_t timeout = Mutex::TimeoutUnlimited) noexcept
        : handle(m)
    {
        if (handle != nullptr) acquired = handle->Take(timeout);
    }
    explicit MutexLocker(Mutex& m, uint32_t timeout = Mutex::TimeoutUnlimited) noexcept
        : MutexLocker(&m, timeout) {}
    ~MutexLocker() { Release(); }

    void Release() noexcept
    {
        if (handle != nullptr && acquired)
        {
            handle->Release();
            acquired = false;
        }
    }
    bool ReAcquire(uint32_t timeout = Mutex::TimeoutUnlimited) noexcept
    {
        if (handle == nullptr || acquired) return true;
        acquired = handle->Take(timeout);
        return acquired;
    }
    bool IsAcquired() const noexcept { return acquired; }

private:
    Mutex* handle{nullptr};
    bool acquired{false};
};

class TaskBase
{
public:
    using TaskId = uint32_t;

    TaskId GetTaskId() const noexcept { return taskId; }
    TaskHandle_t GetFreeRTOSHandle() noexcept { return handle; }

    void AttachHostHandle(TaskHandle_t h, StackType_t* stackBasePtr, uint32_t stackSizeWords) noexcept
    {
        handle = h;
        stackPtr = stackBasePtr;
        stackWords = stackSizeWords;
        AddToList();
    }
    void AddToList() noexcept
    {
        running = true;
        if (taskId == 0)
        {
            static std::atomic<TaskId> counter{1};
            taskId = counter++;
        }
    }
    void TerminateAndUnlink() noexcept
    {
        if (handle != nullptr) { vTaskDelete(handle); handle = nullptr; }
        running = false;
    }

    TaskBase* GetNext() noexcept { return nullptr; }
    void Suspend() noexcept {}
    void Resume() noexcept {}
    void SetPriority(unsigned int) noexcept {}
    static unsigned int GetCurrentTaskPriority() noexcept { return 0; }
    static void SetCurrentTaskPriority(unsigned int) noexcept {}
    bool IsRunning() const noexcept { return running; }

    static void GiveFromISR(TaskBase* task, uint32_t index) noexcept
    {
        if (task != nullptr) vTaskNotifyGiveIndexedFromISR(task->handle, index, nullptr);
    }
    void GiveFromISR(uint32_t index) noexcept { GiveFromISR(this, index); }
    void Give(uint32_t index) noexcept { xTaskNotifyGiveIndexed(handle, index); }

    static bool TakeIndexed(uint32_t index, uint32_t timeout = TimeoutUnlimited) noexcept
    {
        return ulTaskNotifyTakeIndexed(index, pdTRUE, timeout) != 0;
    }
    static uint32_t ClearNotifyCount(TaskBase* task, uint32_t index) noexcept
    {
        return (task == nullptr) ? 0 : ulTaskGenericNotifyTake(index, pdTRUE, 0);
    }
    static uint32_t ClearCurrentTaskNotifyCount(uint32_t index) noexcept
    {
        return ulTaskGenericNotifyTake(index, pdTRUE, 0);
    }

    static TaskBase* GetCallerTaskHandle() noexcept { return HostRTOS::GetCurrentTaskBase(); }
    static TaskId GetCallerTaskId() noexcept
    {
        TaskBase* cur = HostRTOS::GetCurrentTaskBase();
        return (cur != nullptr) ? cur->GetTaskId() : 0;
    }
    static void Yield() noexcept { HostRTOS::Yield(); }
    static TaskBase* GetTaskList() noexcept { return nullptr; }
    static const uint32_t* GetCurrentTaskStackBase() noexcept
    {
        TaskBase* cur = HostRTOS::GetCurrentTaskBase();
        return (cur != nullptr && cur->stackPtr != nullptr)
                   ? reinterpret_cast<const uint32_t*>(cur->stackPtr)
                   : nullptr;
    }

    static constexpr uint32_t TimeoutUnlimited = 0xFFFFFFFFu;

private:
    TaskHandle_t handle{nullptr};
    StackType_t* stackPtr{nullptr};
    uint32_t stackWords{0};
    TaskId taskId{0};
    bool running{false};
};

template <unsigned int StackWords>
class Task : public TaskBase
{
public:
    void Create(TaskFunction_t fn, const char* name, void* params, unsigned int prio) noexcept
    {
        taskStorage.hostContext = this;
        (void)xTaskCreateStatic(fn, name, StackWords, params, static_cast<UBaseType_t>(prio),
                                reinterpret_cast<StackType_t*>(stack), &taskStorage);
    }
    StaticTask_t* GetTaskMemory() noexcept { return &taskStorage; }
    uint32_t* GetStackBase() noexcept { return stack; }
    uint32_t GetStackSize() const noexcept { return StackWords; }

private:
    uint32_t stack[StackWords]{};
    StaticTask_t taskStorage{};
};

namespace RTOSIface
{
inline TaskBase* GetCurrentTask() noexcept { return HostRTOS::GetCurrentTaskBase(); }
static inline thread_local unsigned int interruptCriticalSectionNesting = 0;
inline void EnterInterruptCriticalSection() noexcept { ++interruptCriticalSectionNesting; }
inline bool LeaveInterruptCriticalSection() noexcept
{
    if (interruptCriticalSectionNesting > 0) --interruptCriticalSectionNesting;
    return interruptCriticalSectionNesting == 0;
}
inline void EnterTaskCriticalSection() noexcept { taskENTER_CRITICAL(); }
inline bool LeaveTaskCriticalSection() noexcept { taskEXIT_CRITICAL(); return false; }
inline void Yield() noexcept { HostRTOS::Yield(); }
}  // namespace RTOSIface

class InterruptCriticalSectionLocker
{
public:
    InterruptCriticalSectionLocker() noexcept { RTOSIface::EnterInterruptCriticalSection(); }
    ~InterruptCriticalSectionLocker() noexcept { (void)RTOSIface::LeaveInterruptCriticalSection(); }
    InterruptCriticalSectionLocker(const InterruptCriticalSectionLocker&) = delete;
    InterruptCriticalSectionLocker& operator=(const InterruptCriticalSectionLocker&) = delete;
};

class TaskCriticalSectionLocker
{
public:
    TaskCriticalSectionLocker() noexcept { RTOSIface::EnterTaskCriticalSection(); }
    ~TaskCriticalSectionLocker() noexcept { RTOSIface::LeaveTaskCriticalSection(); }
    TaskCriticalSectionLocker(const TaskCriticalSectionLocker&) = delete;
    TaskCriticalSectionLocker& operator=(const TaskCriticalSectionLocker&) = delete;
};

class ConditionalTaskCriticalSectionLocker
{
public:
    explicit ConditionalTaskCriticalSectionLocker(bool doLock) noexcept : locked(doLock)
    {
        if (locked) RTOSIface::EnterTaskCriticalSection();
    }
    ~ConditionalTaskCriticalSectionLocker() noexcept
    {
        if (locked) RTOSIface::LeaveTaskCriticalSection();
    }

private:
    bool locked;
};

// No-op read/write lock and scoped pointer wrappers for host build.
class ReadWriteLock
{
public:
    void LockForReading() noexcept {}
    bool ConditionalLockForReading() noexcept { return true; }
    void ReleaseReader() noexcept {}
    void LockForWriting() noexcept {}
    bool ConditionalLockForWriting() noexcept { return true; }
    void ReleaseWriter() noexcept {}
    void DowngradeWriter() noexcept {}
    bool IsWriteLocked() const noexcept { return false; }
    void CheckHasWriteLock() noexcept {}
    void CheckHasReadLock() noexcept {}
    void CheckHasReadOrWriteLock() noexcept {}
};

class ReadLocker
{
public:
    explicit ReadLocker(ReadWriteLock&) noexcept {}
    explicit ReadLocker(ReadWriteLock*) noexcept {}
    ReadLocker(ReadLocker&&) noexcept = default;
};

class WriteLocker
{
public:
    explicit WriteLocker(ReadWriteLock&) noexcept {}
    explicit WriteLocker(ReadWriteLock*) noexcept {}
    WriteLocker(WriteLocker&&) noexcept = default;
    void Release() noexcept {}
    void Downgrade() noexcept {}
};

template <class T>
class WriteLockedPointer
{
public:
    WriteLockedPointer(ReadWriteLock&, T* ptr) noexcept : pointer(ptr) {}
    WriteLockedPointer(WriteLocker&, T* ptr) noexcept : pointer(ptr) {}
    WriteLockedPointer(std::nullptr_t, T* ptr) noexcept : pointer(ptr) {}
    WriteLockedPointer(WriteLockedPointer&& other) noexcept : pointer(other.pointer) { other.pointer = nullptr; }
    WriteLockedPointer& operator=(WriteLockedPointer&& other) noexcept
    {
        if (this != &other) { pointer = other.pointer; other.pointer = nullptr; }
        return *this;
    }

    T* operator->() const noexcept { return pointer; }
    T& operator*() const noexcept { return *pointer; }
    T* Get() const noexcept { return pointer; }
    explicit operator bool() const noexcept { return pointer != nullptr; }

private:
    T* pointer;
};

template <class T>
class ReadLockedPointer
{
public:
    ReadLockedPointer(ReadWriteLock&, T* ptr) noexcept : pointer(ptr) {}
    ReadLockedPointer(ReadLocker&, T* ptr) noexcept : pointer(ptr) {}
    ReadLockedPointer(std::nullptr_t, T* ptr) noexcept : pointer(ptr) {}
    ReadLockedPointer(ReadLockedPointer&& other) noexcept : pointer(other.pointer) { other.pointer = nullptr; }
    ReadLockedPointer& operator=(ReadLockedPointer&& other) noexcept
    {
        if (this != &other) { pointer = other.pointer; other.pointer = nullptr; }
        return *this;
    }

    bool IsNull() const noexcept { return pointer == nullptr; }
    bool IsNotNull() const noexcept { return pointer != nullptr; }
    T* operator->() const noexcept { return pointer; }
    T& operator*() const noexcept { return *pointer; }
    T* Ptr() const noexcept { return pointer; }
    void Release() noexcept { pointer = nullptr; }

private:
    T* pointer;
};
