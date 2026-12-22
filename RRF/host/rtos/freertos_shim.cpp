#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstring>
#include <memory>
#include <mutex>
#include <pthread.h>
#include <string>
#include <thread>
#include <vector>

#include <FreeRTOS.h>
#include <HostIdle.h>
#include <RTOSIface/RTOSIface.h>
#include <task.h>
#include "host_rtos.h"

extern bool HostNetworkWaitForActivity(int timeoutMs) noexcept;

namespace
{
constexpr TickType_t TicksPerSecond = 750000;

struct TaskControlBlock
{
    TaskFunction_t entry{nullptr};
    void* parameters{nullptr};
    std::string name;
    TaskBase* taskBase{nullptr};
    std::thread nativeThread;
    std::mutex notifyMutex;
    std::condition_variable notifyCv;
    uint32_t notifyValue{0};
    bool notified{false};
};

thread_local TaskControlBlock* currentTask = nullptr;
std::mutex tasksMutex;
std::vector<std::unique_ptr<TaskControlBlock>> allTasks;
std::recursive_mutex globalCriticalMutex;

std::chrono::milliseconds ToDuration(TickType_t ticks) noexcept
{
    if (!HostIdle::IsServerIdle()) return std::chrono::milliseconds(0);
    if (ticks == portMAX_DELAY) return std::chrono::milliseconds::max();
    const auto ms = static_cast<int64_t>(ticks * 1000ull / TicksPerSecond);
    return std::chrono::milliseconds(ms <= 0 ? 1 : ms);
}

void RemoveTask(TaskControlBlock* tcb) noexcept
{
    std::lock_guard<std::mutex> lock(tasksMutex);
    auto it = std::find_if(allTasks.begin(), allTasks.end(),
                           [tcb](const auto& p) noexcept { return p.get() == tcb; });
    if (it != allTasks.end()) allTasks.erase(it);
}

BaseType_t NotifyInternal(TaskControlBlock* tcb, uint32_t value, ::eNotifyAction action,
                          uint32_t* previousValue) noexcept
{
    if (tcb == nullptr) return pdFAIL;
    {
        std::lock_guard<std::mutex> lock(tcb->notifyMutex);
        if (previousValue != nullptr) *previousValue = tcb->notifyValue;
        switch (action)
        {
            case ::eSetBits: tcb->notifyValue |= value; break;
            case ::eIncrement: ++tcb->notifyValue; break;
            case ::eSetValueWithOverwrite: tcb->notifyValue = value; break;
            case ::eSetValueWithoutOverwrite:
                if (tcb->notified) return pdFAIL;
                tcb->notifyValue = value;
                break;
            case ::eNoAction:
            default: break;
        }
        tcb->notified = true;
    }
    tcb->notifyCv.notify_one();
    return pdPASS;
}
}  // namespace

TaskHandle_t xTaskCreateStatic(TaskFunction_t function, const char* name,
                               uint32_t stackDepth, void* parameters,
                               UBaseType_t, StackType_t* stackBuffer,
                               StaticTask_t* taskBuffer) noexcept
{
    if (function == nullptr) return nullptr;

    auto task = std::make_unique<TaskControlBlock>();
    TaskControlBlock* raw = task.get();
    raw->entry = function;
    raw->parameters = parameters;
    raw->name = (name != nullptr) ? name : "";
    if (taskBuffer != nullptr)
    {
        raw->taskBase = reinterpret_cast<TaskBase*>(taskBuffer->hostContext);
    }

    {
        std::lock_guard<std::mutex> lock(tasksMutex);
        allTasks.emplace_back(std::move(task));
    }

    if (raw->taskBase != nullptr)
    {
        raw->taskBase->AttachHostHandle(static_cast<TaskHandle_t>(raw), stackBuffer, stackDepth);
    }

    raw->nativeThread = std::thread(
        [raw]()
        {
            currentTask = raw;
            if (!raw->name.empty())
            {
                std::array<char, 16> buf{};
                std::memcpy(buf.data(), raw->name.data(), std::min(raw->name.size(), buf.size() - 1));
                pthread_setname_np(pthread_self(), buf.data());
            }
            raw->entry(raw->parameters);
            currentTask = nullptr;
            RemoveTask(raw);
        });
    raw->nativeThread.detach();
    return static_cast<TaskHandle_t>(raw);
}

void vTaskDelete(TaskHandle_t) noexcept {}

BaseType_t xTaskGenericNotify(TaskHandle_t handle, UBaseType_t, uint32_t value,
                              ::eNotifyAction action, uint32_t* previousValue) noexcept
{
    return NotifyInternal(static_cast<TaskControlBlock*>(handle), value, action, previousValue);
}

BaseType_t xTaskGenericNotifyFromISR(TaskHandle_t handle, UBaseType_t, uint32_t value,
                                     ::eNotifyAction action, uint32_t* previousValue,
                                     BaseType_t* higherPriorityTaskWoken) noexcept
{
    if (higherPriorityTaskWoken != nullptr) *higherPriorityTaskWoken = pdFALSE;
    return NotifyInternal(static_cast<TaskControlBlock*>(handle), value, action, previousValue);
}

uint32_t ulTaskGenericNotifyTake(UBaseType_t, BaseType_t clearCountOnExit,
                                 TickType_t ticksToWait) noexcept
{
    TaskControlBlock* tcb = currentTask;
    if (tcb == nullptr) return 0;

    std::unique_lock<std::mutex> lock(tcb->notifyMutex);
    auto hasValue = [tcb]() noexcept { return tcb->notifyValue != 0; };
    if (!hasValue())
    {
        if (ticksToWait == 0 || !HostIdle::IsServerIdle()) return 0;
        const auto duration = ToDuration(ticksToWait);
        if (duration == std::chrono::milliseconds::max()) tcb->notifyCv.wait(lock, hasValue);
        else if (!tcb->notifyCv.wait_for(lock, duration, hasValue)) return 0;
    }

    const uint32_t ret = tcb->notifyValue;
    tcb->notifyValue = (clearCountOnExit != pdFALSE) ? 0 : (tcb->notifyValue ? tcb->notifyValue - 1 : 0);
    tcb->notified = false;
    return ret;
}

namespace HostRTOS
{
void EnterCritical() noexcept { globalCriticalMutex.lock(); }
void ExitCritical() noexcept { globalCriticalMutex.unlock(); }

void Yield() noexcept
{
    if (!HostIdle::IsServerMode()) return;
    if (HostIdle::IsServerIdle())
    {
        if (currentTask != nullptr && currentTask->name == "NETWORK")
        {
            (void)HostNetworkWaitForActivity(5);
        }
        else
        {
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    else
    {
        std::this_thread::yield();
    }
}

TaskBase* GetCurrentTaskBase() noexcept
{
    return (currentTask != nullptr) ? currentTask->taskBase : nullptr;
}
}  // namespace HostRTOS

// Host tasks run on pthread stacks, not the buffers supplied to xTaskCreateStatic.
const uint32_t* TaskBase::GetCurrentTaskStackBase() noexcept
{
    static thread_local const auto base = [] {
        pthread_attr_t attr;
        void* address = nullptr;
        size_t size;
        if (pthread_getattr_np(pthread_self(), &attr) == 0)
        {
            pthread_attr_getstack(&attr, &address, &size);
            pthread_attr_destroy(&attr);
        }
        return static_cast<const uint32_t*>(address);
    }();
    return base;
}
