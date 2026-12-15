#pragma once

#include "FreeRTOS.h"

using TaskHandle_t = void*;
using TaskFunction_t = void (*)(void*);

constexpr UBaseType_t tskDEFAULT_INDEX_TO_NOTIFY = 0;

enum eNotifyAction
{
    eNoAction = 0,
    eSetBits,
    eIncrement,
    eSetValueWithOverwrite,
    eSetValueWithoutOverwrite
};

TaskHandle_t xTaskCreateStatic(TaskFunction_t function, const char* name,
                               uint32_t stackDepth, void* parameters,
                               UBaseType_t priority, StackType_t* stackBuffer,
                               StaticTask_t* taskBuffer) noexcept;
void vTaskDelete(TaskHandle_t handle) noexcept;
BaseType_t xTaskGenericNotify(TaskHandle_t handle, UBaseType_t index, uint32_t value,
                              eNotifyAction action, uint32_t* previousValue) noexcept;
BaseType_t xTaskGenericNotifyFromISR(TaskHandle_t handle, UBaseType_t index, uint32_t value,
                                     eNotifyAction action, uint32_t* previousValue,
                                     BaseType_t* higherPriorityTaskWoken) noexcept;
uint32_t ulTaskGenericNotifyTake(UBaseType_t index, BaseType_t clearCountOnExit,
                                 TickType_t ticksToWait) noexcept;
inline const StackType_t* pxTaskGetLastStackTop(TaskHandle_t) noexcept { return nullptr; }

#define xTaskNotifyGiveIndexed(handle, index) \
    xTaskGenericNotify((handle), (index), 0, eIncrement, nullptr)
#define vTaskNotifyGiveIndexedFromISR(handle, index, higherPriorityTaskWoken) \
    xTaskGenericNotifyFromISR((handle), (index), 0, eIncrement, nullptr, (higherPriorityTaskWoken))
#define ulTaskNotifyTakeIndexed(index, clearCountOnExit, ticksToWait) \
    ulTaskGenericNotifyTake((index), (clearCountOnExit), (ticksToWait))
