#pragma once

#include <ecv_duet3d.h>

#ifdef RRF_HOST_BUILD
#include <Config/Features_Host.h>
#endif

#include <algorithm>
#include <cctype>
#include <cinttypes>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>

#include "CoreTypes.h"

#ifdef RRF_HOST_BUILD
#include <HostTiming.h>
#endif

#ifndef SAMC21
#define SAMC21 0
#endif
#ifndef SAM3XA
#define SAM3XA 0
#endif
#ifndef SAM4E
#define SAM4E 0
#endif
#ifndef SAM4S
#define SAM4S 0
#endif
#ifndef SAME5x
#define SAME5x 0
#endif
#ifndef SAME70
#define SAME70 0
#endif
#ifndef RP2040
#define RP2040 0
#endif
#ifndef STM32
#define STM32 0
#endif
#ifndef CORE_USES_TINYUSB
#define CORE_USES_TINYUSB 0
#endif
#ifndef SUPPORT_SDHC
#define SUPPORT_SDHC 0
#endif
#ifndef SUPPORT_USB
#define SUPPORT_USB 0
#endif
#ifndef SUPPORT_CAN
#define SUPPORT_CAN 1
#endif
#ifndef likely
#define likely(x) (x)
#endif
#ifndef unlikely
#define unlikely(x) (x)
#endif

using coreIrqflags_t = uint32_t;
using irqflags_t = coreIrqflags_t;

enum PinMode : int
{
    PIN_MODE_NOT_CONFIGURED = -1,
    INPUT = 0,
    INPUT_PULLUP,
    INPUT_PULLDOWN,
    OUTPUT_LOW,
    OUTPUT_HIGH,
    AIN,
    OUTPUT_PWM_LOW,
    OUTPUT_PWM_HIGH
};

constexpr uint32_t SystemCoreClockFreq = 96'000'000;
constexpr uint32_t IRAM_ADDR = 0;
constexpr uint32_t IRAM_SIZE = 0;
constexpr uint32_t IFLASH_SIZE = 16 * 1024 * 1024;

#ifndef __FP16_TYPE_DEFINED
#define __FP16_TYPE_DEFINED
using __fp16 = float;
#endif

extern "C" void AppInit() noexcept;
extern "C" void AppMain() noexcept;

struct CoreDebug_Type { uint32_t DEMCR = 0; };
struct DWT_Type { uint32_t COMP0 = 0, MASK0 = 0, FUNCTION0 = 0; };
struct SysTick_Type { uint32_t CTRL{0}, LOAD{0}, VAL{0}; };
struct SCB_Type { uint32_t CCR{0}, VTOR{0}; };

inline CoreDebug_Type CoreDebugStorage{};
inline CoreDebug_Type* const CoreDebug = &CoreDebugStorage;
inline DWT_Type DWTStorage{};
inline DWT_Type* const DWT = &DWTStorage;
inline SysTick_Type SysTickStorage{};
inline SysTick_Type* const SysTick = &SysTickStorage;
inline SCB_Type SCBStorage{};
inline SCB_Type* const SCB = &SCBStorage;

constexpr uint32_t CoreDebug_DEMCR_TRCENA_Msk = 0;
constexpr uint32_t CoreDebug_DEMCR_MON_EN_Msk = 0;

inline uint32_t millis() noexcept { return HostTiming::Millis(); }
inline uint64_t millis64() noexcept { return HostTiming::Millis64(); }
inline void delay(uint32_t value) noexcept { HostTiming::DelayMilliseconds(value); }
inline void delayMicroseconds(uint32_t) noexcept {}

inline coreIrqflags_t IrqSave() noexcept { return 0; }
inline void IrqRestore(coreIrqflags_t) noexcept {}
inline void IrqDisable() noexcept {}
inline void IrqEnable() noexcept {}
inline uint32_t __get_BASEPRI() noexcept { return 0; }
inline bool inInterrupt() noexcept { return false; }
inline void __DMB() noexcept {}
inline void __DSB() noexcept {}
inline const uint32_t* GetStackPointer() noexcept { return static_cast<const uint32_t*>(__builtin_frame_address(0)); }
inline void NVIC_SetPriority(int, uint32_t) noexcept {}
inline void NVIC_EnableIRQ(int) noexcept {}
inline void NVIC_ClearPendingIRQ(int) noexcept {}

inline void memcpyu32(uint32_t* dst, const uint32_t* src, size_t n) noexcept
{
    if (dst && src && n) std::memcpy(dst, src, n * sizeof(uint32_t));
}
inline void memmoveu32(uint32_t* dst, const uint32_t* src, size_t n) noexcept
{
    if (dst && src && n) std::memmove(dst, src, n * sizeof(uint32_t));
}
inline void memsetf(float* dst, float val, size_t n) noexcept
{
    if (dst && n) std::fill_n(dst, n, val);
}
inline void memseti32(int32_t* dst, int32_t val, size_t n) noexcept
{
    if (dst && n) std::fill_n(dst, n, val);
}

inline bool isDigit(char c) noexcept { return std::isdigit(static_cast<unsigned char>(c)) != 0; }
inline bool isAlpha(char c) noexcept { return std::isalpha(static_cast<unsigned char>(c)) != 0; }
inline bool isAlnum(char c) noexcept { return std::isalnum(static_cast<unsigned char>(c)) != 0; }
inline long random(long limit) noexcept { return limit <= 0 ? 0 : static_cast<long>(std::rand() % limit); }

constexpr uint32_t NvicPriorityDMA = 0;
constexpr uint32_t NvicPriorityPins = 0;
constexpr uint32_t NvicPriorityUSB = 0;
constexpr uint32_t NvicPriorityCan = 0;
constexpr uint32_t NvicPriorityHSMCI = 0;
constexpr uint32_t NvicPriorityWatchdog = 0;
constexpr uint32_t NvicPriorityStep = 0;
