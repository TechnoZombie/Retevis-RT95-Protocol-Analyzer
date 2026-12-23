#pragma once

#include <Arduino.h>

namespace rt95::config {

inline constexpr gpio_num_t CaptureGpio = GPIO_NUM_4;
inline constexpr uint32_t RmtResolutionHz = 1000000;
inline constexpr uint32_t MinPulseNs = 1000;
inline constexpr uint32_t MaxIdleNs = 2000000;

inline constexpr size_t SymbolBufferSize = 128;
inline constexpr size_t CaptureBufferCount = 4;
inline constexpr uint32_t DefaultCaptureMs = 5000;
inline constexpr uint32_t DisplayUpdateMs = 250;
inline constexpr uint32_t PrgHoldMs = 2000;

inline constexpr int OledSda = 17;
inline constexpr int OledScl = 18;
inline constexpr int OledRst = 21;
inline constexpr gpio_num_t VextControlGpio = GPIO_NUM_36;
inline constexpr gpio_num_t PrgGpio = GPIO_NUM_0;

} // namespace rt95::config