#pragma once

#include <cstdint>

namespace ztr::hybrid {

// Pure-virtual monotonic millisecond clock HAL interface.
// Target STM32H7 peripheral: TIM2 / SysTick 1 kHz timebase.
class IClock {
 public:
  virtual ~IClock() = default;

  virtual uint32_t millis() const = 0;
};

}  // namespace ztr::hybrid
