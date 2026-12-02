#pragma once

#include "hal/types.hpp"

namespace ztr::hybrid {

// Pure-virtual CAN bus HAL interface.
// Target STM32H7 peripheral: FDCAN1 / FDCAN2 configured for 29-bit extended SAE J1939 frames.
class ICanBus {
 public:
  virtual ~ICanBus() = default;

  virtual bool send(const CanFrame& frame) = 0;
  virtual bool receive(CanFrame& out_frame) = 0;
};

}  // namespace ztr::hybrid
