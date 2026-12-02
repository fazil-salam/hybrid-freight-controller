#pragma once

#include <cstddef>
#include <cstdint>

namespace ztr::hybrid {

// Pure-virtual Modbus RTU serial transport HAL interface.
// Target STM32H7 peripheral: USART3 / RS-485 transceiver with DE/RE direction control.
class IModbusInterface {
 public:
  virtual ~IModbusInterface() = default;

  virtual size_t read_frame(uint8_t* out_buf, size_t max_len) = 0;
  virtual bool write_frame(const uint8_t* data, size_t len) = 0;
};

}  // namespace ztr::hybrid
