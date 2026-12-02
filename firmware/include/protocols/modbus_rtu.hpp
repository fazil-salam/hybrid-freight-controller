#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include "hal/types.hpp"

namespace ztr::hybrid::modbus {

inline constexpr uint8_t kDefaultSlaveAddress = 0x01U;

// Function Codes
inline constexpr uint8_t kFcReadHoldingRegisters = 0x03U;
inline constexpr uint8_t kFcReadInputRegisters = 0x04U;
inline constexpr uint8_t kFcWriteSingleRegister = 0x06U;

// Exception Codes
inline constexpr uint8_t kExIllegalFunction = 0x01U;
inline constexpr uint8_t kExIllegalDataAddress = 0x02U;
inline constexpr uint8_t kExIllegalDataValue = 0x03U;

// Holding Registers (R/W: FC 0x03 / 0x06)
inline constexpr uint16_t kRegHoldingBase = 0x0000U;
inline constexpr uint16_t kRegLpfTauMs = 0x0000U;               // 500..5000 ms (default 3000)
inline constexpr uint16_t kRegMaxRampRateKwPerSec = 0x0001U;    // 100..2000 kW/s (default 450)
inline constexpr uint16_t kRegSelfChargeEnterSocX10 = 0x0002U;  // 150..250 (15.0%..25.0%, default 200)
inline constexpr size_t kNumHoldingRegisters = 3U;

// Input Registers (R/O: FC 0x04)
inline constexpr uint16_t kRegInputBase = 0x0010U;
inline constexpr uint16_t kRegSpeedMphX10 = 0x0010U;
inline constexpr uint16_t kRegSocPctX10 = 0x0011U;
inline constexpr uint16_t kRegDieselKw = 0x0012U;
inline constexpr uint16_t kRegBatteryKwOffset2000 = 0x0013U;
inline constexpr uint16_t kRegTractionKwOffset2000 = 0x0014U;
inline constexpr uint16_t kRegDieselRpm = 0x0015U;
inline constexpr uint16_t kRegControllerMode = 0x0016U;
inline constexpr uint16_t kRegFuelReductionPctX10 = 0x0017U;
inline constexpr size_t kNumInputRegisters = 8U;

struct RegisterBank {
  std::array<uint16_t, kNumHoldingRegisters> holding{3000U, 450U, 200U};
  std::array<uint16_t, kNumInputRegisters> input{};
};

uint16_t compute_crc16(const uint8_t* data, size_t len) noexcept;
bool verify_crc16(const uint8_t* frame, size_t len) noexcept;
void append_crc16(uint8_t* frame_buf, size_t payload_len) noexcept;

class ModbusRtuSlave {
 public:
  explicit ModbusRtuSlave(uint8_t slave_addr = kDefaultSlaveAddress) noexcept;

  uint8_t slave_address() const noexcept { return slave_addr_; }

  size_t process_request(const uint8_t* req,
                         size_t req_len,
                         uint8_t* resp_buf,
                         size_t max_resp_len) noexcept;

  RegisterBank& registers() noexcept { return regs_; }
  const RegisterBank& registers() const noexcept { return regs_; }

  uint16_t lpf_tau_ms() const noexcept { return regs_.holding[0]; }
  uint16_t max_ramp_kw_per_sec() const noexcept { return regs_.holding[1]; }
  uint16_t self_charge_enter_soc_x10() const noexcept { return regs_.holding[2]; }

  void set_input_register(uint16_t addr, uint16_t value) noexcept;
  uint16_t get_holding_register(uint16_t addr) const noexcept;
  uint16_t get_input_register(uint16_t addr) const noexcept;

  uint32_t crc_error_count() const noexcept { return crc_error_count_; }
  uint32_t valid_frame_count() const noexcept { return valid_frame_count_; }
  uint32_t exception_count() const noexcept { return exception_count_; }

 private:
  size_t build_exception(uint8_t fc, uint8_t ex_code, uint8_t* resp_buf, size_t max_len) noexcept;
  bool validate_holding_write(uint16_t addr, uint16_t val) const noexcept;

  uint8_t slave_addr_;
  RegisterBank regs_;
  uint32_t crc_error_count_ = 0U;
  uint32_t valid_frame_count_ = 0U;
  uint32_t exception_count_ = 0U;
};

}  // namespace ztr::hybrid::modbus
