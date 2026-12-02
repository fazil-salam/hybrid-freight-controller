#include "protocols/modbus_rtu.hpp"

namespace ztr::hybrid::modbus {

namespace {

uint16_t read_u16_be(const uint8_t* p) noexcept {
  return static_cast<uint16_t>((static_cast<uint16_t>(p[0]) << 8U) | static_cast<uint16_t>(p[1]));
}

void write_u16_be(uint8_t* p, uint16_t v) noexcept {
  p[0] = static_cast<uint8_t>((v >> 8U) & 0xFFU);
  p[1] = static_cast<uint8_t>(v & 0xFFU);
}

}  // namespace

uint16_t compute_crc16(const uint8_t* data, size_t len) noexcept {
  uint16_t crc = 0xFFFFU;
  for (size_t i = 0U; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]);
    for (uint8_t bit = 0U; bit < 8U; ++bit) {
      if ((crc & 0x0001U) != 0U) {
        crc = static_cast<uint16_t>((crc >> 1U) ^ 0xA001U);
      } else {
        crc = static_cast<uint16_t>(crc >> 1U);
      }
    }
  }
  return crc;
}

bool verify_crc16(const uint8_t* frame, size_t len) noexcept {
  if (frame == nullptr || len < 4U) {
    return false;
  }
  const uint16_t expected = compute_crc16(frame, len - 2U);
  const uint16_t actual = static_cast<uint16_t>(frame[len - 2U]) |
                          static_cast<uint16_t>(static_cast<uint16_t>(frame[len - 1U]) << 8U);
  return expected == actual;
}

void append_crc16(uint8_t* frame_buf, size_t payload_len) noexcept {
  const uint16_t crc = compute_crc16(frame_buf, payload_len);
  frame_buf[payload_len] = static_cast<uint8_t>(crc & 0xFFU);
  frame_buf[payload_len + 1U] = static_cast<uint8_t>((crc >> 8U) & 0xFFU);
}

ModbusRtuSlave::ModbusRtuSlave(uint8_t slave_addr) noexcept : slave_addr_(slave_addr) {}

void ModbusRtuSlave::set_input_register(uint16_t addr, uint16_t value) noexcept {
  if (addr >= kRegInputBase && addr < (kRegInputBase + kNumInputRegisters)) {
    regs_.input[addr - kRegInputBase] = value;
  }
}

uint16_t ModbusRtuSlave::get_holding_register(uint16_t addr) const noexcept {
  if (addr >= kRegHoldingBase && addr < (kRegHoldingBase + kNumHoldingRegisters)) {
    return regs_.holding[addr - kRegHoldingBase];
  }
  return 0U;
}

uint16_t ModbusRtuSlave::get_input_register(uint16_t addr) const noexcept {
  if (addr >= kRegInputBase && addr < (kRegInputBase + kNumInputRegisters)) {
    return regs_.input[addr - kRegInputBase];
  }
  return 0U;
}

size_t ModbusRtuSlave::build_exception(uint8_t fc,
                                       uint8_t ex_code,
                                       uint8_t* resp_buf,
                                       size_t max_len) noexcept {
  if (max_len < 5U || resp_buf == nullptr) {
    return 0U;
  }
  ++exception_count_;
  resp_buf[0] = slave_addr_;
  resp_buf[1] = static_cast<uint8_t>(fc | 0x80U);
  resp_buf[2] = ex_code;
  append_crc16(resp_buf, 3U);
  return 5U;
}

bool ModbusRtuSlave::validate_holding_write(uint16_t addr, uint16_t val) const noexcept {
  switch (addr) {
    case kRegLpfTauMs:
      return val >= 500U && val <= 5000U;
    case kRegMaxRampRateKwPerSec:
      return val >= 100U && val <= 2000U;
    case kRegSelfChargeEnterSocX10:
      return val >= 150U && val <= 250U;
    default:
      return false;
  }
}

size_t ModbusRtuSlave::process_request(const uint8_t* req,
                                       size_t req_len,
                                       uint8_t* resp_buf,
                                       size_t max_resp_len) noexcept {
  if (req == nullptr || resp_buf == nullptr || req_len < 8U || max_resp_len < 8U) {
    return 0U;
  }
  if (req[0] != slave_addr_) {
    return 0U;
  }
  if (!verify_crc16(req, req_len)) {
    ++crc_error_count_;
    return 0U;
  }

  ++valid_frame_count_;
  const uint8_t fc = req[1];
  const uint16_t start_addr = read_u16_be(&req[2]);
  const uint16_t param = read_u16_be(&req[4]);

  if (fc == kFcReadHoldingRegisters) {
    if (req_len != 8U || param == 0U || param > kNumHoldingRegisters) {
      return build_exception(fc, kExIllegalDataValue, resp_buf, max_resp_len);
    }
    if (start_addr < kRegHoldingBase ||
        (static_cast<uint32_t>(start_addr) + param) > (kRegHoldingBase + kNumHoldingRegisters)) {
      return build_exception(fc, kExIllegalDataAddress, resp_buf, max_resp_len);
    }
    const size_t byte_count = static_cast<size_t>(param) * 2U;
    if (max_resp_len < (5U + byte_count)) {
      return 0U;
    }
    resp_buf[0] = slave_addr_;
    resp_buf[1] = fc;
    resp_buf[2] = static_cast<uint8_t>(byte_count);
    for (uint16_t i = 0U; i < param; ++i) {
      write_u16_be(&resp_buf[3U + (i * 2U)], regs_.holding[(start_addr - kRegHoldingBase) + i]);
    }
    append_crc16(resp_buf, 3U + byte_count);
    return 5U + byte_count;
  }

  if (fc == kFcReadInputRegisters) {
    if (req_len != 8U || param == 0U || param > kNumInputRegisters) {
      return build_exception(fc, kExIllegalDataValue, resp_buf, max_resp_len);
    }
    if (start_addr < kRegInputBase ||
        (static_cast<uint32_t>(start_addr) + param) > (kRegInputBase + kNumInputRegisters)) {
      return build_exception(fc, kExIllegalDataAddress, resp_buf, max_resp_len);
    }
    const size_t byte_count = static_cast<size_t>(param) * 2U;
    if (max_resp_len < (5U + byte_count)) {
      return 0U;
    }
    resp_buf[0] = slave_addr_;
    resp_buf[1] = fc;
    resp_buf[2] = static_cast<uint8_t>(byte_count);
    for (uint16_t i = 0U; i < param; ++i) {
      write_u16_be(&resp_buf[3U + (i * 2U)], regs_.input[(start_addr - kRegInputBase) + i]);
    }
    append_crc16(resp_buf, 3U + byte_count);
    return 5U + byte_count;
  }

  if (fc == kFcWriteSingleRegister) {
    if (req_len != 8U) {
      return build_exception(fc, kExIllegalDataValue, resp_buf, max_resp_len);
    }
    if (start_addr < kRegHoldingBase ||
        start_addr >= (kRegHoldingBase + kNumHoldingRegisters)) {
      return build_exception(fc, kExIllegalDataAddress, resp_buf, max_resp_len);
    }
    if (!validate_holding_write(start_addr, param)) {
      return build_exception(fc, kExIllegalDataValue, resp_buf, max_resp_len);
    }
    regs_.holding[start_addr - kRegHoldingBase] = param;
    for (size_t i = 0U; i < 6U; ++i) {
      resp_buf[i] = req[i];
    }
    append_crc16(resp_buf, 6U);
    return 8U;
  }

  return build_exception(fc, kExIllegalFunction, resp_buf, max_resp_len);
}

}  // namespace ztr::hybrid::modbus
