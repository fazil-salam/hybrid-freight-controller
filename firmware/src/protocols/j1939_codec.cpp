#include "protocols/j1939_codec.hpp"

namespace ztr::hybrid::j1939 {

namespace {

constexpr uint8_t clamp_u8(int32_t v, int32_t lo, int32_t hi) noexcept {
  if (v < lo) return static_cast<uint8_t>(lo);
  if (v > hi) return static_cast<uint8_t>(hi);
  return static_cast<uint8_t>(v);
}

constexpr uint16_t read_u16_le(const std::array<uint8_t, kCanMaxDataLen>& d, size_t idx) noexcept {
  return static_cast<uint16_t>(d[idx]) |
         static_cast<uint16_t>(static_cast<uint16_t>(d[idx + 1U]) << 8U);
}

constexpr int16_t read_i16_le(const std::array<uint8_t, kCanMaxDataLen>& d, size_t idx) noexcept {
  return static_cast<int16_t>(read_u16_le(d, idx));
}

constexpr void write_u16_le(std::array<uint8_t, kCanMaxDataLen>& d, size_t idx, uint16_t val) noexcept {
  d[idx] = static_cast<uint8_t>(val & 0xFFU);
  d[idx + 1U] = static_cast<uint8_t>((val >> 8U) & 0xFFU);
}

constexpr void write_i16_le(std::array<uint8_t, kCanMaxDataLen>& d, size_t idx, int16_t val) noexcept {
  write_u16_le(d, idx, static_cast<uint16_t>(val));
}

}  // namespace

uint32_t build_id(uint8_t priority, uint32_t pgn, uint8_t sa) noexcept {
  const uint32_t prio_bits = static_cast<uint32_t>(priority & 0x07U) << 26U;
  const uint32_t pgn_bits = (pgn & 0x3FFFFU) << 8U;
  return prio_bits | pgn_bits | static_cast<uint32_t>(sa);
}

uint8_t extract_priority(uint32_t can_id) noexcept {
  return static_cast<uint8_t>((can_id >> 26U) & 0x07U);
}

uint32_t extract_pgn(uint32_t can_id) noexcept {
  return (can_id >> 8U) & 0x3FFFFU;
}

uint8_t extract_sa(uint32_t can_id) noexcept {
  return static_cast<uint8_t>(can_id & 0xFFU);
}

CanFrame encode_cab_traction_cmd(const CabTractionCmdMsg& msg, uint8_t sa) noexcept {
  CanFrame frame{};
  frame.id = build_id(3U, kPgnCabTractionCmd, sa);
  frame.dlc = 8U;
  frame.is_extended = true;

  frame.data[0] = clamp_u8(msg.throttle_notch, 0, 8);
  frame.data[1] = clamp_u8(msg.brake_pct, 0, 100);

  const uint8_t dir_bits = static_cast<uint8_t>(msg.direction) & 0x03U;
  const uint8_t mode_bits = static_cast<uint8_t>((static_cast<uint8_t>(msg.mode) & 0x0FU) << 4U);
  frame.data[2] = static_cast<uint8_t>(dir_bits | mode_bits);

  // Track grade scaled in 0.5% steps with +40 offset
  const int32_t grade_scaled = (static_cast<int32_t>(msg.track_grade_pct_x10) / 5) + 40;
  frame.data[3] = clamp_u8(grade_scaled, 0, 255);

  write_i16_le(frame.data, 4U, msg.traction_kw_cmd);
  write_u16_le(frame.data, 6U, msg.speed_mph_x10);
  return frame;
}

bool decode_cab_traction_cmd(const CanFrame& frame, CabTractionCmdMsg& out) noexcept {
  if (!frame.is_extended || frame.dlc < 8U || extract_pgn(frame.id) != kPgnCabTractionCmd) {
    return false;
  }
  out.throttle_notch = clamp_u8(frame.data[0], 0, 8);
  out.brake_pct = clamp_u8(frame.data[1], 0, 100);

  const uint8_t dir_raw = frame.data[2] & 0x03U;
  out.direction = (dir_raw <= static_cast<uint8_t>(Direction::REVERSE))
                      ? static_cast<Direction>(dir_raw)
                      : Direction::NEUTRAL;

  const uint8_t mode_raw = static_cast<uint8_t>((frame.data[2] >> 4U) & 0x0FU);
  out.mode = (mode_raw <= static_cast<uint8_t>(ControllerMode::DIESEL_SELF_CHARGE))
                 ? static_cast<ControllerMode>(mode_raw)
                 : ControllerMode::IDLE;

  out.track_grade_pct_x10 = static_cast<int16_t>((static_cast<int32_t>(frame.data[3]) - 40) * 5);
  out.traction_kw_cmd = read_i16_le(frame.data, 4U);
  out.speed_mph_x10 = read_u16_le(frame.data, 6U);
  return true;
}

CanFrame encode_battery_pack_status(const BatteryPackStatusMsg& msg, uint8_t sa) noexcept {
  CanFrame frame{};
  frame.id = build_id(3U, kPgnBatteryPackStatus, sa);
  frame.dlc = 8U;
  frame.is_extended = true;

  write_u16_le(frame.data, 0U, msg.soc_pct_x10);
  write_u16_le(frame.data, 2U, msg.pack_voltage_x10);
  write_i16_le(frame.data, 4U, msg.pack_current_a);
  frame.data[6] = clamp_u8((static_cast<int32_t>(msg.max_cell_temp_c_x10) / 10) + 40, 0, 255);
  frame.data[7] = msg.alive_counter;
  return frame;
}

bool decode_battery_pack_status(const CanFrame& frame, BatteryPackStatusMsg& out) noexcept {
  if (!frame.is_extended || frame.dlc < 8U || extract_pgn(frame.id) != kPgnBatteryPackStatus) {
    return false;
  }
  out.soc_pct_x10 = read_u16_le(frame.data, 0U);
  out.pack_voltage_x10 = read_u16_le(frame.data, 2U);
  out.pack_current_a = read_i16_le(frame.data, 4U);
  out.max_cell_temp_c_x10 = static_cast<int16_t>((static_cast<int32_t>(frame.data[6]) - 40) * 10);
  out.alive_counter = frame.data[7];
  return true;
}

CanFrame encode_diesel_powertrain(const DieselPowertrainMsg& msg, uint8_t sa) noexcept {
  CanFrame frame{};
  frame.id = build_id(6U, kPgnDieselPowertrain, sa);
  frame.dlc = 8U;
  frame.is_extended = true;

  write_u16_le(frame.data, 0U, msg.diesel_rpm);
  write_i16_le(frame.data, 2U, msg.diesel_kw);
  write_i16_le(frame.data, 4U, msg.battery_kw);
  // Scaled in 4.0 L/h steps (up to 1020 L/h for 3,000 kW freight diesel)
  frame.data[6] = clamp_u8(static_cast<int32_t>(msg.instant_fuel_lph_x10) / 40, 0, 255);
  frame.data[7] = clamp_u8((static_cast<int32_t>(msg.coolant_temp_c_x10) / 10) + 40, 0, 255);
  return frame;
}

bool decode_diesel_powertrain(const CanFrame& frame, DieselPowertrainMsg& out) noexcept {
  if (!frame.is_extended || frame.dlc < 8U || extract_pgn(frame.id) != kPgnDieselPowertrain) {
    return false;
  }
  out.diesel_rpm = read_u16_le(frame.data, 0U);
  out.diesel_kw = read_i16_le(frame.data, 2U);
  out.battery_kw = read_i16_le(frame.data, 4U);
  out.instant_fuel_lph_x10 = static_cast<uint16_t>(static_cast<uint16_t>(frame.data[6]) * 40U);
  out.coolant_temp_c_x10 = static_cast<int16_t>((static_cast<int32_t>(frame.data[7]) - 40) * 10);
  return true;
}

}  // namespace ztr::hybrid::j1939
