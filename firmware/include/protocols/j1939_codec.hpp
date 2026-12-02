#pragma once

#include <cstdint>
#include "hal/types.hpp"

namespace ztr::hybrid::j1939 {

inline constexpr uint32_t kPgnCabTractionCmd = 0xFF10U;
inline constexpr uint32_t kPgnBatteryPackStatus = 0xFF11U;
inline constexpr uint32_t kPgnDieselPowertrain = 0xFF12U;

inline constexpr uint8_t kSourceCabController = 0x11U;
inline constexpr uint8_t kSourceBatteryBms = 0x22U;
inline constexpr uint8_t kSourcePowertrainEcu = 0x10U;

uint32_t build_id(uint8_t priority, uint32_t pgn, uint8_t sa) noexcept;
uint8_t extract_priority(uint32_t can_id) noexcept;
uint32_t extract_pgn(uint32_t can_id) noexcept;
uint8_t extract_sa(uint32_t can_id) noexcept;

struct CabTractionCmdMsg {
  uint8_t throttle_notch = 0U;      // 0..8
  uint8_t brake_pct = 0U;           // 0..100
  Direction direction = Direction::NEUTRAL;
  ControllerMode mode = ControllerMode::IDLE;
  int16_t track_grade_pct_x10 = 0;  // -50..+50
  int16_t traction_kw_cmd = 0;      // -1000..+4000 kW
  uint16_t speed_mph_x10 = 0U;      // 0..800
};

struct BatteryPackStatusMsg {
  uint16_t soc_pct_x10 = 720U;
  uint16_t pack_voltage_x10 = 7500U;
  int16_t pack_current_a = 0;
  int16_t max_cell_temp_c_x10 = 300;
  uint8_t alive_counter = 0U;
};

struct DieselPowertrainMsg {
  uint16_t diesel_rpm = 0U;
  int16_t diesel_kw = 0;
  int16_t battery_kw = 0;
  uint16_t instant_fuel_lph_x10 = 0U;
  int16_t coolant_temp_c_x10 = 650;
};

CanFrame encode_cab_traction_cmd(const CabTractionCmdMsg& msg,
                                 uint8_t sa = kSourceCabController) noexcept;
bool decode_cab_traction_cmd(const CanFrame& frame, CabTractionCmdMsg& out) noexcept;

CanFrame encode_battery_pack_status(const BatteryPackStatusMsg& msg,
                                    uint8_t sa = kSourceBatteryBms) noexcept;
bool decode_battery_pack_status(const CanFrame& frame, BatteryPackStatusMsg& out) noexcept;

CanFrame encode_diesel_powertrain(const DieselPowertrainMsg& msg,
                                  uint8_t sa = kSourcePowertrainEcu) noexcept;
bool decode_diesel_powertrain(const CanFrame& frame, DieselPowertrainMsg& out) noexcept;

}  // namespace ztr::hybrid::j1939
