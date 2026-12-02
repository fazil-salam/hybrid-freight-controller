#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace ztr::hybrid {

inline constexpr uint32_t kControlLoopPeriodMs = 50U;
inline constexpr size_t kCanMaxDataLen = 8U;
inline constexpr size_t kModbusMaxFrameLen = 256U;

inline constexpr int16_t kDieselMaxKw = 3000;
inline constexpr int16_t kBatteryMaxKw = 1000;
inline constexpr uint16_t kBatteryCapacityKwh = 1500U;  // 1.5 MWh
inline constexpr uint16_t kMaxSpeedMphX10 = 800U;       // 80.0 mph

enum class ControllerMode : uint8_t {
  IDLE = 0,
  ELECTRIC_ONLY = 1,
  HYBRID_ASSIST = 2,
  REGEN_BRAKING = 3,
  DIESEL_SELF_CHARGE = 4
};

inline constexpr const char* mode_to_cstr(ControllerMode mode) noexcept {
  switch (mode) {
    case ControllerMode::IDLE:
      return "IDLE";
    case ControllerMode::ELECTRIC_ONLY:
      return "ELECTRIC_ONLY";
    case ControllerMode::HYBRID_ASSIST:
      return "HYBRID_ASSIST";
    case ControllerMode::REGEN_BRAKING:
      return "REGEN_BRAKING";
    case ControllerMode::DIESEL_SELF_CHARGE:
      return "DIESEL_SELF_CHARGE";
  }
  return "IDLE";
}

enum class Direction : uint8_t {
  NEUTRAL = 0,
  FORWARD = 1,
  REVERSE = 2
};

inline constexpr const char* direction_to_cstr(Direction dir) noexcept {
  switch (dir) {
    case Direction::NEUTRAL:
      return "NEUT";
    case Direction::FORWARD:
      return "FWD";
    case Direction::REVERSE:
      return "REV";
  }
  return "NEUT";
}

struct CanFrame {
  uint32_t id = 0U;
  uint8_t dlc = 8U;
  bool is_extended = true;
  std::array<uint8_t, kCanMaxDataLen> data{};
};

struct OperatorInputs {
  uint8_t throttle_notch = 0U;      // 0..8
  uint8_t brake_pct = 0U;           // 0..100
  Direction direction = Direction::NEUTRAL;
  int16_t track_grade_pct_x10 = 0;  // Scenario-driven grade (-50..+50 = -5.0%..+5.0%)
};

struct BmsTelemetry {
  uint16_t soc_pct_x10 = 720U;          // 0..1000 (72.0%)
  uint16_t pack_voltage_x10 = 7500U;    // 750.0 V nominal
  int16_t pack_current_a = 0;           // + discharge, - charge
  int16_t max_cell_temp_c_x10 = 300;    // 30.0 C
};

struct PowertrainTelemetry {
  uint16_t speed_mph_x10 = 0U;          // 0..800 (0.0..80.0 mph)
  uint16_t diesel_rpm = 0U;             // 0..1050 RPM
  int16_t coolant_temp_c_x10 = 650;     // 65.0 C
};

struct EmissionsTelemetry {
  uint32_t cumulative_fuel_saved_ml = 0U;
  uint32_t cumulative_co2_avoided_g = 0U;
  uint32_t baseline_fuel_ml = 0U;
  uint32_t hybrid_fuel_ml = 0U;
  uint16_t instant_fuel_reduction_pct_x10 = 0U;
};

struct ControllerCommand {
  ControllerMode mode = ControllerMode::IDLE;
  Direction active_direction = Direction::NEUTRAL;
  int16_t traction_kw_cmd = 0;           // Total motoring (+) or regen (-) kW
  int16_t target_diesel_kw = 0;          // Unfiltered diesel steady-state target kW
  int16_t target_battery_kw = 0;         // Unfiltered battery target kW (incl. turbo-lag fill)
  int16_t diesel_kw_cmd = 0;             // LPF + rate-limited diesel kW
  int16_t battery_kw_cmd = 0;            // LPF + rate-limited battery kW
  int16_t friction_brake_kw = 0;         // Blended air/grid brake kW when regen fades
  uint16_t diesel_rpm_cmd = 0U;          // 0 or 275..1050 RPM
  uint16_t lpf_tau_ms = 3000U;           // Diesel LPF time constant
  uint16_t max_ramp_kw_per_sec = 450U;   // Diesel max slew rate
  uint16_t batt_lpf_tau_ms = 400U;       // Battery LPF time constant (turbo-lag fill)
  uint16_t batt_ramp_kw_per_sec = 1200U; // Battery max slew rate
  bool self_charge_latched = false;
  bool reverser_locked = false;
};

}  // namespace ztr::hybrid
