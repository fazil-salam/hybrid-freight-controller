#include "control/hybrid_controller.hpp"
#include "protocols/j1939_codec.hpp"

namespace ztr::hybrid {

namespace {

// Realistic nonlinear 8-notch freight traction power curve (fine yard control N1-N3, 3,100 kW at N8)
constexpr std::array<int16_t, 9> kNotchDemandKw = {
    0, 150, 350, 700, 1100, 1600, 2100, 2600, 3100};

constexpr uint16_t kElectricMaxSpeedMphX10 = 300U;     // <= 30.0 mph electric yard zone
constexpr uint16_t kStandstillSpeedMphX10 = 10U;       // <= 1.0 mph reverser unlock threshold
constexpr uint16_t kRegenFullSpeedMphX10 = 80U;        // Full regen >= 8.0 mph, fades to 0 at 1.0 mph
constexpr uint16_t kRegenTaperStartSocX10 = 850U;      // Taper regen acceptance above 85.0% SOC
constexpr uint16_t kRegenTaperStopSocX10 = 980U;       // Zero regen acceptance at >= 98.0% SOC
constexpr int16_t kDieselSelfChargeKw = 500;           // Onboard recharge rate in DIESEL_SELF_CHARGE
constexpr int16_t kMaxRegenKw = 1000;                  // Max regen sink into 1.5 MWh battery
constexpr int16_t kMaxBrakePowerKw = 1500;             // Combined regen + air/dynamic brake effort
constexpr uint16_t kSelfChargeExitSocX10 = 350U;       // Exit self-charge at >= 35.0% SOC
constexpr uint16_t kBattLpfTauMs = 400U;               // Fast battery inverter LPF (turbo-lag fill)
constexpr uint16_t kBattMaxRampKwPerSec = 1200U;       // Fast battery slew clamp

int32_t clamp_i32(int32_t v, int32_t lo, int32_t hi) noexcept {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return v;
}

int16_t compute_max_batt_discharge_kw(uint16_t soc_pct_x10) noexcept {
  if (soc_pct_x10 >= 150U) {
    return kBatteryMaxKw;
  }
  if (soc_pct_x10 <= 100U) {
    return 0;
  }
  // Soft low-SOC protection taper between 15.0% and 10.0%
  return static_cast<int16_t>((static_cast<int32_t>(kBatteryMaxKw) * (soc_pct_x10 - 100U)) / 50);
}

uint8_t compute_regen_acceptance_pct(uint16_t soc_pct_x10,
                                     uint16_t speed_mph_x10,
                                     int16_t grade_x10) noexcept {
  int32_t speed_pct = 100;
  if (speed_mph_x10 < kRegenFullSpeedMphX10) {
    if (speed_mph_x10 <= kStandstillSpeedMphX10) {
      speed_pct = (grade_x10 < 0) ? 15 : 0;
    } else {
      speed_pct = ((static_cast<int32_t>(speed_mph_x10) - kStandstillSpeedMphX10) * 100) /
                  (kRegenFullSpeedMphX10 - kStandstillSpeedMphX10);
    }
  }

  int32_t soc_pct = 100;
  if (soc_pct_x10 >= kRegenTaperStopSocX10) {
    soc_pct = 0;
  } else if (soc_pct_x10 > kRegenTaperStartSocX10) {
    soc_pct = ((kRegenTaperStopSocX10 - static_cast<int32_t>(soc_pct_x10)) * 100) /
              (kRegenTaperStopSocX10 - kRegenTaperStartSocX10);
  }

  return static_cast<uint8_t>(clamp_i32((speed_pct * soc_pct) / 100, 0, 100));
}

}  // namespace

HybridController::HybridController(ICanBus& can,
                                   IModbusInterface& modbus,
                                   IClock& clock) noexcept
    : can_(can), modbus_(modbus), clock_(clock) {}

void HybridController::reset_state() noexcept {
  last_cmd_ = ControllerCommand{};
  emissions_ = EmissionsTelemetry{};
  diesel_lpf_x10_ = 0;
  battery_lpf_x10_ = 0;
  active_direction_ = Direction::NEUTRAL;
  self_charge_latched_ = false;
  tick_count_ = 0U;
  alive_counter_ = 0U;
  instant_fuel_lph_x10_ = 0U;
}

int16_t HybridController::apply_lpf_and_rate_limit(int32_t current_x10,
                                                   int16_t target_kw,
                                                   uint32_t dt_ms,
                                                   uint16_t tau_ms,
                                                   uint16_t max_ramp_kw_per_sec,
                                                   int32_t& out_next_x10) noexcept {
  const int32_t target_x10 = static_cast<int32_t>(target_kw) * 10;
  const int32_t delta_x10 = target_x10 - current_x10;
  const int32_t denom = static_cast<int32_t>(tau_ms) + static_cast<int32_t>(dt_ms);

  int32_t lpf_step_x10 = (denom > 0) ? ((delta_x10 * static_cast<int32_t>(dt_ms)) / denom) : delta_x10;
  if (lpf_step_x10 == 0 && delta_x10 != 0) {
    lpf_step_x10 = (delta_x10 > 0) ? 1 : -1;
  }

  const int32_t max_step_x10 =
      (static_cast<int32_t>(max_ramp_kw_per_sec) * static_cast<int32_t>(dt_ms)) / 100;
  const int32_t clamped_step = clamp_i32(lpf_step_x10, -max_step_x10, max_step_x10);

  out_next_x10 = current_x10 + clamped_step;
  return static_cast<int16_t>(out_next_x10 / 10);
}

ControllerCommand HybridController::tick(const OperatorInputs& inputs,
                                         const BmsTelemetry& bms,
                                         const PowertrainTelemetry& powertrain_meas) noexcept {
  ++tick_count_;
  ++alive_counter_;

  service_modbus_transport();

  const uint16_t diesel_tau_ms = modbus_slave_.lpf_tau_ms();
  const uint16_t diesel_max_ramp = modbus_slave_.max_ramp_kw_per_sec();
  const uint16_t enter_soc_x10 = modbus_slave_.self_charge_enter_soc_x10();

  // Standstill-only reverser interlock (cannot flip FWD <-> REV while rolling > 1.0 mph)
  bool reverser_locked = false;
  if (powertrain_meas.speed_mph_x10 <= kStandstillSpeedMphX10) {
    active_direction_ = inputs.direction;
  } else {
    reverser_locked = (inputs.direction != active_direction_);
  }

  // SOC hysteresis latch (prevents diesel short-cycling)
  if (bms.soc_pct_x10 <= enter_soc_x10) {
    self_charge_latched_ = true;
  } else if (bms.soc_pct_x10 >= kSelfChargeExitSocX10) {
    self_charge_latched_ = false;
  }

  ControllerCommand cmd{};
  cmd.active_direction = active_direction_;
  cmd.reverser_locked = reverser_locked;
  cmd.lpf_tau_ms = diesel_tau_ms;
  cmd.max_ramp_kw_per_sec = diesel_max_ramp;
  cmd.batt_lpf_tau_ms = kBattLpfTauMs;
  cmd.batt_ramp_kw_per_sec = kBattMaxRampKwPerSec;
  cmd.self_charge_latched = self_charge_latched_;

  const uint8_t notch = (inputs.throttle_notch <= 8U) ? inputs.throttle_notch : 8U;
  const uint8_t brake = (inputs.brake_pct <= 100U) ? inputs.brake_pct : 100U;
  const int16_t allowed_batt_discharge_kw = compute_max_batt_discharge_kw(bms.soc_pct_x10);

  // Brake-over-throttle priority: applying brake lever zeroes throttle traction
  const bool traction_requested =
      (brake == 0U) && (active_direction_ != Direction::NEUTRAL) && (notch > 0U);

  if (brake > 0U && (powertrain_meas.speed_mph_x10 >= kStandstillSpeedMphX10 ||
                     inputs.track_grade_pct_x10 < 0)) {
    cmd.mode = ControllerMode::REGEN_BRAKING;
    const int32_t total_brake_kw = (static_cast<int32_t>(kMaxBrakePowerKw) * brake) / 100;
    const int32_t regen_cap_kw = clamp_i32(total_brake_kw, 0, kMaxRegenKw);
    const uint8_t accept_pct = compute_regen_acceptance_pct(
        bms.soc_pct_x10, powertrain_meas.speed_mph_x10, inputs.track_grade_pct_x10);
    const int32_t captured_kw = (regen_cap_kw * accept_pct) / 100;

    cmd.traction_kw_cmd = static_cast<int16_t>(-captured_kw);
    cmd.friction_brake_kw = static_cast<int16_t>(total_brake_kw - captured_kw);
    cmd.target_diesel_kw = 0;
    cmd.target_battery_kw = static_cast<int16_t>(-captured_kw);

    cmd.diesel_kw_cmd = apply_lpf_and_rate_limit(
        diesel_lpf_x10_, cmd.target_diesel_kw, kControlLoopPeriodMs,
        diesel_tau_ms, diesel_max_ramp, diesel_lpf_x10_);
    cmd.battery_kw_cmd = apply_lpf_and_rate_limit(
        battery_lpf_x10_, cmd.target_battery_kw, kControlLoopPeriodMs,
        kBattLpfTauMs, kBattMaxRampKwPerSec, battery_lpf_x10_);
  } else if (self_charge_latched_) {
    cmd.mode = ControllerMode::DIESEL_SELF_CHARGE;
    const int32_t base_demand = traction_requested ? kNotchDemandKw[notch] : 0;
    const int32_t grade_extra =
        (traction_requested && inputs.track_grade_pct_x10 > 0)
            ? (static_cast<int32_t>(inputs.track_grade_pct_x10) * 18)
            : 0;
    const int32_t total_demand = clamp_i32(base_demand + grade_extra, 0, kDieselMaxKw);
    cmd.traction_kw_cmd = static_cast<int16_t>(total_demand);

    const int32_t diesel_total = clamp_i32(total_demand + kDieselSelfChargeKw, 500, kDieselMaxKw);
    cmd.target_diesel_kw = static_cast<int16_t>(diesel_total);
    cmd.diesel_kw_cmd = apply_lpf_and_rate_limit(
        diesel_lpf_x10_, cmd.target_diesel_kw, kControlLoopPeriodMs,
        diesel_tau_ms, diesel_max_ramp, diesel_lpf_x10_);

    // Charge battery only with actual surplus diesel power available above traction demand
    const int32_t charge_surplus = clamp_i32(total_demand - cmd.diesel_kw_cmd, -kBatteryMaxKw, 0);
    cmd.target_battery_kw = static_cast<int16_t>(charge_surplus);
    cmd.battery_kw_cmd = apply_lpf_and_rate_limit(
        battery_lpf_x10_, cmd.target_battery_kw, kControlLoopPeriodMs,
        kBattLpfTauMs, kBattMaxRampKwPerSec, battery_lpf_x10_);
  } else if (!traction_requested) {
    cmd.mode = ControllerMode::IDLE;
    cmd.traction_kw_cmd = 0;
    cmd.target_diesel_kw = 0;
    cmd.target_battery_kw = 0;
    cmd.diesel_kw_cmd = apply_lpf_and_rate_limit(
        diesel_lpf_x10_, 0, kControlLoopPeriodMs,
        diesel_tau_ms, diesel_max_ramp, diesel_lpf_x10_);
    cmd.battery_kw_cmd = apply_lpf_and_rate_limit(
        battery_lpf_x10_, 0, kControlLoopPeriodMs,
        kBattLpfTauMs, kBattMaxRampKwPerSec, battery_lpf_x10_);
  } else {
    const int32_t base_demand = kNotchDemandKw[notch];
    const int32_t grade_extra =
        (inputs.track_grade_pct_x10 > 0)
            ? (static_cast<int32_t>(inputs.track_grade_pct_x10) * 18)
            : 0;
    const int32_t total_demand = clamp_i32(base_demand + grade_extra, 0, kDieselMaxKw + kBatteryMaxKw);
    cmd.traction_kw_cmd = static_cast<int16_t>(total_demand);

    // Pure electric zone: Notch N1..N3, speed <= 30.0 mph, flat/light grade, within allowed battery power
    const bool in_electric_zone = (notch <= 3U) &&
                                  (powertrain_meas.speed_mph_x10 <= kElectricMaxSpeedMphX10) &&
                                  (inputs.track_grade_pct_x10 <= 5) &&
                                  (total_demand <= allowed_batt_discharge_kw);
    if (in_electric_zone) {
      cmd.mode = ControllerMode::ELECTRIC_ONLY;
      cmd.target_diesel_kw = 0;
      cmd.target_battery_kw = static_cast<int16_t>(total_demand);
      cmd.diesel_kw_cmd = apply_lpf_and_rate_limit(
          diesel_lpf_x10_, 0, kControlLoopPeriodMs,
          diesel_tau_ms, diesel_max_ramp, diesel_lpf_x10_);
      cmd.battery_kw_cmd = apply_lpf_and_rate_limit(
          battery_lpf_x10_, cmd.target_battery_kw, kControlLoopPeriodMs,
          kBattLpfTauMs, kBattMaxRampKwPerSec, battery_lpf_x10_);
    } else {
      cmd.mode = ControllerMode::HYBRID_ASSIST;
      // Steady-state diesel carries majority of continuous haulage; battery supplies 30% peak assist
      const int32_t ss_batt = clamp_i32((total_demand * 30) / 100, 0, allowed_batt_discharge_kw);
      const int32_t ss_diesel = clamp_i32(total_demand - ss_batt, 0, kDieselMaxKw);
      cmd.target_diesel_kw = static_cast<int16_t>(ss_diesel);

      // Step 1: Diesel ramps smoothly with slow turbo-lag LPF
      cmd.diesel_kw_cmd = apply_lpf_and_rate_limit(
          diesel_lpf_x10_, cmd.target_diesel_kw, kControlLoopPeriodMs,
          diesel_tau_ms, diesel_max_ramp, diesel_lpf_x10_);

      // Step 2: Turbo-lag fill! Battery smoothly covers shortfall while diesel ramps up
      const int32_t lag_fill_target =
          clamp_i32(total_demand - static_cast<int32_t>(cmd.diesel_kw_cmd),
                    0, allowed_batt_discharge_kw);
      cmd.target_battery_kw = static_cast<int16_t>(lag_fill_target);
      cmd.battery_kw_cmd = apply_lpf_and_rate_limit(
          battery_lpf_x10_, cmd.target_battery_kw, kControlLoopPeriodMs,
          kBattLpfTauMs, kBattMaxRampKwPerSec, battery_lpf_x10_);
    }
  }

  // Realistic freight diesel engine RPM: 275 RPM low idle up to 1,050 RPM at 3,000 kW
  if (cmd.diesel_kw_cmd > 15) {
    cmd.diesel_rpm_cmd =
        static_cast<uint16_t>(275 + (static_cast<int32_t>(cmd.diesel_kw_cmd) * 775) / kDieselMaxKw);
  } else {
    cmd.diesel_rpm_cmd = 0U;
  }

  update_emissions(cmd);
  update_modbus_inputs(bms, powertrain_meas, cmd);
  publish_j1939_frames(inputs, bms, powertrain_meas, cmd);

  last_cmd_ = cmd;
  return cmd;
}

void HybridController::update_emissions(const ControllerCommand& cmd) noexcept {
  const int32_t abs_traction = (cmd.traction_kw_cmd > 0) ? static_cast<int32_t>(cmd.traction_kw_cmd) : 0;
  const uint32_t baseline_lph_x10 = static_cast<uint32_t>(240 + (abs_traction * 235) / 100);
  const uint32_t hybrid_lph_x10 =
      (cmd.diesel_kw_cmd > 15)
          ? static_cast<uint32_t>(80 + (static_cast<int32_t>(cmd.diesel_kw_cmd) * 215) / 100)
          : 0U;
  instant_fuel_lph_x10_ = static_cast<uint16_t>(clamp_i32(static_cast<int32_t>(hybrid_lph_x10), 0, 10000));

  const uint32_t base_ml_step = (baseline_lph_x10 * 5U + 1800U) / 3600U;
  const uint32_t hyb_ml_step = (hybrid_lph_x10 * 5U + 1800U) / 3600U;
  emissions_.baseline_fuel_ml += base_ml_step;
  emissions_.hybrid_fuel_ml += hyb_ml_step;

  if (emissions_.baseline_fuel_ml >= emissions_.hybrid_fuel_ml) {
    emissions_.cumulative_fuel_saved_ml = emissions_.baseline_fuel_ml - emissions_.hybrid_fuel_ml;
  } else {
    emissions_.cumulative_fuel_saved_ml = 0U;
  }
  emissions_.cumulative_co2_avoided_g = (emissions_.cumulative_fuel_saved_ml * 268U) / 100U;

  if (baseline_lph_x10 > 0U && baseline_lph_x10 >= hybrid_lph_x10) {
    emissions_.instant_fuel_reduction_pct_x10 = static_cast<uint16_t>(
        ((baseline_lph_x10 - hybrid_lph_x10) * 1000U) / baseline_lph_x10);
  } else {
    emissions_.instant_fuel_reduction_pct_x10 = 0U;
  }
}

void HybridController::update_modbus_inputs(const BmsTelemetry& bms,
                                            const PowertrainTelemetry& powertrain_meas,
                                            const ControllerCommand& cmd) noexcept {
  modbus_slave_.set_input_register(modbus::kRegSpeedMphX10, powertrain_meas.speed_mph_x10);
  modbus_slave_.set_input_register(modbus::kRegSocPctX10, bms.soc_pct_x10);
  modbus_slave_.set_input_register(
      modbus::kRegDieselKw, static_cast<uint16_t>(clamp_i32(cmd.diesel_kw_cmd, 0, kDieselMaxKw)));
  modbus_slave_.set_input_register(
      modbus::kRegBatteryKwOffset2000,
      static_cast<uint16_t>(clamp_i32(static_cast<int32_t>(cmd.battery_kw_cmd) + 2000, 0, 6000)));
  modbus_slave_.set_input_register(
      modbus::kRegTractionKwOffset2000,
      static_cast<uint16_t>(clamp_i32(static_cast<int32_t>(cmd.traction_kw_cmd) + 2000, 0, 8000)));
  modbus_slave_.set_input_register(modbus::kRegDieselRpm, cmd.diesel_rpm_cmd);
  modbus_slave_.set_input_register(modbus::kRegControllerMode, static_cast<uint16_t>(cmd.mode));
  modbus_slave_.set_input_register(modbus::kRegFuelReductionPctX10,
                                   emissions_.instant_fuel_reduction_pct_x10);
}

void HybridController::service_modbus_transport() noexcept {
  std::array<uint8_t, kModbusMaxFrameLen> rx_buf{};
  std::array<uint8_t, kModbusMaxFrameLen> tx_buf{};
  for (uint8_t i = 0U; i < 4U; ++i) {
    const size_t rx_len = modbus_.read_frame(rx_buf.data(), rx_buf.size());
    if (rx_len == 0U) {
      break;
    }
    const size_t tx_len =
        modbus_slave_.process_request(rx_buf.data(), rx_len, tx_buf.data(), tx_buf.size());
    if (tx_len > 0U) {
      (void)modbus_.write_frame(tx_buf.data(), tx_len);
    }
  }
}

void HybridController::publish_j1939_frames(const OperatorInputs& inputs,
                                            const BmsTelemetry& bms,
                                            const PowertrainTelemetry& powertrain_meas,
                                            const ControllerCommand& cmd) noexcept {
  (void)clock_.millis();

  j1939::CabTractionCmdMsg m0{};
  m0.throttle_notch = inputs.throttle_notch;
  m0.brake_pct = inputs.brake_pct;
  m0.direction = cmd.active_direction;
  m0.mode = cmd.mode;
  m0.track_grade_pct_x10 = inputs.track_grade_pct_x10;
  m0.traction_kw_cmd = cmd.traction_kw_cmd;
  m0.speed_mph_x10 = powertrain_meas.speed_mph_x10;
  (void)can_.send(j1939::encode_cab_traction_cmd(m0));

  j1939::BatteryPackStatusMsg m1{};
  m1.soc_pct_x10 = bms.soc_pct_x10;
  m1.pack_voltage_x10 = bms.pack_voltage_x10;
  m1.pack_current_a = bms.pack_current_a;
  m1.max_cell_temp_c_x10 = bms.max_cell_temp_c_x10;
  m1.alive_counter = alive_counter_;
  (void)can_.send(j1939::encode_battery_pack_status(m1));

  j1939::DieselPowertrainMsg m2{};
  m2.diesel_rpm = cmd.diesel_rpm_cmd;
  m2.diesel_kw = cmd.diesel_kw_cmd;
  m2.battery_kw = cmd.battery_kw_cmd;
  m2.instant_fuel_lph_x10 = instant_fuel_lph_x10_;
  m2.coolant_temp_c_x10 = powertrain_meas.coolant_temp_c_x10;
  (void)can_.send(j1939::encode_diesel_powertrain(m2));
}

}  // namespace ztr::hybrid
