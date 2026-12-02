#pragma once

#include <cstdint>
#include "hal/can_bus.hpp"
#include "hal/clock.hpp"
#include "hal/modbus_slave.hpp"
#include "hal/types.hpp"
#include "protocols/modbus_rtu.hpp"

namespace ztr::hybrid {

class HybridController {
 public:
  HybridController(ICanBus& can, IModbusInterface& modbus, IClock& clock) noexcept;

  // 1st-order discrete IIR Low-Pass Filter + slew-rate limiter (in kW).
  // y[k] = y[k-1] + alpha * (target - y[k-1]), where alpha = dt_ms / (tau_ms + dt_ms),
  // clamped by max_step = max_ramp_kw_per_sec * dt_ms / 1000.
  static int16_t apply_lpf_and_rate_limit(int32_t current_x10,
                                          int16_t target_kw,
                                          uint32_t dt_ms,
                                          uint16_t tau_ms,
                                          uint16_t max_ramp_kw_per_sec,
                                          int32_t& out_next_x10) noexcept;

  // Executes one deterministic 50 ms (20 Hz) control cycle.
  ControllerCommand tick(const OperatorInputs& inputs,
                         const BmsTelemetry& bms,
                         const PowertrainTelemetry& powertrain_meas) noexcept;

  void reset_state() noexcept;
  void set_direction_for_scenario(Direction dir) noexcept { active_direction_ = dir; }

  const ControllerCommand& last_command() const noexcept { return last_cmd_; }
  const EmissionsTelemetry& emissions() const noexcept { return emissions_; }
  const modbus::ModbusRtuSlave& modbus_slave() const noexcept { return modbus_slave_; }
  modbus::ModbusRtuSlave& modbus_slave() noexcept { return modbus_slave_; }

  uint32_t tick_count() const noexcept { return tick_count_; }

 private:
  void update_emissions(const ControllerCommand& cmd) noexcept;
  void update_modbus_inputs(const BmsTelemetry& bms,
                            const PowertrainTelemetry& powertrain_meas,
                            const ControllerCommand& cmd) noexcept;
  void service_modbus_transport() noexcept;
  void publish_j1939_frames(const OperatorInputs& inputs,
                            const BmsTelemetry& bms,
                            const PowertrainTelemetry& powertrain_meas,
                            const ControllerCommand& cmd) noexcept;

  ICanBus& can_;
  IModbusInterface& modbus_;
  IClock& clock_;

  modbus::ModbusRtuSlave modbus_slave_;
  ControllerCommand last_cmd_{};
  EmissionsTelemetry emissions_{};

  // Fixed-point 0.1 kW internal filter state so smooth LPF ramps never stall due to integer rounding
  int32_t diesel_lpf_x10_ = 0;
  int32_t battery_lpf_x10_ = 0;

  Direction active_direction_ = Direction::NEUTRAL;
  bool self_charge_latched_ = false;
  uint32_t tick_count_ = 0U;
  uint8_t alive_counter_ = 0U;
  uint16_t instant_fuel_lph_x10_ = 0U;
};

}  // namespace ztr::hybrid
