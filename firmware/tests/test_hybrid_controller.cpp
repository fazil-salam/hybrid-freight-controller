#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

#include "control/hybrid_controller.hpp"
#include "hal/can_bus.hpp"
#include "hal/clock.hpp"
#include "hal/modbus_slave.hpp"
#include "protocols/j1939_codec.hpp"
#include "protocols/modbus_rtu.hpp"

using namespace ztr::hybrid;

namespace {

class MockCanBus final : public ICanBus {
 public:
  bool send(const CanFrame& frame) override {
    sent_frames.push_back(frame);
    return true;
  }
  bool receive(CanFrame& out_frame) override {
    (void)out_frame;
    return false;
  }
  std::vector<CanFrame> sent_frames;
};

class MockModbus final : public IModbusInterface {
 public:
  size_t read_frame(uint8_t* out_buf, size_t max_len) override {
    if (pending_rx_.empty()) return 0U;
    const size_t n = (pending_rx_.size() < max_len) ? pending_rx_.size() : max_len;
    std::memcpy(out_buf, pending_rx_.data(), n);
    pending_rx_.clear();
    return n;
  }
  bool write_frame(const uint8_t* data, size_t len) override {
    last_tx.assign(data, data + len);
    return true;
  }
  void set_rx(const std::vector<uint8_t>& v) { pending_rx_ = v; }
  std::vector<uint8_t> last_tx;

 private:
  std::vector<uint8_t> pending_rx_;
};

class MockClock final : public IClock {
 public:
  uint32_t millis() const override { return ms; }
  uint32_t ms = 0U;
};

void test_j1939_roundtrip() {
  const uint32_t id = j1939::build_id(3U, j1939::kPgnCabTractionCmd, 0x11U);
  assert(j1939::extract_priority(id) == 3U);
  assert(j1939::extract_pgn(id) == j1939::kPgnCabTractionCmd);
  assert(j1939::extract_sa(id) == 0x11U);

  j1939::CabTractionCmdMsg tx0{};
  tx0.throttle_notch = 7U;
  tx0.brake_pct = 0U;
  tx0.direction = Direction::FORWARD;
  tx0.mode = ControllerMode::HYBRID_ASSIST;
  tx0.track_grade_pct_x10 = 30;
  tx0.traction_kw_cmd = 3050;
  tx0.speed_mph_x10 = 785U;
  const CanFrame f0 = j1939::encode_cab_traction_cmd(tx0);
  j1939::CabTractionCmdMsg rx0{};
  assert(j1939::decode_cab_traction_cmd(f0, rx0));
  assert(rx0.throttle_notch == 7U);
  assert(rx0.direction == Direction::FORWARD);
  assert(rx0.mode == ControllerMode::HYBRID_ASSIST);
  assert(rx0.track_grade_pct_x10 == 30);
  assert(rx0.traction_kw_cmd == 3050);
  assert(rx0.speed_mph_x10 == 785U);

  j1939::BatteryPackStatusMsg tx1{};
  tx1.soc_pct_x10 = 645U;
  tx1.pack_voltage_x10 = 7550U;
  tx1.pack_current_a = -420;
  tx1.max_cell_temp_c_x10 = 340;
  tx1.alive_counter = 12U;
  const CanFrame f1 = j1939::encode_battery_pack_status(tx1);
  j1939::BatteryPackStatusMsg rx1{};
  assert(j1939::decode_battery_pack_status(f1, rx1));
  assert(rx1.soc_pct_x10 == 645U);
  assert(rx1.pack_voltage_x10 == 7550U);
  assert(rx1.pack_current_a == -420);
  assert(rx1.max_cell_temp_c_x10 == 340);
  assert(rx1.alive_counter == 12U);

  j1939::DieselPowertrainMsg tx2{};
  tx2.diesel_rpm = 950U;
  tx2.diesel_kw = 2400;
  tx2.battery_kw = 950;
  tx2.instant_fuel_lph_x10 = 5200U;
  tx2.coolant_temp_c_x10 = 850;
  const CanFrame f2 = j1939::encode_diesel_powertrain(tx2);
  j1939::DieselPowertrainMsg rx2{};
  assert(j1939::decode_diesel_powertrain(f2, rx2));
  assert(rx2.diesel_rpm == 950U);
  assert(rx2.diesel_kw == 2400);
  assert(rx2.battery_kw == 950);
  assert(rx2.instant_fuel_lph_x10 == 5200U);
  assert(rx2.coolant_temp_c_x10 == 850);

  std::printf("[PASS] test_j1939_roundtrip\n");
}

void test_modbus_rtu_and_crc() {
  const uint8_t known_req[8] = {0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x03U, 0x05U, 0xCBU};
  assert(modbus::verify_crc16(known_req, sizeof(known_req)));

  modbus::ModbusRtuSlave slave(0x01U);
  assert(slave.lpf_tau_ms() == 3000U);
  assert(slave.max_ramp_kw_per_sec() == 450U);
  slave.set_input_register(modbus::kRegSpeedMphX10, 795U);

  uint8_t resp[64]{};
  size_t rlen = slave.process_request(known_req, 8U, resp, sizeof(resp));
  assert(rlen == 11U);
  assert(modbus::verify_crc16(resp, rlen));

  uint8_t bad_req[8] = {0x01U, 0x03U, 0x00U, 0x00U, 0x00U, 0x03U, 0x05U, 0xFFU};
  rlen = slave.process_request(bad_req, 8U, resp, sizeof(resp));
  assert(rlen == 0U);
  assert(slave.crc_error_count() == 1U);

  // FC 0x06 Write LpfTauMs (0x0000) = 2500 ms
  uint8_t write_req[8] = {0x01U, 0x06U, 0x00U, 0x00U, 0x09U, 0xC4U, 0x00U, 0x00U};
  modbus::append_crc16(write_req, 6U);
  rlen = slave.process_request(write_req, 8U, resp, sizeof(resp));
  assert(rlen == 8U);
  assert(modbus::verify_crc16(resp, rlen));
  assert(slave.lpf_tau_ms() == 2500U);

  std::printf("[PASS] test_modbus_rtu_and_crc\n");
}

void test_five_modes_and_interlocks() {
  MockCanBus can;
  MockModbus modbus;
  MockClock clock;
  HybridController ctrl(can, modbus, clock);

  OperatorInputs in{};
  BmsTelemetry bms{};
  PowertrainTelemetry pt{};

  // 1. IDLE at standstill
  auto cmd = ctrl.tick(in, bms, pt);
  assert(cmd.mode == ControllerMode::IDLE);

  // 2. Latch FORWARD at standstill, then drive ELECTRIC_ONLY (N2 = 350 kW, <= 30 mph)
  in.direction = Direction::FORWARD;
  in.throttle_notch = 2U;
  pt.speed_mph_x10 = 0U;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.mode == ControllerMode::ELECTRIC_ONLY);
  assert(cmd.active_direction == Direction::FORWARD);

  // Standstill reverser interlock: trying to flip to REVERSE at 25.0 mph stays locked to FORWARD!
  pt.speed_mph_x10 = 250U;
  in.direction = Direction::REVERSE;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.active_direction == Direction::FORWARD);
  assert(cmd.reverser_locked == true);

  // 3. HYBRID_ASSIST when speed > 30 mph or N7 + uphill grade
  in.direction = Direction::FORWARD;
  pt.speed_mph_x10 = 550U;
  in.throttle_notch = 7U;
  in.track_grade_pct_x10 = 25;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.mode == ControllerMode::HYBRID_ASSIST);
  assert(cmd.target_diesel_kw > 0);

  // 4. REGEN_BRAKING: brake overrides throttle; low-speed fade (<8 mph) and high-SOC taper (>85%)
  in.brake_pct = 80U;
  pt.speed_mph_x10 = 400U;  // 40 mph -> full 1,000 kW regen cap (80% of 1500 = 1200 -> 1000 regen + 200 friction)
  bms.soc_pct_x10 = 600U;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.mode == ControllerMode::REGEN_BRAKING);
  assert(cmd.target_battery_kw == -1000);
  assert(cmd.friction_brake_kw == 200);

  // At 4.5 mph (halfway between 1 and 8 mph), regen acceptance drops to 50%, friction makes up rest
  pt.speed_mph_x10 = 45U;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.target_battery_kw == -500);
  assert(cmd.friction_brake_kw == 700);

  // At 91.5% SOC (halfway between 85% and 98%) at 40 mph, regen tapers smoothly to 50%
  pt.speed_mph_x10 = 400U;
  bms.soc_pct_x10 = 915U;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.target_battery_kw == -500);

  // 5. DIESEL_SELF_CHARGE hysteresis: <= 20% latches ON, stays ON at 28%, exits at >= 35%
  in.brake_pct = 0U;
  in.track_grade_pct_x10 = 0;
  in.throttle_notch = 2U;
  pt.speed_mph_x10 = 150U;
  bms.soc_pct_x10 = 190U;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.mode == ControllerMode::DIESEL_SELF_CHARGE);
  assert(cmd.self_charge_latched == true);

  bms.soc_pct_x10 = 280U;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.mode == ControllerMode::DIESEL_SELF_CHARGE);

  bms.soc_pct_x10 = 360U;
  cmd = ctrl.tick(in, bms, pt);
  assert(cmd.mode == ControllerMode::ELECTRIC_ONLY);
  assert(cmd.self_charge_latched == false);

  std::printf("[PASS] test_five_modes_and_interlocks\n");
}

void test_dual_lpf_turbo_lag_fill() {
  MockCanBus can;
  MockModbus modbus;
  MockClock clock;
  HybridController ctrl(can, modbus, clock);

  OperatorInputs in{};
  in.direction = Direction::FORWARD;
  in.throttle_notch = 8U;
  in.track_grade_pct_x10 = 30;  // +3% grade -> 3,640 kW demand
  BmsTelemetry bms{};
  bms.soc_pct_x10 = 720U;
  PowertrainTelemetry pt{};
  pt.speed_mph_x10 = 0U;

  // Latch FORWARD at standstill then cruise at 58 mph
  (void)ctrl.tick(in, bms, pt);
  pt.speed_mph_x10 = 580U;

  int16_t prev_diesel = ctrl.last_command().diesel_kw_cmd;
  for (int i = 0; i < 15; ++i) {
    auto c = ctrl.tick(in, bms, pt);
    // Diesel strictly respects 450 kW/s slew cap (<= 23 kW per 50 ms tick)
    assert((c.diesel_kw_cmd - prev_diesel) <= 23);
    prev_diesel = c.diesel_kw_cmd;
  }

  // After 0.8 s, battery (tau = 400 ms) has surged smoothly higher than slow diesel (tau = 3000 ms) to fill turbo lag!
  const auto mid = ctrl.last_command();
  assert(mid.battery_kw_cmd > mid.diesel_kw_cmd);
  assert(mid.diesel_rpm_cmd >= 275U);

  // After 10 seconds (200 ticks), diesel catches up to steady-state (~2,640 kW) and battery settles back (~1,000 kW)
  for (int i = 0; i < 200; ++i) {
    (void)ctrl.tick(in, bms, pt);
  }
  const auto steady = ctrl.last_command();
  assert(steady.diesel_kw_cmd > 2500);
  assert(steady.diesel_rpm_cmd > 900U);

  std::printf("[PASS] test_dual_lpf_turbo_lag_fill\n");
}

}  // namespace

int main() {
  test_j1939_roundtrip();
  test_modbus_rtu_and_crc();
  test_five_modes_and_interlocks();
  test_dual_lpf_turbo_lag_fill();
  std::printf("ALL 4 REALISTIC HYBRID FREIGHT CONTROLLER TEST SUITES PASSED.\n");
  return 0;
}
