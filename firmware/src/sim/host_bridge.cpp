#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <poll.h>
#include <string>
#include <unistd.h>
#include <vector>

#include "control/hybrid_controller.hpp"
#include "hal/can_bus.hpp"
#include "hal/clock.hpp"
#include "hal/modbus_slave.hpp"
#include "protocols/j1939_codec.hpp"
#include "protocols/modbus_rtu.hpp"

namespace {

using namespace ztr::hybrid;

class SimCanBus final : public ICanBus {
 public:
  bool send(const CanFrame& frame) override {
    if (tx_log_.size() < 24U) {
      tx_log_.push_back(frame);
    }
    return true;
  }

  bool receive(CanFrame& out_frame) override {
    (void)out_frame;
    return false;
  }

  const std::vector<CanFrame>& tx_log() const { return tx_log_; }
  void clear_tx_log() { tx_log_.clear(); }

 private:
  std::vector<CanFrame> tx_log_;
};

struct ModbusExchange {
  std::vector<uint8_t> tx;
  std::vector<uint8_t> rx;
  bool crc_valid = true;
  std::string label;
};

class SimModbusInterface final : public IModbusInterface {
 public:
  size_t read_frame(uint8_t* out_buf, size_t max_len) override {
    if (pending_rx_.empty()) {
      return 0U;
    }
    const size_t n = std::min(max_len, pending_rx_.size());
    std::memcpy(out_buf, pending_rx_.data(), n);
    last_rx_ = pending_rx_;
    pending_rx_.clear();
    return n;
  }

  bool write_frame(const uint8_t* data, size_t len) override {
    last_tx_.assign(data, data + len);
    return true;
  }

  void enqueue_request(const std::vector<uint8_t>& frame, const std::string& label, bool crc_ok) {
    pending_rx_ = frame;
    pending_label_ = label;
    pending_crc_ok_ = crc_ok;
    last_rx_.clear();
    last_tx_.clear();
  }

  bool consume_exchange(ModbusExchange& out) {
    if (last_rx_.empty()) {
      return false;
    }
    out.rx = last_rx_;
    out.tx = last_tx_;
    out.crc_valid = pending_crc_ok_;
    out.label = pending_label_;
    last_rx_.clear();
    last_tx_.clear();
    return true;
  }

 private:
  std::vector<uint8_t> pending_rx_;
  std::vector<uint8_t> last_rx_;
  std::vector<uint8_t> last_tx_;
  std::string pending_label_;
  bool pending_crc_ok_ = true;
};

class SimClock final : public IClock {
 public:
  uint32_t millis() const override { return now_ms_; }
  void advance(uint32_t dt_ms) { now_ms_ += dt_ms; }

 private:
  uint32_t now_ms_ = 0U;
};

std::string bytes_to_hex(const uint8_t* data, size_t len) {
  static constexpr char kHex[] = "0123456789ABCDEF";
  std::string out;
  out.reserve(len * 3U);
  for (size_t i = 0U; i < len; ++i) {
    if (i > 0U) out.push_back(' ');
    out.push_back(kHex[(data[i] >> 4U) & 0x0FU]);
    out.push_back(kHex[data[i] & 0x0FU]);
  }
  return out;
}

bool extract_json_string(const std::string& json, const char* key, std::string& out) {
  const std::string pat = std::string("\"") + key + "\"";
  const size_t pos = json.find(pat);
  if (pos == std::string::npos) return false;
  const size_t colon = json.find(':', pos + pat.size());
  if (colon == std::string::npos) return false;
  const size_t q1 = json.find('"', colon + 1U);
  if (q1 == std::string::npos) return false;
  const size_t q2 = json.find('"', q1 + 1U);
  if (q2 == std::string::npos) return false;
  out = json.substr(q1 + 1U, q2 - q1 - 1U);
  return true;
}

bool extract_json_double(const std::string& json, const char* key, double& out) {
  const std::string pat = std::string("\"") + key + "\"";
  const size_t pos = json.find(pat);
  if (pos == std::string::npos) return false;
  const size_t colon = json.find(':', pos + pat.size());
  if (colon == std::string::npos) return false;
  size_t start = colon + 1U;
  while (start < json.size() && (json[start] == ' ' || json[start] == '\t')) {
    ++start;
  }
  if (start >= json.size()) return false;
  char* endptr = nullptr;
  const double val = std::strtod(json.c_str() + start, &endptr);
  if (endptr == json.c_str() + start) return false;
  out = val;
  return true;
}

bool extract_json_bool(const std::string& json, const char* key, bool& out) {
  const std::string pat = std::string("\"") + key + "\"";
  const size_t pos = json.find(pat);
  if (pos == std::string::npos) return false;
  const size_t colon = json.find(':', pos + pat.size());
  if (colon == std::string::npos) return false;
  const size_t t_pos = json.find("true", colon + 1U);
  const size_t f_pos = json.find("false", colon + 1U);
  const size_t comma = json.find_first_of(",}", colon + 1U);
  if (t_pos != std::string::npos && (comma == std::string::npos || t_pos < comma)) {
    out = true;
    return true;
  }
  if (f_pos != std::string::npos && (comma == std::string::npos || f_pos < comma)) {
    out = false;
    return true;
  }
  return false;
}

std::vector<uint8_t> build_modbus_read(uint8_t addr, uint8_t fc, uint16_t start_reg, uint16_t count) {
  std::vector<uint8_t> f(8U, 0U);
  f[0] = addr;
  f[1] = fc;
  f[2] = static_cast<uint8_t>((start_reg >> 8U) & 0xFFU);
  f[3] = static_cast<uint8_t>(start_reg & 0xFFU);
  f[4] = static_cast<uint8_t>((count >> 8U) & 0xFFU);
  f[5] = static_cast<uint8_t>(count & 0xFFU);
  modbus::append_crc16(f.data(), 6U);
  return f;
}

std::vector<uint8_t> build_modbus_write_single(uint8_t addr, uint16_t reg, uint16_t val) {
  std::vector<uint8_t> f(8U, 0U);
  f[0] = addr;
  f[1] = modbus::kFcWriteSingleRegister;
  f[2] = static_cast<uint8_t>((reg >> 8U) & 0xFFU);
  f[3] = static_cast<uint8_t>(reg & 0xFFU);
  f[4] = static_cast<uint8_t>((val >> 8U) & 0xFFU);
  f[5] = static_cast<uint8_t>(val & 0xFFU);
  modbus::append_crc16(f.data(), 6U);
  return f;
}

struct PlantState {
  OperatorInputs inputs{};
  BmsTelemetry bms{};
  PowertrainTelemetry pt{};
  double soc_f = 72.0;
  double cell_temp_f = 30.0;
  double coolant_temp_f = 66.0;
  double speed_mph = 0.0;

  void reset() {
    inputs = OperatorInputs{};
    bms = BmsTelemetry{};
    pt = PowertrainTelemetry{};
    soc_f = 72.0;
    cell_temp_f = 30.0;
    coolant_temp_f = 66.0;
    speed_mph = 0.0;
  }

  void update_from_command(const ControllerCommand& cmd, double dt_s) {
    // 1.5 MWh (1,500 kWh) battery pack dynamics (8x live demo scale so SOC shifts visibly)
    const double pack_v = 700.0 + (soc_f / 100.0) * 90.0 - (cmd.battery_kw_cmd * 0.02);
    bms.pack_voltage_x10 = static_cast<uint16_t>(std::clamp(pack_v * 10.0, 6400.0, 8200.0));
    const double current_a = (pack_v > 100.0) ? (cmd.battery_kw_cmd * 1000.0 / pack_v) : 0.0;
    bms.pack_current_a = static_cast<int16_t>(std::clamp(current_a, -1600.0, 1600.0));

    // 1,500 kWh = 5,400,000 kWs
    const double demo_scale = 8.0;
    const double delta_soc_pct = -(cmd.battery_kw_cmd * dt_s * demo_scale) / 54000.0;
    soc_f = std::clamp(soc_f + delta_soc_pct, 8.0, 99.5);
    bms.soc_pct_x10 = static_cast<uint16_t>(soc_f * 10.0);

    const double heat = (std::abs(cmd.battery_kw_cmd) / 1000.0) * 0.25;
    const double cool = (cell_temp_f - 28.0) * 0.05;
    cell_temp_f = std::clamp(cell_temp_f + (heat - cool) * dt_s, 22.0, 50.0);
    bms.max_cell_temp_c_x10 = static_cast<int16_t>(cell_temp_f * 10.0);

    // Freight locomotive physics:
    // 1. Adhesion-limited constant torque (<= 12 mph) transitioning to constant power (F = P / v) up to 80 mph.
    // 2. Opposed by Davis train resistance (rolling + flange + v^2 aero drag) and track grade gravity.
    const double v_eff = std::max(speed_mph, 12.0);
    double tractive_effort = 0.0;
    if (cmd.mode != ControllerMode::REGEN_BRAKING) {
      const double motor_kw = static_cast<double>(cmd.diesel_kw_cmd + cmd.battery_kw_cmd);
      if (motor_kw > 0.0) {
        tractive_effort = motor_kw / v_eff;
      }
    }

    const double davis_resistance = 5.0 + (0.12 * speed_mph) + (0.003773 * speed_mph * speed_mph);
    const double grade_pct = inputs.track_grade_pct_x10 / 10.0;
    const double grade_force = grade_pct * 4.2;

    double brake_force = 0.0;
    if (inputs.brake_pct > 0U && speed_mph > 0.05) {
      const double regen_kw = std::max(0.0, -static_cast<double>(cmd.battery_kw_cmd));
      const double total_brake_kw = regen_kw + static_cast<double>(cmd.friction_brake_kw);
      brake_force = (total_brake_kw / std::max(speed_mph, 8.0)) + (inputs.brake_pct * 0.25);
    }

    const double net_force = tractive_effort - davis_resistance - grade_force - brake_force;
    const double accel_mph_s = net_force * 0.032;
    if (speed_mph <= 0.1 && net_force <= 0.0) {
      speed_mph = 0.0;
    } else {
      speed_mph = std::clamp(speed_mph + accel_mph_s * dt_s, 0.0, 80.0);
    }

    pt.speed_mph_x10 = static_cast<uint16_t>(speed_mph * 10.0);
    pt.diesel_rpm = cmd.diesel_rpm_cmd;

    const double target_coolant = (cmd.diesel_kw_cmd > 15) ? 85.0 : 62.0;
    coolant_temp_f += (target_coolant - coolant_temp_f) * 0.06 * dt_s;
    pt.coolant_temp_c_x10 = static_cast<int16_t>(coolant_temp_f * 10.0);
  }
};

void handle_command(const std::string& line,
                    PlantState& plant,
                    SimModbusInterface& modbus_if,
                    HybridController& ctrl) {
  std::string cmd_name;
  if (!extract_json_string(line, "cmd", cmd_name)) {
    return;
  }

  if (cmd_name == "set_inputs") {
    double v = 0.0;
    std::string s;
    if (extract_json_double(line, "throttle_notch", v)) {
      plant.inputs.throttle_notch = static_cast<uint8_t>(std::clamp(v, 0.0, 8.0));
    }
    if (extract_json_double(line, "brake_pct", v)) {
      plant.inputs.brake_pct = static_cast<uint8_t>(std::clamp(v, 0.0, 100.0));
    }
    if (extract_json_string(line, "direction", s)) {
      if (s == "FWD") plant.inputs.direction = Direction::FORWARD;
      else if (s == "REV") plant.inputs.direction = Direction::REVERSE;
      else plant.inputs.direction = Direction::NEUTRAL;
    }
  } else if (cmd_name == "preset") {
    std::string name;
    if (!extract_json_string(line, "name", name)) return;
    if (name == "yard_switch") {
      plant.inputs.direction = Direction::FORWARD;
      plant.inputs.throttle_notch = 2U;
      plant.inputs.brake_pct = 0U;
      plant.inputs.track_grade_pct_x10 = 0;
      if (plant.soc_f < 40.0) plant.soc_f = 72.0;
      plant.speed_mph = std::min(plant.speed_mph, 18.0);
      if (plant.speed_mph < 4.0) plant.speed_mph = 12.0;
    } else if (name == "mainline_cruise") {
      plant.inputs.direction = Direction::FORWARD;
      plant.inputs.throttle_notch = 6U;
      plant.inputs.brake_pct = 0U;
      plant.inputs.track_grade_pct_x10 = 0;
      if (plant.soc_f < 40.0) plant.soc_f = 72.0;
      if (plant.speed_mph < 35.0) plant.speed_mph = 48.0;
    } else if (name == "high_grade_pull") {
      plant.inputs.direction = Direction::FORWARD;
      plant.inputs.throttle_notch = 8U;
      plant.inputs.brake_pct = 0U;
      plant.inputs.track_grade_pct_x10 = 30;  // +3.0% steep mountain grade
      if (plant.soc_f < 40.0) plant.soc_f = 72.0;
      if (plant.speed_mph < 45.0) plant.speed_mph = 58.0;
    } else if (name == "downhill_regen") {
      plant.inputs.direction = Direction::FORWARD;
      plant.inputs.throttle_notch = 0U;
      plant.inputs.brake_pct = 75U;
      plant.inputs.track_grade_pct_x10 = -25;  // -2.5% downhill slope
      if (plant.speed_mph < 30.0) plant.speed_mph = 52.0;
    } else if (name == "low_soc_charge") {
      plant.inputs.direction = Direction::FORWARD;
      plant.inputs.throttle_notch = 2U;
      plant.inputs.brake_pct = 0U;
      plant.inputs.track_grade_pct_x10 = 0;
      plant.soc_f = 19.0;
    }
    plant.bms.soc_pct_x10 = static_cast<uint16_t>(plant.soc_f * 10.0);
    plant.pt.speed_mph_x10 = static_cast<uint16_t>(plant.speed_mph * 10.0);
    ctrl.set_direction_for_scenario(plant.inputs.direction);
  } else if (cmd_name == "set_soc") {
    double soc = 72.0;
    if (extract_json_double(line, "soc_pct", soc)) {
      plant.soc_f = std::clamp(soc, 8.0, 99.5);
      plant.bms.soc_pct_x10 = static_cast<uint16_t>(plant.soc_f * 10.0);
    }
  } else if (cmd_name == "modbus_write") {
    double reg_d = 0.0;
    double val_d = 0.0;
    bool corrupt = false;
    (void)extract_json_bool(line, "corrupt_crc", corrupt);
    if (extract_json_double(line, "reg", reg_d) && extract_json_double(line, "val", val_d)) {
      const uint16_t reg = static_cast<uint16_t>(reg_d);
      const uint16_t val = static_cast<uint16_t>(val_d);
      auto frame = build_modbus_write_single(modbus::kDefaultSlaveAddress, reg, val);
      std::string label = "FC 0x06 Write Reg 0x000" + std::to_string(reg) + " = " + std::to_string(val);
      if (corrupt) {
        frame.back() ^= 0xFFU;
        label += " (CORRUPTED CRC)";
      }
      modbus_if.enqueue_request(frame, label, !corrupt);
    }
  } else if (cmd_name == "modbus_corrupt_test") {
    auto frame = build_modbus_read(modbus::kDefaultSlaveAddress, modbus::kFcReadInputRegisters,
                                   modbus::kRegInputBase, 8U);
    frame.back() ^= 0x5AU;
    modbus_if.enqueue_request(frame, "FC 0x04 Poll (Corrupted CRC Test)", false);
  } else if (cmd_name == "reset_sim") {
    plant.reset();
    ctrl.reset_state();
  }
}

void emit_telemetry_json(uint32_t ts_ms,
                         const PlantState& plant,
                         const ControllerCommand& cmd,
                         const HybridController& ctrl,
                         const SimCanBus& can,
                         SimModbusInterface& modbus_if) {
  const auto& em = ctrl.emissions();
  const auto& slave = ctrl.modbus_slave();
  const auto& regs = slave.registers();

  std::string out;
  out.reserve(2048U);
  char buf[2048];

  std::snprintf(
      buf, sizeof(buf),
      "{\"ts_ms\":%u,\"tick\":%u,\"mode\":\"%s\",\"mode_id\":%u,"
      "\"inputs\":{\"notch\":%u,\"brake_pct\":%u,\"direction\":\"%s\",\"active_direction\":\"%s\",\"reverser_locked\":%s,\"grade_pct\":%.1f},"
      "\"power\":{\"traction_kw\":%d,\"target_diesel_kw\":%d,\"diesel_kw\":%d,"
      "\"target_battery_kw\":%d,\"battery_kw\":%d,\"friction_brake_kw\":%d,\"diesel_rpm\":%u,"
      "\"speed_mph\":%.1f,\"coolant_c\":%.1f,\"lpf_tau_ms\":%u,\"ramp_rate_kws\":%u,"
      "\"batt_lpf_tau_ms\":%u,\"batt_ramp_kws\":%u},"
      "\"bms\":{\"soc_pct\":%.1f,\"pack_v\":%.1f,\"pack_a\":%d,\"max_cell_c\":%.1f,"
      "\"self_charge_latched\":%s},",
      ts_ms, ctrl.tick_count(), mode_to_cstr(cmd.mode), static_cast<unsigned>(cmd.mode),
      static_cast<unsigned>(plant.inputs.throttle_notch),
      static_cast<unsigned>(plant.inputs.brake_pct),
      direction_to_cstr(plant.inputs.direction),
      direction_to_cstr(cmd.active_direction),
      cmd.reverser_locked ? "true" : "false",
      static_cast<double>(plant.inputs.track_grade_pct_x10) / 10.0,
      static_cast<int>(cmd.traction_kw_cmd),
      static_cast<int>(cmd.target_diesel_kw),
      static_cast<int>(cmd.diesel_kw_cmd),
      static_cast<int>(cmd.target_battery_kw),
      static_cast<int>(cmd.battery_kw_cmd),
      static_cast<int>(cmd.friction_brake_kw),
      static_cast<unsigned>(cmd.diesel_rpm_cmd),
      static_cast<double>(plant.pt.speed_mph_x10) / 10.0,
      static_cast<double>(plant.pt.coolant_temp_c_x10) / 10.0,
      static_cast<unsigned>(cmd.lpf_tau_ms),
      static_cast<unsigned>(cmd.max_ramp_kw_per_sec),
      static_cast<unsigned>(cmd.batt_lpf_tau_ms),
      static_cast<unsigned>(cmd.batt_ramp_kw_per_sec),
      static_cast<double>(plant.bms.soc_pct_x10) / 10.0,
      static_cast<double>(plant.bms.pack_voltage_x10) / 10.0,
      static_cast<int>(plant.bms.pack_current_a),
      static_cast<double>(plant.bms.max_cell_temp_c_x10) / 10.0,
      cmd.self_charge_latched ? "true" : "false");
  out += buf;

  std::snprintf(
      buf, sizeof(buf),
      "\"emissions\":{\"fuel_saved_l\":%.3f,\"co2_avoided_kg\":%.3f,"
      "\"baseline_fuel_l\":%.3f,\"hybrid_fuel_l\":%.3f,\"reduction_pct\":%.1f},",
      static_cast<double>(em.cumulative_fuel_saved_ml) / 1000.0,
      static_cast<double>(em.cumulative_co2_avoided_g) / 1000.0,
      static_cast<double>(em.baseline_fuel_ml) / 1000.0,
      static_cast<double>(em.hybrid_fuel_ml) / 1000.0,
      static_cast<double>(em.instant_fuel_reduction_pct_x10) / 10.0);
  out += buf;

  out += "\"can_frames\":[";
  const auto& frames = can.tx_log();
  for (size_t i = 0U; i < frames.size(); ++i) {
    if (i > 0U) out.push_back(',');
    const uint32_t pgn = j1939::extract_pgn(frames[i].id);
    const uint8_t sa = j1939::extract_sa(frames[i].id);
    const std::string hex = bytes_to_hex(frames[i].data.data(), frames[i].dlc);
    std::snprintf(buf, sizeof(buf),
                  "{\"id\":\"0x%08X\",\"pgn\":\"0x%04X\",\"sa\":\"0x%02X\",\"hex\":\"%s\"}",
                  frames[i].id, pgn, static_cast<unsigned>(sa), hex.c_str());
    out += buf;
  }
  out += "],";

  std::snprintf(
      buf, sizeof(buf),
      "\"modbus\":{\"crc_errors\":%u,\"valid_frames\":%u,\"exceptions\":%u,"
      "\"holding\":[%u,%u,%u],"
      "\"input\":[%u,%u,%u,%u,%u,%u,%u,%u]",
      slave.crc_error_count(), slave.valid_frame_count(), slave.exception_count(),
      regs.holding[0], regs.holding[1], regs.holding[2],
      regs.input[0], regs.input[1], regs.input[2], regs.input[3],
      regs.input[4], regs.input[5], regs.input[6], regs.input[7]);
  out += buf;

  ModbusExchange ex{};
  if (modbus_if.consume_exchange(ex)) {
    const std::string rx_hex = bytes_to_hex(ex.rx.data(), ex.rx.size());
    const std::string tx_hex =
        ex.tx.empty() ? std::string("NO RESPONSE (CRC DROPPED)") : bytes_to_hex(ex.tx.data(), ex.tx.size());
    std::snprintf(buf, sizeof(buf),
                  ",\"exchange\":{\"label\":\"%s\",\"rx\":\"%s\",\"tx\":\"%s\",\"crc_ok\":%s}",
                  ex.label.c_str(), rx_hex.c_str(), tx_hex.c_str(),
                  ex.crc_valid ? "true" : "false");
    out += buf;
  }
  out += "}}\n";

  std::fwrite(out.data(), 1U, out.size(), stdout);
  std::fflush(stdout);
}

}  // namespace

int main() {
  SimCanBus can;
  SimModbusInterface modbus_if;
  SimClock clock;
  HybridController controller(can, modbus_if, clock);
  PlantState plant;

  std::string line_buf;
  auto next_tick = std::chrono::steady_clock::now();

  while (true) {
    while (true) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_tick) {
        break;
      }
      const auto rem_ms = std::chrono::duration_cast<std::chrono::milliseconds>(next_tick - now).count();
      struct pollfd pfd {};
      pfd.fd = STDIN_FILENO;
      pfd.events = POLLIN;
      const int rc = ::poll(&pfd, 1, static_cast<int>(std::max<long long>(1, rem_ms)));
      if (rc > 0 && (pfd.revents & POLLIN) != 0) {
        char chunk[1024];
        const ssize_t n = ::read(STDIN_FILENO, chunk, sizeof(chunk));
        if (n <= 0) {
          return 0;
        }
        line_buf.append(chunk, static_cast<size_t>(n));
        size_t nl = std::string::npos;
        while ((nl = line_buf.find('\n')) != std::string::npos) {
          const std::string cmd_line = line_buf.substr(0U, nl);
          line_buf.erase(0U, nl + 1U);
          if (!cmd_line.empty()) {
            handle_command(cmd_line, plant, modbus_if, controller);
          }
        }
      } else if (rc > 0 && (pfd.revents & (POLLHUP | POLLERR)) != 0) {
        return 0;
      }
    }

    if ((controller.tick_count() % 10U) == 0U) {
      const auto poll_frame = build_modbus_read(modbus::kDefaultSlaveAddress,
                                                modbus::kFcReadInputRegisters,
                                                modbus::kRegInputBase, 8U);
      modbus_if.enqueue_request(poll_frame, "FC 0x04 Read Input Regs (0x0010..0x0017)", true);
    }

    can.clear_tx_log();
    const ControllerCommand cmd = controller.tick(plant.inputs, plant.bms, plant.pt);
    plant.update_from_command(cmd, 0.05);

    emit_telemetry_json(clock.millis(), plant, cmd, controller, can, modbus_if);

    clock.advance(kControlLoopPeriodMs);
    next_tick += std::chrono::milliseconds(kControlLoopPeriodMs);
  }

  return 0;
}
