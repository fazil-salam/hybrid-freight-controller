# High Efficiency Hybrid Electric Controller for Freight Train

Zero-heap **C++17** hybrid-electric freight locomotive supervisory controller paired with a **zero-dependency Node.js RFC 6455 WebSocket bridge** and a **light-mode interactive web showcase** using ZTR Control Systems' brand palette.

## 1. Powertrain & Control Specifications
- **Diesel Prime Mover:** `3,000 kW` (`0 to 1,050 RPM`)
- **Traction Battery Pack:** `1.5 MWh` (`1,500 kWh`, `+/- 1,000 kW` discharge/regen)
- **Maximum Freight Speed:** `80.0 mph`
- **Operator Cab Levers (Strictly 3 Inputs):**
  1. **Direction Lever:** `REV` / `NEUT` / `FWD`
  2. **Throttle Lever:** `N0` to `N8`
  3. **Brake Lever:** `0%` to `100%`
- **5 Clean Operating Modes:**
  1. `IDLE` (`NEUT` or `N0` + `0%` brake)
  2. `ELECTRIC_ONLY` (`FWD/REV`, `N1-N3`, speed `<= 30.0 mph`, flat/light load, SOC healthy; `100%` battery propulsion)
  3. `HYBRID_ASSIST` (`FWD/REV`, `N4-N8` or speed `> 30.0 mph` or uphill grade; smooth blend of Diesel + Battery)
  4. `REGEN_BRAKING` (`Brake > 0%` while moving; captures up to `1,000 kW` into the battery, diesel ramps to `0 kW`)
  5. `DIESEL_SELF_CHARGE` (`SOC <= 20.0%` latches ON until `SOC >= 35.0%`; diesel powers traction + `500 kW` recharge)
- **Smooth Power Transition Filter:** 1st-order discrete IIR Low-Pass Filter (`tau = 2.0 s`, `dt = 0.05 s`) + slew-rate limiter (`600 kW/s`) applied to both Diesel kW and Battery kW to eliminate sudden engine/battery jumps.

## 2. Industrial Protocol Stack
- **CAN / SAE J1939 (29-bit Extended IDs):**
  - `PGN 0xFF10` (`CAB_TRACTION_CMD`, SA `0x11`): Throttle notch, brake %, direction, mode, scenario grade %, traction kW, speed mph.
  - `PGN 0xFF11` (`BATTERY_PACK_STATUS`, SA `0x22`): SOC %, pack voltage, pack current, max cell temp C, alive counter.
  - `PGN 0xFF12` (`DIESEL_POWERTRAIN`, SA `0x10`): Diesel RPM, smoothed diesel kW, smoothed battery kW, instant fuel rate, coolant temp.
- **Modbus RTU Slave (`0x01`, CRC-16 `0xA001`):**
  - Holding Registers (`FC 0x03/0x06`): `0x0000` `LpfTauMs` (`500..5000`), `0x0001` `MaxRampRateKwPerSec` (`100..2000`), `0x0002` `SelfChargeEnterSocX10` (`150..250`).
  - Input Registers (`FC 0x04`): `0x0010..0x0017` (`SpeedMphX10`, `SocPctX10`, `DieselKw`, `BatteryKwOffset2000`, `TractionKwOffset2000`, `DieselRpm`, `ControllerMode`, `FuelReductionPctX10`).
- **Ethernet / WebSocket (20 Hz):** Streams live telemetry, raw CAN/Modbus hex frames, and fuel/CO2 savings to the browser UI.

## 3. Build, Test & Run

```bash
chmod +x run.sh
make -C firmware clean all test
./run.sh
```
