'use strict';

(() => {
  const wsProto = window.location.protocol === 'https:' ? 'wss:' : 'ws:';
  const basePath = window.location.pathname.endsWith('/')
    ? window.location.pathname
    : window.location.pathname.replace(/\/[^/]*$/, '/');
  const wsUrl = `${wsProto}//${window.location.host}${basePath}ws`;

  const GITHUB_BLOB_BASE =
    'https://github.com/fazil-salam/hybrid-freight-controller/blob/main/';

  const SOURCE_FILES = [
    ['HAL Interface', 'firmware/include/hal/types.hpp', 'Fixed-size POD telemetry structs, 5 ControllerMode enums, 3,000 kW / 1.5 MWh / 80 mph constants'],
    ['HAL Interface', 'firmware/include/hal/can_bus.hpp', 'Pure-virtual ICanBus interface (STM32H7 FDCAN target)'],
    ['HAL Interface', 'firmware/include/hal/modbus_slave.hpp', 'Pure-virtual IModbusInterface (STM32H7 USART/RS-485 target)'],
    ['HAL Interface', 'firmware/include/hal/clock.hpp', 'Pure-virtual IClock 1 ms monotonic timer (TIM/SysTick)'],
    ['Protocol Codec', 'firmware/include/protocols/j1939_codec.hpp', '29-bit SAE J1939 PGN 0xFF10, 0xFF11, 0xFF12 declarations'],
    ['Protocol Codec', 'firmware/src/protocols/j1939_codec.cpp', 'Zero-heap binary CAN packing and unpacking'],
    ['Protocol Codec', 'firmware/include/protocols/modbus_rtu.hpp', 'Modbus RTU slave register bank (0x0000-0x0002, 0x0010-0x0017)'],
    ['Protocol Codec', 'firmware/src/protocols/modbus_rtu.cpp', 'CRC-16 (0xA001), FC 0x03/0x04/0x06 handlers, exception frames'],
    ['Control Core', 'firmware/include/control/hybrid_controller.hpp', '50 ms deterministic controller + 1st-order IIR LPF header'],
    ['Control Core', 'firmware/src/control/hybrid_controller.cpp', '5 modes, SOC hysteresis, asymmetric dual-LPF (diesel 3s / batt 0.4s), reverser lock, CO2 estimator'],
    ['Plant Simulator', 'firmware/src/sim/host_bridge.cpp', 'Adhesion + Davis resistance 80 mph physics, 5 presets, 20 Hz JSON bridge'],
    ['Unit Tests', 'firmware/tests/test_hybrid_controller.cpp', '4 C++17 test suites: J1939, Modbus CRC-16, 5 modes/interlocks, dual-LPF turbo-lag fill'],
    ['Build & CI', 'firmware/Makefile', 'C++17 build + test runner (-Wall -Wextra -Werror -O2)'],
    ['Build & CI', 'firmware/CMakeLists.txt', 'Cross-platform CMake + CTest build configuration'],
    ['WebSocket Bridge', 'bridge/server.js', 'Zero-dependency Node.js HTTP + RFC 6455 WebSocket server'],
    ['Web Dashboard', 'web/index.html', '4-tab light-mode UI using ZTR brand palette'],
    ['Web Dashboard', 'web/styles.css', 'Responsive ZTR light-mode styling and physical train levers'],
    ['Web Dashboard', 'web/app.js', '20 Hz WebSocket client, draggable levers, LPF canvas waveform']
  ];

  const HOLDING_NAMES = [
    ['0x0000', 'DieselLpfTauMs (500..5000 ms)'],
    ['0x0001', 'DieselMaxRampKwPerSec (100..2000)'],
    ['0x0002', 'SelfChargeEnterSocX10 (150..250)']
  ];

  const INPUT_NAMES = [
    ['0x0010', 'SpeedMphX10 (0..800)'],
    ['0x0011', 'SocPctX10 (0..1000)'],
    ['0x0012', 'DieselKw (0..3000)'],
    ['0x0013', 'BatteryKwOffset2000'],
    ['0x0014', 'TractionKwOffset2000'],
    ['0x0015', 'DieselRpm (0..1050)'],
    ['0x0016', 'ControllerMode (0..4)'],
    ['0x0017', 'FuelReductionPctX10']
  ];

  let ws = null;
  let reconnectTimer = null;
  let canPaused = false;
  let pgnFilter = 'ALL';
  let activeLeverDrag = false;
  const canHistory = [];
  const MAX_CAN_ROWS = 48;

  // Waveform history (~8 seconds at 20 Hz = 160 samples)
  const waveHistory = [];
  const MAX_WAVE_SAMPLES = 160;

  const $ = (id) => document.getElementById(id);

  function sendCmd(obj) {
    if (ws && ws.readyState === WebSocket.OPEN) {
      ws.send(JSON.stringify(obj));
    }
  }

  function setWsStatus(state, text) {
    const dot = $('wsStatusDot');
    const lbl = $('wsStatusText');
    if (dot) {
      dot.classList.remove('live', 'err');
      if (state === 'live') dot.classList.add('live');
      if (state === 'err') dot.classList.add('err');
    }
    if (lbl) lbl.textContent = text;
  }

  function connectWs() {
    setWsStatus('connecting', 'CONNECTING...');
    ws = new WebSocket(wsUrl);

    ws.onopen = () => setWsStatus('live', 'LIVE 20 Hz');
    ws.onmessage = (evt) => {
      try {
        renderTelemetry(JSON.parse(evt.data));
      } catch (_err) {
        // ignore malformed packet
      }
    };
    ws.onclose = () => {
      setWsStatus('err', 'DISCONNECTED - RETRYING');
      clearTimeout(reconnectTimer);
      reconnectTimer = setTimeout(connectWs, 1200);
    };
    ws.onerror = () => setWsStatus('err', 'SOCKET ERROR');
  }

  function switchTab(tabId) {
    document.querySelectorAll('.tab-btn').forEach((b) => {
      b.classList.toggle('active', b.getAttribute('data-tab') === tabId);
    });
    document.querySelectorAll('.tab-panel').forEach((p) => {
      p.classList.toggle('active', p.id === tabId);
    });
  }

  function renderTelemetry(d) {
    const mode = d.mode || 'IDLE';
    const badge = $('headerModeBadge');
    badge.textContent = mode;
    badge.className = `mode-badge mode-${mode}`;

    $('metaSpeed').textContent = `${d.power.speed_mph.toFixed(1)} mph`;
    $('metaSoc').textContent = `${d.bms.soc_pct.toFixed(1)}%`;
    $('metaTau').textContent = `${d.power.lpf_tau_ms} ms`;

    // SVG Freight Train Updates
    $('diagramScenarioChip').textContent =
      `GRADE: ${d.inputs.grade_pct.toFixed(1)}% | MODE: ${mode}`;
    $('svgDieselKw').textContent = `${d.power.diesel_kw} kW`;
    $('svgDieselRpm').textContent = `${d.power.diesel_rpm} RPM | Target: ${d.power.target_diesel_kw} kW`;
    $('svgTractionKw').textContent = `${d.power.traction_kw} kW`;
    $('svgSpeed').textContent = `${d.power.speed_mph.toFixed(1)} / 80.0 mph | ${d.inputs.active_direction || d.inputs.direction}`;
    $('svgControllerMode').textContent = `MODE: ${mode} | tau = ${d.power.lpf_tau_ms} / ${d.power.batt_lpf_tau_ms || 400} ms`;

    const lockBadge = $('reverserLockBadge');
    if (lockBadge) {
      lockBadge.classList.toggle('hidden', !d.inputs.reverser_locked);
    }

    const socPct = Math.max(0, Math.min(100, d.bms.soc_pct));
    $('svgSocFill').setAttribute('width', String(Math.round((socPct / 100) * 166)));
    $('svgSocFill').setAttribute('fill', socPct <= 20 ? '#F78B21' : '#6CBE44');
    $('svgSocText').textContent = `${socPct.toFixed(1)}%`;
    $('svgBatteryKw').textContent = `${d.power.battery_kw} kW | ${d.bms.pack_v.toFixed(1)} V`;
    $('svgBatteryTarget').textContent = `Target: ${d.power.target_battery_kw} kW | ${d.bms.pack_a} A`;

    const flowDiesel = $('flowDiesel');
    flowDiesel.classList.toggle('flow-active', d.power.diesel_kw > 20);

    const flowBatt = $('flowBattery');
    flowBatt.classList.remove('flow-active', 'flow-reverse');
    if (d.power.battery_kw > 15) {
      flowBatt.classList.add('flow-active');  // Battery -> Traction
    } else if (d.power.battery_kw < -15) {
      flowBatt.classList.add('flow-reverse'); // Regen / Self-Charge -> Battery
    }

    // KPIs
    $('kpiSpeed').textContent = `${d.power.speed_mph.toFixed(1)} mph`;
    $('kpiGrade').textContent = `Track Grade: ${d.inputs.grade_pct.toFixed(1)}%`;
    $('kpiDiesel').textContent = `${d.power.diesel_kw} kW`;
    $('kpiDieselRpm').textContent = `${d.power.diesel_rpm} RPM | Target ${d.power.target_diesel_kw} kW`;
    $('kpiBattery').textContent = `${d.power.battery_kw} kW`;
    $('kpiPackCurrent').textContent = (d.power.friction_brake_kw > 0)
      ? `${d.bms.pack_a} A | Air/Grid Brake: ${d.power.friction_brake_kw} kW`
      : `${d.bms.pack_a} A @ ${d.bms.pack_v.toFixed(1)} V`;
    $('emReductionPct').textContent = `${d.emissions.reduction_pct.toFixed(1)}%`;
    $('emSavedPair').textContent =
      `${d.emissions.fuel_saved_l.toFixed(3)} L | ${d.emissions.co2_avoided_kg.toFixed(3)} kg CO2`;
    $('hysteresisBadge').textContent = d.bms.self_charge_latched
      ? 'HYSTERESIS: SELF-CHARGE LATCHED (<35%)'
      : 'HYSTERESIS: NORMAL';

    // Sync lever visuals when not actively dragging
    if (!activeLeverDrag) {
      updateDirectionVisual(d.inputs.active_direction || d.inputs.direction);
      updateThrottleVisual(d.inputs.notch);
      updateBrakeVisual(d.inputs.brake_pct);
    }

    // Update LPF Waveform (plot steady requested traction demand vs smoothed diesel & green battery)
    waveHistory.push({
      target: d.power.traction_kw,
      diesel: d.power.diesel_kw,
      battery: d.power.battery_kw
    });
    if (waveHistory.length > MAX_WAVE_SAMPLES) {
      waveHistory.shift();
    }
    drawLpfWaveform();

    // CAN Monitor
    if (!canPaused && Array.isArray(d.can_frames)) {
      for (const f of d.can_frames) {
        canHistory.unshift({ ts: d.ts_ms, ...f });
      }
      if (canHistory.length > MAX_CAN_ROWS) {
        canHistory.length = MAX_CAN_ROWS;
      }
      renderCanTable();
    }

    // Modbus Inspector
    if (d.modbus) {
      $('mbCounters').textContent =
        `Valid: ${d.modbus.valid_frames} | CRC Err: ${d.modbus.crc_errors} | Ex: ${d.modbus.exceptions}`;
      if (d.modbus.exchange) {
        $('mbExchangeLabel').textContent = d.modbus.exchange.label;
        $('mbRxHex').textContent = d.modbus.exchange.rx;
        $('mbTxHex').textContent = d.modbus.exchange.tx;
        const crcBadge = $('mbCrcBadge');
        if (d.modbus.exchange.crc_ok) {
          crcBadge.textContent = 'CRC-16 OK';
          crcBadge.className = 'mono-chip green-chip';
        } else {
          crcBadge.textContent = 'CRC REJECTED (FRAME DROPPED)';
          crcBadge.className = 'mono-chip orange-chip';
        }
      }
      renderModbusTables(d.modbus.holding, d.modbus.input);
    }
  }

  function updateDirectionVisual(dir) {
    $('valDirection').textContent = dir;
    const topPct = dir === 'FWD' ? 12 : dir === 'REV' ? 88 : 50;
    $('dirHandle').style.top = `${topPct}%`;
    document.querySelectorAll('#dirLever .detent-lbl').forEach((btn) => {
      btn.classList.toggle('active', btn.getAttribute('data-dir') === dir);
    });
  }

  function updateThrottleVisual(notch) {
    const pct = (notch / 8) * 100;
    $('valNotch').textContent = `N${notch}`;
    $('throttleHandle').style.top = `${100 - pct}%`;
    $('throttleFill').style.height = `${pct}%`;
  }

  function updateBrakeVisual(brakePct) {
    $('valBrake').textContent = `${brakePct}%`;
    $('brakeHandle').style.top = `${100 - brakePct}%`;
    $('brakeFill').style.height = `${brakePct}%`;
  }

  function drawLpfWaveform() {
    const canvas = $('lpfCanvas');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    const w = canvas.width;
    const h = canvas.height;

    ctx.clearRect(0, 0, w, h);

    // Y range: -1200 kW (bottom) to +3800 kW (top)
    const minKw = -1200;
    const maxKw = 3800;
    const mapY = (kw) => h - ((kw - minKw) / (maxKw - minKw)) * (h - 20) - 10;

    // Horizontal grid lines
    ctx.strokeStyle = '#E2E8F0';
    ctx.lineWidth = 1;
    for (const kw of [-1000, 0, 1000, 2000, 3000]) {
      const y = mapY(kw);
      ctx.beginPath();
      ctx.moveTo(42, y);
      ctx.lineTo(w - 8, y);
      ctx.stroke();

      ctx.fillStyle = '#64748B';
      ctx.font = '10px JetBrains Mono, monospace';
      ctx.fillText(`${kw}`, 4, y + 3);
    }

    // Zero line emphasis
    const yZero = mapY(0);
    ctx.strokeStyle = '#94A3B8';
    ctx.beginPath();
    ctx.moveTo(42, yZero);
    ctx.lineTo(w - 8, yZero);
    ctx.stroke();

    if (waveHistory.length < 2) return;

    const plotLine = (key, color, dashed = false) => {
      ctx.save();
      ctx.strokeStyle = color;
      ctx.lineWidth = dashed ? 1.8 : 2.6;
      if (dashed) ctx.setLineDash([5, 4]);
      ctx.beginPath();
      for (let i = 0; i < waveHistory.length; i += 1) {
        const x = 44 + (i / (MAX_WAVE_SAMPLES - 1)) * (w - 54);
        const y = mapY(waveHistory[i][key]);
        if (i === 0) ctx.moveTo(x, y);
        else ctx.lineTo(x, y);
      }
      ctx.stroke();
      ctx.restore();
    };

    plotLine('target', '#64748B', true);
    plotLine('diesel', '#F78B21', false);
    plotLine('battery', '#6CBE44', false);
  }

  function renderCanTable() {
    const tbody = $('canTableBody');
    const rows = canHistory
      .filter((f) => pgnFilter === 'ALL' || f.pgn === pgnFilter)
      .slice(0, 24)
      .map((f) => `<tr><td>${f.ts}</td><td>${f.id}</td><td>${f.pgn}</td><td>${f.sa}</td><td>${f.hex}</td></tr>`)
      .join('');
    tbody.innerHTML = rows;
  }

  function renderModbusTables(holding, input) {
    $('mbHoldingBody').innerHTML = HOLDING_NAMES.map(
      ([addr, name], idx) => `<tr><td>${addr}</td><td>${name}</td><td>${holding[idx]}</td></tr>`
    ).join('');
    $('mbInputBody').innerHTML = INPUT_NAMES.map(
      ([addr, name], idx) => `<tr><td>${addr}</td><td>${name}</td><td>${input[idx]}</td></tr>`
    ).join('');
  }

  function renderSourceFilesTable() {
    const tbody = $('sourceFilesBody');
    if (!tbody) return;
    tbody.innerHTML = SOURCE_FILES.map(([layer, filePath, desc]) => {
      const href = GITHUB_BLOB_BASE + filePath;
      return `<tr>
        <td><span class="mono-chip">${layer}</span></td>
        <td><code>${filePath}</code></td>
        <td>${desc}</td>
        <td><a class="file-link" href="${href}" target="_blank" rel="noopener noreferrer">View Code ↗</a></td>
      </tr>`;
    }).join('');
  }

  function bindVerticalLever(el, onFraction) {
    const handlePointer = (clientY) => {
      const slot = el.querySelector('.lever-slot');
      const rect = slot.getBoundingClientRect();
      const frac = Math.max(0, Math.min(1, 1 - (clientY - rect.top) / rect.height));
      onFraction(frac);
    };

    el.addEventListener('pointerdown', (e) => {
      if (e.target.closest('.detent-lbl')) return;
      activeLeverDrag = true;
      el.setPointerCapture(e.pointerId);
      handlePointer(e.clientY);
    });

    el.addEventListener('pointermove', (e) => {
      if (!activeLeverDrag || !el.hasPointerCapture(e.pointerId)) return;
      handlePointer(e.clientY);
    });

    const endDrag = (e) => {
      if (activeLeverDrag) {
        activeLeverDrag = false;
        if (el.hasPointerCapture(e.pointerId)) {
          el.releasePointerCapture(e.pointerId);
        }
      }
    };
    el.addEventListener('pointerup', endDrag);
    el.addEventListener('pointercancel', endDrag);
  }

  function bindUiEvents() {
    document.querySelectorAll('.tab-btn').forEach((btn) => {
      btn.addEventListener('click', () => switchTab(btn.getAttribute('data-tab')));
    });

    document.querySelectorAll('.preset-btn').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('.preset-btn').forEach((b) => b.classList.remove('active'));
        btn.classList.add('active');
        sendCmd({ cmd: 'preset', name: btn.getAttribute('data-preset') });
      });
    });

    $('btnResetSim').addEventListener('click', () => {
      document.querySelectorAll('.preset-btn').forEach((b) => b.classList.remove('active'));
      waveHistory.length = 0;
      sendCmd({ cmd: 'reset_sim' });
    });

    // Lever 1: Direction
    document.querySelectorAll('#dirLever .detent-lbl').forEach((btn) => {
      btn.addEventListener('click', () => {
        const dir = btn.getAttribute('data-dir');
        updateDirectionVisual(dir);
        sendCmd({ cmd: 'set_inputs', direction: dir });
      });
    });

    let lastDirSent = '';
    bindVerticalLever($('dirLever'), (frac) => {
      const dir = frac > 0.66 ? 'FWD' : frac < 0.33 ? 'REV' : 'NEUT';
      updateDirectionVisual(dir);
      if (dir !== lastDirSent) {
        lastDirSent = dir;
        sendCmd({ cmd: 'set_inputs', direction: dir });
      }
    });

    // Lever 2: Throttle N0..N8
    let lastNotchSent = -1;
    bindVerticalLever($('throttleLever'), (frac) => {
      const notch = Math.round(frac * 8);
      updateThrottleVisual(notch);
      if (notch !== lastNotchSent) {
        lastNotchSent = notch;
        sendCmd({ cmd: 'set_inputs', throttle_notch: notch });
      }
    });

    // Lever 3: Brake 0..100%
    let lastBrakeSent = -1;
    bindVerticalLever($('brakeLever'), (frac) => {
      const brake = Math.round((frac * 100) / 5) * 5;
      updateBrakeVisual(brake);
      if (brake !== lastBrakeSent) {
        lastBrakeSent = brake;
        sendCmd({ cmd: 'set_inputs', brake_pct: brake });
      }
    });

    // CAN Filter
    document.querySelectorAll('[data-pgn-filter]').forEach((btn) => {
      btn.addEventListener('click', () => {
        document.querySelectorAll('[data-pgn-filter]').forEach((b) => b.classList.remove('active'));
        btn.classList.add('active');
        pgnFilter = btn.getAttribute('data-pgn-filter');
        renderCanTable();
      });
    });

    $('btnCanPause').addEventListener('click', () => {
      canPaused = !canPaused;
      $('btnCanPause').textContent = canPaused ? 'Resume' : 'Pause';
      $('btnCanPause').classList.toggle('active', canPaused);
    });

    $('btnCanClear').addEventListener('click', () => {
      canHistory.length = 0;
      renderCanTable();
    });

    // Modbus Tuning Controls
    $('btnMbWriteTau').addEventListener('click', () => {
      const val = Math.max(500, Math.min(5000, Number($('mbTauInput').value) || 3000));
      sendCmd({ cmd: 'modbus_write', reg: 0, val });
    });

    $('btnMbWriteRamp').addEventListener('click', () => {
      const val = Math.max(100, Math.min(2000, Number($('mbRampInput').value) || 450));
      sendCmd({ cmd: 'modbus_write', reg: 1, val });
    });

    $('btnMbCorruptCrc').addEventListener('click', () => {
      sendCmd({ cmd: 'modbus_corrupt_test' });
    });
  }

  document.addEventListener('DOMContentLoaded', () => {
    renderSourceFilesTable();
    bindUiEvents();
    drawLpfWaveform();
    connectWs();
  });
})();
