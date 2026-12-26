(() => {
  'use strict';

  // =========================================================================
  // 1. HARDWARE METADATA (Exact match to HARDWARE_DESIGN.md & sentinel_fc.ino)
  // =========================================================================
  const HW_INFO = {
    fc: {
      title: 'ESP32-S3 DevKitC-1',
      role: 'Flight Controller MCU • 250 Hz Loop',
      desc: 'Runs the complementary attitude filter, cascaded PID stabilization, X-quad motor mixer, battery <20% autonomous RTH failsafe, and local Wi-Fi AP HTTP/JSON server at 192.168.4.1.',
      pins: 'GPIO1–21 (no USB/flash)',
      volt: '3.3V Logic (5V in)',
      bus: 'I²C / SPI / UART / PWM',
      faultable: false,
    },
    imu: {
      title: 'MPU6050 IMU (GY-521)',
      role: '3-Axis Gyro + 3-Axis Accelerometer',
      desc: 'Provides angular rates and gravity vector at 250 Hz for roll/pitch stabilization. If disconnected or faulted, sentinel_fc.ino locks out arming for safety.',
      pins: 'GPIO8 SDA, GPIO9 SCL',
      volt: '3.3V (Addr 0x68)',
      bus: 'I²C 400 kHz',
      faultable: true,
    },
    tof: {
      title: 'VL53L1X Time-of-Flight',
      role: 'Downward Altitude Rangefinder (0–4 m)',
      desc: 'Measures exact height above the floor for indoor altitude hold and soft landing alignment onto the Auto-Charging Dock.',
      pins: 'GPIO8 SDA, GPIO9 SCL',
      volt: '3.3V (Addr 0x29)',
      bus: 'I²C 400 kHz',
      faultable: true,
    },
    flow: {
      title: 'PMW3901 Optical Flow',
      role: 'GPS-Denied X/Y Velocity Sensor',
      desc: 'Tracks downward floor surface texture motion to compute drift-free horizontal velocity (Vx, Vy) indoors without GPS satellites.',
      pins: 'GPIO10–13 (CS/MOSI/SCK/MISO)',
      volt: '3.3V',
      bus: 'SPI',
      faultable: true,
    },
    lidar: {
      title: 'RPLIDAR C1 / A1M8',
      role: '360° 2D Scanning LiDAR',
      desc: 'Scans walls and pillars in a horizontal plane around the drone. Reports minimum clearance; triggers gentle retreat bias when distance < 0.85 m.',
      pins: 'GPIO17 TX, GPIO18 RX',
      volt: '5V Power / 3.3V UART',
      bus: 'UART1 (115200+)',
      faultable: true,
    },
    cam: {
      title: 'ESP32-CAM (OV2640)',
      role: 'Surveillance Camera & Motion Detector',
      desc: 'Monitors the forward 76° FOV zone for movement. On detection, sends "MOTION:<ZONE>\\n" over UART2 to flash alerts, sound the buzzer, and log events.',
      pins: 'GPIO15 TX, GPIO16 RX',
      volt: '5V Power / 3.3V UART',
      bus: 'UART2 (115200)',
      faultable: true,
    },
    esc: {
      title: '4-in-1 25A Brushless ESC',
      role: 'Electronic Speed Controller',
      desc: 'Converts 3.3V 400 Hz PWM signals (1000–2000 µs) from the ESP32-S3 X-quad mixer into high-current 3-phase drive for all four brushless motors.',
      pins: 'GPIO4–7 (S1–S4)',
      volt: 'VBAT 11.1–12.6V',
      bus: 'PWM 400 Hz',
      faultable: true,
    },
    m1: { title: 'Motor M1 — Front-Right (CCW)', role: 'Brushless Propulsion', desc: 'Counter-clockwise thrust motor. Mixer: base - roll + pitch + yaw.', pins: 'GPIO4 → ESC S1', volt: '3-Phase ESC', bus: 'PWM', faultable: false },
    m2: { title: 'Motor M2 — Rear-Right (CW)', role: 'Brushless Propulsion', desc: 'Clockwise thrust motor. Mixer: base - roll - pitch - yaw.', pins: 'GPIO5 → ESC S2', volt: '3-Phase ESC', bus: 'PWM', faultable: false },
    m3: { title: 'Motor M3 — Rear-Left (CCW)', role: 'Brushless Propulsion', desc: 'Counter-clockwise thrust motor. Mixer: base + roll - pitch + yaw.', pins: 'GPIO6 → ESC S3', volt: '3-Phase ESC', bus: 'PWM', faultable: false },
    m4: { title: 'Motor M4 — Front-Left (CW)', role: 'Brushless Propulsion', desc: 'Clockwise thrust motor. Mixer: base + roll + pitch - yaw.', pins: 'GPIO7 → ESC S4', volt: '3-Phase ESC', bus: 'PWM', faultable: false },
    bec: {
      title: '5V / 3A Buck BEC + Dividers',
      role: 'Regulated Logic Power & ADC Scaling',
      desc: 'Steps 3S LiPo (11.1–12.6V) down to clean 5V for the ESP32-S3, LiDAR, CAM, and buzzer. Two 100kΩ/22kΩ voltage dividers scale VBAT & dock voltage safely into 0–2.27V for ADC1.',
      pins: 'GPIO1 (BAT), GPIO2 (DOCK)',
      volt: '5.0V Out / 2.27V ADC max',
      bus: 'PWR + ADC1',
      faultable: false,
    },
    battery: {
      title: '3S LiPo Pack + 3S BMS',
      role: 'Main Flight Energy Storage (1800 mAh)',
      desc: 'Supplies high-current XT30 power to the ESC and BEC. Integrated 3S BMS balances cells and protects against overcharge/over-discharge during autonomous dock charging.',
      pins: 'XT30 → ESC / BEC / Div',
      volt: '9.9V (0%) – 12.6V (100%)',
      bus: 'VBAT Power',
      faultable: false,
    },
    buzzer: {
      title: '5V Active Piezo Buzzer + LED',
      role: 'Intrusion Alarm & Visual State Indicator',
      desc: 'Buzzer driven through a 2N2222 NPN transistor + 1kΩ base resistor on GPIO14 so the ESP32 pin isn’t overloaded. LED on GPIO21 blinks state/alert heartbeats.',
      pins: 'GPIO14 (Buzzer), GPIO21 (LED)',
      volt: '5V Buzzer / 3.3V Base',
      bus: 'Digital GPIO',
      faultable: true,
    },
    dock: {
      title: 'Auto-Charging Dock + Pogo Pins',
      role: '12.6V CC/CV Corner Base Station',
      desc: 'Spring-loaded landing skid pogo pins mate with copper dock plates. An SS34/1N5822 Schottky diode blocks reverse current before feeding the 3S BMS.',
      pins: 'GPIO2 DOCK_ADC Detect',
      volt: '12.6V CC/CV Regulated',
      bus: 'CHG Power Path',
      faultable: false,
    },
  };

  // Wiring definitions rendered cleanly on SVG layer
  const WIRES = [
    // Power & ground
    { bus: 'PWR', color: '#f97316', w: 3.2, d: 'M 109 424 L 109 358', label: 'VBAT → BEC' },
    { bus: 'PWR', color: '#f97316', w: 3.6, d: 'M 184 466 L 414 466', label: 'VBAT (XT30) → 4-in-1 ESC' },
    { bus: 'PWR', color: '#fb923c', w: 2.2, d: 'M 178 296 L 230 296', label: '5V → LiDAR' },
    { bus: 'PWR', color: '#fb923c', w: 2.2, d: 'M 178 286 L 200 286 L 200 232 L 402 232 L 402 246', label: '5V → ESP32-S3' },
    { bus: 'PWR', color: '#fb923c', w: 2.0, d: 'M 178 280 L 188 280 L 188 78 L 422 78', label: '5V → ESP32-CAM' },
    // Charging path (Dock → Diode → BMS → LiPo)
    { bus: 'CHG', color: '#22c55e', w: 3.0, d: 'M 390 584 L 109 584 L 109 512', label: '12.6V Dock → SS34 Diode → 3S BMS' },
    { bus: 'ADC', color: '#eab308', w: 1.8, d: 'M 178 334 L 210 334 L 210 364 L 402 364', label: 'GPIO1 BAT_ADC (0–2.27V)' },
    { bus: 'ADC', color: '#facc15', w: 1.7, d: 'M 310 564 L 218 564 L 218 370 L 402 370', label: 'GPIO2 DOCK_ADC' },
    // ESC PWM (GPIO4–7) & motor 3-phase wires
    { bus: 'PWM', color: '#f59e0b', w: 2.2, d: 'M 468 385 L 468 426', label: 'PWM G4' },
    { bus: 'PWM', color: '#f59e0b', w: 2.2, d: 'M 482 385 L 482 426', label: 'PWM G5' },
    { bus: 'PWM', color: '#f59e0b', w: 2.2, d: 'M 496 385 L 496 426', label: 'PWM G6' },
    { bus: 'PWM', color: '#f59e0b', w: 2.2, d: 'M 510 385 L 510 426', label: 'PWM G7' },
    { bus: 'PWM', color: '#fcd34d', w: 2.4, d: 'M 566 442 L 600 442 L 770 156', label: '3φ M1' },
    { bus: 'PWM', color: '#fcd34d', w: 2.4, d: 'M 566 462 L 748 492', label: '3φ M2' },
    { bus: 'PWM', color: '#fcd34d', w: 2.4, d: 'M 414 462 L 234 492', label: '3φ M3' },
    { bus: 'PWM', color: '#fcd34d', w: 2.4, d: 'M 414 442 L 380 442 L 210 156', label: '3φ M4' },
    // I2C Bus (GPIO8/9 -> MPU6050 & VL53L1X)
    { bus: 'I2C', color: '#a78bfa', w: 2.2, d: 'M 578 262 L 618 262', label: 'I²C SDA/SCL → MPU6050' },
    { bus: 'I2C', color: '#a78bfa', w: 2.2, d: 'M 578 326 L 618 326', label: 'I²C SDA/SCL → VL53L1X' },
    // SPI Bus (GPIO10–13 -> PMW3901)
    { bus: 'SPI', color: '#f472b6', w: 2.2, d: 'M 402 350 L 384 350 L 384 406 L 366 406', label: 'SPI G10–13 → PMW3901' },
    // UART1 (GPIO17/18 -> RPLIDAR)
    { bus: 'UART1', color: '#22d3ee', w: 2.3, d: 'M 402 308 L 354 308', label: 'UART1 G17/18 ↔ RPLIDAR' },
    // UART2 (GPIO15/16 -> ESP32-CAM)
    { bus: 'UART2', color: '#38bdf8', w: 2.3, d: 'M 490 240 L 490 118', label: 'UART2 G15/16 ↔ ESP32-CAM' },
    // GPIO Buzzer & LED
    { bus: 'GPIO', color: '#fb7185', w: 2.2, d: 'M 578 370 L 598 370 L 598 406 L 618 406', label: 'GPIO14/21 → Buzzer + LED' },
  ];

  // =========================================================================
  // 2. SIMULATION STATE (Mirrors sentinel_fc.ino EXACTLY)
  // =========================================================================
  const ESC_MIN_US = 1000;
  const ESC_IDLE_US = 1080;
  const ESC_MAX_US = 2000;
  const BAT_EMPTY_V = 9.9;
  const BAT_FULL_V = 12.6;
  const BAT_LOW_PCT = 20.0;
  const TARGET_HOVER_ALT_M = 0.80;
  const MIN_CLEARANCE_M = 0.85;
  const VDIV_RATIO = 122 / 22;

  const state = {
    selectedId: 'fc',
    busFilter: 'ALL',
    animateSignals: true,
    buzzerAudio: true,
    propsOff: false,

    fsm: 'DISARMED', // DISARMED | PATROL | MANUAL | RETURNING | LANDING | CHARGING | TAKEOFF
    armed: false,
    lowBatLatched: false,
    docked: false,
    motionAlert: false,
    alertUntil: 0,
    alertZone: 'NONE',

    roll: 0,
    pitch: 0,
    yawRate: 0,
    altM: 0,
    lidarMinM: 2.8,
    flowVx: 0,
    flowVy: 0,
    batV: 12.12,
    batPct: 82.2,
    currentA: 0.35,

    cmdRoll: 0,
    cmdPitch: 0,
    cmdYaw: 0,
    cmdThr: 0.45,

    m1: 1000, m2: 1000, m3: 1000, m4: 1000,
    rotorAngle: [0, 0, 0, 0],
    lidarAngle: 0,

    // Hardware faults
    faults: { imu: false, tof: false, flow: false, lidar: false, cam: false, esc: false, buzzer: false },
    // Simulated obstacle distance override (reset to 2.8 on reset)
    simWallDist: 2.8,
  };

  // Telemetry recording buffer (for scope & CSV export)
  const history = [];
  const csvRows = ['time_s,state,armed,bat_v,bat_pct,roll_deg,pitch_deg,alt_m,lidar_min_m,m1_us,m2_us,m3_us,m4_us,alert'];
  let simTime = 0;

  // Web Audio buzzer
  let audioCtx = null;
  let nextBeepMs = 0;
  let beepFlip = false;

  function unlockAudio() {
    if (!audioCtx) {
      const AC = window.AudioContext || window.webkitAudioContext;
      if (AC) audioCtx = new AC();
    }
    if (audioCtx && audioCtx.state === 'suspended') audioCtx.resume().catch(() => {});
  }

  function updateAudio(nowMs) {
    if (!state.buzzerAudio || !state.motionAlert || state.faults.buzzer) return;
    if (!audioCtx || audioCtx.state !== 'running') return;
    if (nowMs < nextBeepMs) return;
    nextBeepMs = nowMs + 260;

    const osc = audioCtx.createOscillator();
    const gain = audioCtx.createGain();
    osc.type = 'sawtooth';
    osc.frequency.setValueAtTime(beepFlip ? 1680 : 1240, audioCtx.currentTime);
    beepFlip = !beepFlip;
    gain.gain.setValueAtTime(0.0001, audioCtx.currentTime);
    gain.gain.linearRampToValueAtTime(0.075, audioCtx.currentTime + 0.015);
    gain.gain.exponentialRampToValueAtTime(0.0001, audioCtx.currentTime + 0.14);
    osc.connect(gain);
    gain.connect(audioCtx.destination);
    osc.start();
    osc.stop(audioCtx.currentTime + 0.16);
  }

  // =========================================================================
  // 3. DOM REFS & LOGGING
  // =========================================================================
  const $ = (id) => document.getElementById(id);

  const wireLayer = $('wireLayer');
  const termLog = $('termLog');
  const scopeCanvas = $('scopeCanvas');
  const scopeCtx = scopeCanvas.getContext('2d');

  function logTerm(msg, cls = '') {
    const div = document.createElement('div');
    div.className = `tline ${cls}`;
    div.textContent = msg;
    termLog.appendChild(div);
    while (termLog.children.length > 90) termLog.firstChild.remove();
    termLog.scrollTop = termLog.scrollHeight;
  }

  // Build SVG wire paths dynamically
  const wireEls = [];
  WIRES.forEach((w) => {
    const p = document.createElementNS('http://www.w3.org/2000/svg', 'path');
    p.setAttribute('d', w.d);
    p.setAttribute('stroke', w.color);
    p.setAttribute('stroke-width', w.w);
    p.setAttribute('class', 'wire-path wire-anim');
    p.setAttribute('data-bus', w.bus);
    p.setAttribute('opacity', '0.82');
    const title = document.createElementNS('http://www.w3.org/2000/svg', 'title');
    title.textContent = `[${w.bus}] ${w.label}`;
    p.appendChild(title);
    wireLayer.appendChild(p);
    wireEls.push(p);
  });

  function applyBusFilter() {
    wireEls.forEach((el) => {
      const match = state.busFilter === 'ALL' || el.getAttribute('data-bus') === state.busFilter;
      el.classList.toggle('dimmed', !match);
      el.classList.toggle('wire-anim', state.animateSignals && match);
    });
  }

  // =========================================================================
  // 4. COMPONENT INSPECTOR & FAULT TOGGLE
  // =========================================================================
  function selectComponent(id) {
    state.selectedId = id;
    document.querySelectorAll('.hw-node').forEach((n) => {
      n.classList.toggle('selected', n.dataset.id === id);
    });
    refreshInspector();
  }

  function refreshInspector() {
    const info = HW_INFO[state.selectedId];
    if (!info) return;
    $('inspTitle').textContent = info.title;
    $('inspRole').textContent = info.role;
    $('inspDesc').textContent = info.desc;
    $('inspPins').textContent = info.pins;
    $('inspVolt').textContent = info.volt;
    $('inspBus').textContent = info.bus;

    const faulted = Boolean(state.faults[state.selectedId]);
    const st = $('inspStatus');
    st.textContent = faulted ? 'FAULTED' : 'ONLINE';
    st.className = `status-tag ${faulted ? 'fault' : 'ok'}`;

    const btn = $('btnToggleFault');
    btn.disabled = !info.faultable;
    btn.classList.toggle('is-faulted', faulted);
    btn.textContent = !info.faultable
      ? 'Core / Passive (Always Connected)'
      : faulted
        ? 'Reconnect / Clear Fault'
        : 'Disconnect / Fault Component';

    let live = 'OK';
    if (faulted) live = 'NO SIGNAL';
    else if (state.selectedId === 'fc') live = `250 Hz • ${state.fsm}`;
    else if (state.selectedId === 'imu') live = `R ${state.roll.toFixed(1)}° P ${state.pitch.toFixed(1)}°`;
    else if (state.selectedId === 'tof') live = `${state.altM.toFixed(2)} m`;
    else if (state.selectedId === 'flow') live = `${state.flowVx.toFixed(2)}, ${state.flowVy.toFixed(2)} m/s`;
    else if (state.selectedId === 'lidar') live = `MIN ${state.lidarMinM.toFixed(2)} m`;
    else if (state.selectedId === 'cam') live = state.motionAlert ? `ALERT: ${state.alertZone}` : 'Monitoring';
    else if (state.selectedId === 'esc') live = `${state.currentA.toFixed(1)} A`;
    else if (state.selectedId === 'battery') live = `${state.batV.toFixed(2)}V (${Math.round(state.batPct)}%)`;
    else if (state.selectedId === 'bec') live = `5.02V | ADC ${(state.batV / VDIV_RATIO).toFixed(2)}V`;
    else if (state.selectedId === 'buzzer') live = state.motionAlert ? 'BEEPING!' : 'IDLE';
    else if (state.selectedId === 'dock') live = state.docked ? 'CHARGING 12.6V' : 'STANDBY';
    else if (['m1', 'm2', 'm3', 'm4'].includes(state.selectedId)) live = `${state[state.selectedId]} µs`;
    $('inspLive').textContent = live;
  }

  document.querySelectorAll('.hw-node').forEach((n) => {
    n.addEventListener('click', () => {
      unlockAudio();
      selectComponent(n.dataset.id);
    });
  });

  $('btnToggleFault').addEventListener('click', () => {
    const id = state.selectedId;
    if (!HW_INFO[id]?.faultable) return;
    setFault(id, !state.faults[id]);
  });

  function setFault(id, on) {
    state.faults[id] = on;
    const node = document.querySelector(`.hw-node[data-id="${id}"]`);
    if (node) node.classList.toggle('faulted', on);
    logTerm(`[FAULT] ${HW_INFO[id].title}: ${on ? 'DISCONNECTED' : 'RECONNECTED'}`, on ? 'err' : 'ok');
    if (id === 'imu' && on && state.armed) {
      disarm('IMU lost — safety lockout');
    }
    if (id === 'esc' && on && state.armed) {
      disarm('ESC fault — motors cut');
    }
    refreshInspector();
  }

  // Bus filter clicks
  document.querySelectorAll('.bus-btn').forEach((b) => {
    b.addEventListener('click', () => {
      state.busFilter = b.dataset.bus;
      document.querySelectorAll('.bus-btn').forEach((x) => x.classList.toggle('active', x === b));
      applyBusFilter();
    });
  });

  // =========================================================================
  // 5. IOT COMMAND API (Matches sentinel_fc.ino endpoints)
  // =========================================================================
  function arm(modeAfter = 'PATROL') {
    unlockAudio();
    if (state.faults.imu) {
      logTerm('GET /arm?v=1 -> BLOCKED (MPU6050 IMU offline!)', 'err');
      return;
    }
    if (state.faults.esc) {
      logTerm('GET /arm?v=1 -> BLOCKED (4-in-1 ESC fault!)', 'err');
      return;
    }
    if (state.batPct < 5) {
      logTerm('GET /arm?v=1 -> BLOCKED (Battery critically low)', 'err');
      return;
    }
    state.docked = false;
    state.armed = true;
    state.fsm = modeAfter;
    logTerm(`GET /arm?v=1 -> 200 OK (ARMED, ${state.fsm})`, 'ok');
  }

  function disarm(reason = 'operator') {
    state.armed = false;
    state.fsm = 'DISARMED';
    state.m1 = state.m2 = state.m3 = state.m4 = ESC_MIN_US;
    logTerm(`GET /arm?v=0 -> DISARMED (${reason})`, 'warn');
  }

  function setMode(m) {
    unlockAudio();
    if (m === 'auto') {
      if (state.armed) state.fsm = 'PATROL';
      $('btnAuto').classList.add('active');
      $('btnManual').classList.remove('active');
      logTerm(`GET /mode?m=auto -> 200 OK (${state.fsm})`, 'ok');
    } else {
      if (state.armed) state.fsm = 'MANUAL';
      $('btnManual').classList.add('active');
      $('btnAuto').classList.remove('active');
      logTerm(`GET /mode?m=manual -> 200 OK (${state.fsm})`, 'ok');
    }
  }

  function triggerRth(reason = 'API /rth') {
    unlockAudio();
    if (!state.armed && state.fsm !== 'CHARGING') {
      logTerm(`GET /rth -> IGNORED (drone disarmed)`, 'warn');
      return;
    }
    if (state.fsm === 'CHARGING') {
      logTerm('GET /rth -> Already docked & CHARGING', 'ok');
      return;
    }
    state.fsm = 'RETURNING';
    logTerm(`GET /rth -> RETURNING TO DOCK (${reason})`, 'warn');
  }

  function triggerMotionAlert(zone = 'ATRIUM') {
    unlockAudio();
    if (state.faults.cam) {
      logTerm('CAM UART2 offline — motion alert dropped!', 'err');
      return;
    }
    state.motionAlert = true;
    state.alertZone = zone.toUpperCase();
    state.alertUntil = performance.now() + 4200;
    logTerm(`UART2 RX: "MOTION:${state.alertZone}\\n" -> BUZZER + ALERT!`, 'err');
  }

  function resetAll() {
    Object.keys(state.faults).forEach((k) => {
      state.faults[k] = false;
      const node = document.querySelector(`.hw-node[data-id="${k}"]`);
      if (node) node.classList.remove('faulted');
    });
    state.fsm = 'DISARMED';
    state.armed = false;
    state.docked = false;
    state.lowBatLatched = false;
    state.motionAlert = false;
    state.alertZone = 'NONE';
    state.roll = 0; state.pitch = 0; state.altM = 0;
    state.batPct = 82.2;
    state.batV = BAT_EMPTY_V + (BAT_FULL_V - BAT_EMPTY_V) * 0.822;
    state.simWallDist = 2.8;
    state.lidarMinM = 2.8;
    state.cmdRoll = 0; state.cmdPitch = 0; state.cmdYaw = 0; state.cmdThr = 0.45;
    $('sldRoll').value = 0; $('sldPitch').value = 0; $('sldYaw').value = 0; $('sldThr').value = 0.45;
    syncSliderLabels();
    logTerm('[SYSTEM] Virtual hardware lab reset to nominal defaults.', 'ok');
    refreshInspector();
  }

  // Buttons
  $('btnArm').addEventListener('click', () => arm($('btnManual').classList.contains('active') ? 'MANUAL' : 'PATROL'));
  $('btnDisarm').addEventListener('click', () => disarm('button'));
  $('btnAuto').addEventListener('click', () => setMode('auto'));
  $('btnManual').addEventListener('click', () => setMode('manual'));
  $('btnRth').addEventListener('click', () => triggerRth('button'));
  $('btnResetLab').addEventListener('click', resetAll);
  $('chkFlowAnim').addEventListener('change', (e) => { state.animateSignals = e.target.checked; applyBusFilter(); });
  $('chkBuzzerAudio').addEventListener('change', (e) => { state.buzzerAudio = e.target.checked; if (e.target.checked) unlockAudio(); });
  $('chkProps').addEventListener('change', (e) => { state.propsOff = e.target.checked; });
  $('btnClearTerm').addEventListener('click', () => { termLog.innerHTML = ''; logTerm('Console cleared.', ''); });

  $('btnPollStatus').addEventListener('click', () => {
    const txt = $('jsonStatus').textContent;
    if (navigator.clipboard) navigator.clipboard.writeText(txt).catch(() => {});
    logTerm('Copied GET /status JSON to clipboard.', 'ok');
  });

  // Export CSV for research report
  $('btnExportCsv').addEventListener('click', () => {
    const blob = new Blob([csvRows.join('\n')], { type: 'text/csv' });
    const url = URL.createObjectURL(blob);
    const a = document.createElement('a');
    a.href = url;
    a.download = `sentinel_drone_telemetry_${Date.now()}.csv`;
    a.click();
    URL.revokeObjectURL(url);
    logTerm(`[EXPORT] Downloaded ${csvRows.length - 1} telemetry rows as CSV.`, 'ok');
  });

  // Virtual stick sliders
  function syncSliderLabels() {
    $('valRoll').textContent = `${state.cmdRoll}°`;
    $('valPitch').textContent = `${state.cmdPitch}°`;
    $('valYaw').textContent = `${state.cmdYaw}°/s`;
    $('valThr').textContent = state.cmdThr.toFixed(2);
  }
  ['sldRoll', 'sldPitch', 'sldYaw', 'sldThr'].forEach((id) => {
    $(id).addEventListener('input', () => {
      state.cmdRoll = Number($('sldRoll').value);
      state.cmdPitch = Number($('sldPitch').value);
      state.cmdYaw = Number($('sldYaw').value);
      state.cmdThr = Number($('sldThr').value);
      syncSliderLabels();
    });
  });

  // Research Scenarios
  document.querySelectorAll('.scen-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      unlockAudio();
      const s = btn.dataset.scen;
      if (s === 'hover') {
        setFault('imu', false);
        arm('PATROL');
        state.simWallDist = 2.8;
      } else if (s === 'intruder') {
        triggerMotionAlert('ATRIUM');
      } else if (s === 'obstacle') {
        if (!state.armed) arm('PATROL');
        state.simWallDist = 0.62;
        logTerm('[TEST] Simulated obstacle at 0.62m -> LiDAR retreat pitch!', 'warn');
      } else if (s === 'lowbat') {
        if (!state.armed) arm('PATROL');
        state.batPct = 18.0;
        state.batV = BAT_EMPTY_V + (BAT_FULL_V - BAT_EMPTY_V) * 0.18;
        state.lowBatLatched = false;
        logTerm('[TEST] Battery dropped to 18% -> watching <20% auto-RTH!', 'warn');
      } else if (s === 'dockcharge') {
        state.armed = false;
        state.docked = true;
        state.fsm = 'CHARGING';
        state.altM = 0;
        state.batPct = Math.min(state.batPct, 35);
        state.batV = BAT_EMPTY_V + (BAT_FULL_V - BAT_EMPTY_V) * (state.batPct / 100);
        logTerm('[TEST] Landed on 12.6V dock -> BMS charging active!', 'ok');
      } else if (s === 'imufault') {
        selectComponent('imu');
        setFault('imu', true);
      } else if (s === 'tiltcut') {
        if (!state.armed) arm('MANUAL');
        state.roll = 61;
        logTerm('[TEST] Injected 61° flip -> checking >55° safety cutoff!', 'err');
      }
    });
  });

  // Command Terminal Parser
  function execCommand(raw) {
    const line = raw.trim();
    if (!line) return;
    logTerm(`> ${line}`, 'cmd');
    const parts = line.split(/\s+/);
    const cmd = parts[0].toLowerCase();
    const arg = parts[1];

    switch (cmd) {
      case 'help':
        logTerm('Commands: status, arm, disarm, mode auto|manual, rth, motion [ZONE], bat <pct>, wall <m>, dock on|off, tilt <r> <p>, thr <0-1>, fault <imu|tof|flow|lidar|cam|esc|buzzer> on|off, reset');
        break;
      case 'status':
        logTerm($('jsonStatus').textContent.replace(/\s+/g, ' '), 'ok');
        break;
      case 'arm':
        arm(arg === 'manual' ? 'MANUAL' : 'PATROL');
        break;
      case 'disarm':
        disarm('command');
        break;
      case 'mode':
        if (arg === 'auto' || arg === 'manual') setMode(arg);
        else logTerm('Usage: mode auto | mode manual', 'warn');
        break;
      case 'rth':
        triggerRth('command');
        break;
      case 'motion':
        triggerMotionAlert(arg || 'CONCOURSE');
        break;
      case 'bat': {
        const v = Math.max(0, Math.min(100, Number(arg)));
        if (Number.isNaN(v)) { logTerm('Usage: bat <0-100>', 'warn'); break; }
        state.batPct = v;
        state.batV = BAT_EMPTY_V + (BAT_FULL_V - BAT_EMPTY_V) * (v / 100);
        state.lowBatLatched = false;
        logTerm(`Battery set to ${v.toFixed(1)}% (${state.batV.toFixed(2)}V)`, 'warn');
        break;
      }
      case 'wall': {
        const d = Math.max(0.2, Math.min(8, Number(arg)));
        if (Number.isNaN(d)) { logTerm('Usage: wall <meters>', 'warn'); break; }
        state.simWallDist = d;
        logTerm(`LiDAR simulated nearest wall = ${d.toFixed(2)}m`, 'ok');
        break;
      }
      case 'dock':
        if (arg === 'on') { state.armed = false; state.docked = true; state.fsm = 'CHARGING'; state.altM = 0; logTerm('Docked & CHARGING on 12.6V pad.', 'ok'); }
        else if (arg === 'off') { state.docked = false; if (state.fsm === 'CHARGING') state.fsm = 'DISARMED'; logTerm('Undocked from charging pad.', 'warn'); }
        else logTerm('Usage: dock on | dock off', 'warn');
        break;
      case 'tilt':
        state.cmdRoll = Math.max(-18, Math.min(18, Number(arg) || 0));
        state.cmdPitch = Math.max(-18, Math.min(18, Number(parts[2]) || 0));
        $('sldRoll').value = state.cmdRoll; $('sldPitch').value = state.cmdPitch;
        syncSliderLabels();
        logTerm(`Manual tilt cmd -> Roll ${state.cmdRoll}°, Pitch ${state.cmdPitch}°`, 'ok');
        break;
      case 'thr':
        state.cmdThr = Math.max(0, Math.min(1, Number(arg) || 0));
        $('sldThr').value = state.cmdThr;
        syncSliderLabels();
        logTerm(`Throttle set to ${state.cmdThr.toFixed(2)}`, 'ok');
        break;
      case 'fault':
        if (arg && arg in state.faults && (parts[2] === 'on' || parts[2] === 'off')) {
          setFault(arg, parts[2] === 'on');
        } else {
          logTerm('Usage: fault <imu|tof|flow|lidar|cam|esc|buzzer> on|off', 'warn');
        }
        break;
      case 'reset':
        resetAll();
        break;
      default:
        logTerm(`Unknown command "${cmd}". Type "help".`, 'err');
    }
  }

  $('termForm').addEventListener('submit', (e) => {
    e.preventDefault();
    const inp = $('termInput');
    execCommand(inp.value);
    inp.value = '';
  });

  // Keyboard shortcuts for manual flight (when not typing in terminal)
  window.addEventListener('keydown', (e) => {
    if (document.activeElement === $('termInput')) return;
    if (!state.armed || state.fsm !== 'MANUAL') return;
    let changed = false;
    if (e.code === 'KeyW' || e.code === 'ArrowUp') { state.cmdPitch = 10; changed = true; }
    if (e.code === 'KeyS' || e.code === 'ArrowDown') { state.cmdPitch = -10; changed = true; }
    if (e.code === 'KeyA' || e.code === 'ArrowLeft') { state.cmdRoll = -10; changed = true; }
    if (e.code === 'KeyD' || e.code === 'ArrowRight') { state.cmdRoll = 10; changed = true; }
    if (changed) {
      $('sldRoll').value = state.cmdRoll;
      $('sldPitch').value = state.cmdPitch;
      syncSliderLabels();
    }
  });
  window.addEventListener('keyup', (e) => {
    if (document.activeElement === $('termInput')) return;
    if (['KeyW', 'KeyS', 'ArrowUp', 'ArrowDown'].includes(e.code)) { state.cmdPitch = 0; $('sldPitch').value = 0; syncSliderLabels(); }
    if (['KeyA', 'KeyD', 'ArrowLeft', 'ArrowRight'].includes(e.code)) { state.cmdRoll = 0; $('sldRoll').value = 0; syncSliderLabels(); }
  });

  // =========================================================================
  // 6. REAL-TIME PHYSICS, MIXER & TELEMETRY LOOP
  // =========================================================================
  let lastT = performance.now();
  let lastSlowT = 0;
  let lastScopeT = 0;

  function stepPhysics(dt, nowMs) {
    simTime += dt;

    // Alert auto-clear
    if (state.motionAlert && nowMs > state.alertUntil) {
      state.motionAlert = false;
    }

    // LiDAR reading & sweep
    state.lidarAngle = (state.lidarAngle + dt * 260) % 360;
    if (!state.faults.lidar) {
      const jitter = Math.sin(simTime * 2.2) * 0.08;
      state.lidarMinM = Math.max(0.2, state.simWallDist + jitter);
    } else {
      state.lidarMinM = 0.0;
    }

    // Battery & Dock FSM (exact sentinel_fc.ino logic)
    if (state.fsm === 'CHARGING') {
      state.armed = false;
      state.docked = true;
      state.altM = 0;
      state.roll *= 0.85;
      state.pitch *= 0.85;
      state.batPct = Math.min(100, state.batPct + dt * 10.5);
      state.currentA = -1.6; // Charging current
      if (state.batPct >= 100) {
        state.batPct = 100;
        state.lowBatLatched = false;
        state.docked = false;
        arm('TAKEOFF');
        logTerm('[FSM] Battery 100%! Auto-launching to resume patrol.', 'ok');
      }
    } else if (state.armed) {
      const drain = 0.55 + (state.currentA * 0.08);
      state.batPct = Math.max(0, state.batPct - dt * drain);
      if (state.batPct < BAT_LOW_PCT && !state.lowBatLatched && state.fsm !== 'RETURNING' && state.fsm !== 'LANDING') {
        state.lowBatLatched = true;
        state.fsm = 'RETURNING';
        logTerm('[FSM] Battery < 20%! Auto-RTH initiated.', 'warn');
      }
    } else {
      state.currentA = 0.35;
    }
    state.batV = BAT_EMPTY_V + (BAT_FULL_V - BAT_EMPTY_V) * (state.batPct / 100);

    // Hard tilt safety cutoff (>55 deg)
    if (state.armed && (Math.abs(state.roll) > 55 || Math.abs(state.pitch) > 55)) {
      disarm('SAFETY: >55° excessive tilt cutoff!');
    }

    // X-Quad Mixer (mirrors sentinel_fc.ino exactly)
    if (state.armed && !state.faults.imu && !state.faults.esc) {
      let targetRoll = 0, targetPitch = 0, targetYaw = 0;
      let baseThr = 1380;

      if (state.fsm === 'MANUAL') {
        targetRoll = state.cmdRoll;
        targetPitch = state.cmdPitch;
        targetYaw = state.cmdYaw;
        baseThr = ESC_IDLE_US + state.cmdThr * 720;
      } else {
        if (!state.faults.lidar && state.lidarMinM < MIN_CLEARANCE_M) {
          targetPitch = -6.0; // Retreat bias
        } else if (state.fsm === 'PATROL') {
          targetPitch = Math.sin(simTime * 0.7) * 3.5;
          targetRoll = Math.cos(simTime * 0.5) * 2.5;
        }
        const targetAlt = state.fsm === 'LANDING' ? 0 : TARGET_HOVER_ALT_M;
        baseThr += (targetAlt - state.altM) * 180;
      }

      // Returning -> Landing -> Charging transitions
      if (state.fsm === 'RETURNING') {
        state.simWallDist = Math.min(2.8, state.simWallDist + dt * 0.6);
        if (Math.sin(simTime * 0.4) > 0.85 || state.altM > 0.7 && (nowMs % 4000) < 60) {
          state.fsm = 'LANDING';
          logTerm('[FSM] Dock beacon acquired -> LANDING.', 'ok');
        }
      }
      if (state.fsm === 'LANDING') {
        state.altM = Math.max(0, state.altM - dt * 0.35);
        if (state.altM <= 0.06) {
          state.altM = 0;
          state.armed = false;
          state.docked = true;
          state.fsm = 'CHARGING';
          logTerm('[FSM] Touched dock pogo pins -> CHARGING...', 'ok');
        }
      } else if (state.fsm === 'TAKEOFF') {
        state.altM = Math.min(TARGET_HOVER_ALT_M, state.altM + dt * 0.45);
        if (state.altM >= TARGET_HOVER_ALT_M - 0.05) {
          state.fsm = 'PATROL';
          logTerm('[FSM] Hover reached -> PATROL resumed.', 'ok');
        }
      } else if (!state.faults.tof) {
        const tgt = state.fsm === 'MANUAL' ? Math.max(0, (state.cmdThr - 0.25) * 2.2) : TARGET_HOVER_ALT_M;
        state.altM += (tgt - state.altM) * Math.min(1, dt * 2.4);
      }

      // Smooth attitude response
      state.roll += (targetRoll - state.roll) * Math.min(1, dt * 4.5);
      state.pitch += (targetPitch - state.pitch) * Math.min(1, dt * 4.5);
      state.yawRate = targetYaw;

      // Optical flow output
      if (!state.faults.flow && state.altM > 0.05) {
        state.flowVx = (state.pitch * 0.09);
        state.flowVy = (state.roll * 0.09);
      } else {
        state.flowVx = 0; state.flowVy = 0;
      }

      // PID output delta around setpoints
      const rollOut = (targetRoll - state.roll) * 2.4 + targetRoll * 2.1;
      const pitchOut = (targetPitch - state.pitch) * 2.4 + targetPitch * 2.1;
      const yawOut = targetYaw * 1.4;
      baseThr = Math.max(ESC_IDLE_US, Math.min(1800, baseThr));

      state.m1 = Math.round(Math.max(ESC_MIN_US, Math.min(ESC_MAX_US, baseThr - rollOut + pitchOut + yawOut)));
      state.m2 = Math.round(Math.max(ESC_MIN_US, Math.min(ESC_MAX_US, baseThr - rollOut - pitchOut - yawOut)));
      state.m3 = Math.round(Math.max(ESC_MIN_US, Math.min(ESC_MAX_US, baseThr + rollOut - pitchOut + yawOut)));
      state.m4 = Math.round(Math.max(ESC_MIN_US, Math.min(ESC_MAX_US, baseThr + rollOut + pitchOut - yawOut)));
      state.currentA = 2.2 + ((state.m1 + state.m2 + state.m3 + state.m4) / 4 - 1000) * 0.011;
    } else {
      state.m1 = state.m2 = state.m3 = state.m4 = ESC_MIN_US;
      state.altM = Math.max(0, state.altM - dt * 0.9);
      state.roll *= 0.92;
      state.pitch *= 0.92;
      state.flowVx = 0; state.flowVy = 0;
    }

    // Spin visual rotors proportional to PWM
    if (!state.propsOff) {
      const ms = [state.m1, state.m2, state.m3, state.m4];
      const dirs = [-1, 1, -1, 1];
      ['m1', 'm2', 'm3', 'm4'].forEach((id, i) => {
        const rpm = Math.max(0, (ms[i] - 1000) / 1000);
        state.rotorAngle[i] = (state.rotorAngle[i] + dirs[i] * rpm * dt * 1600) % 360;
        const el = $(`blades-${id}`);
        if (el) el.setAttribute('transform', `rotate(${state.rotorAngle[i].toFixed(1)})`);
      });
    }

    // Render LiDAR sweep & buzzer ring
    $('lidarSweep').setAttribute('transform', `rotate(${state.lidarAngle.toFixed(1)})`);
    $('lidarHub').setAttribute('fill', state.faults.lidar ? '#ef4444' : state.lidarMinM < MIN_CLEARANCE_M ? '#f59e0b' : '#22d3ee');

    const camCone = $('camConePath');
    camCone.setAttribute('fill', state.motionAlert ? 'url(#fovAlertGrad)' : 'url(#fovGrad)');
    camCone.setAttribute('stroke', state.motionAlert ? '#ef4444' : '#38bdf8');
    camCone.setAttribute('opacity', state.faults.cam ? '0.08' : '1');

    const alertG = $('svgAlertBanner');
    alertG.setAttribute('opacity', state.motionAlert ? (Math.sin(nowMs * 0.015) > 0 ? '1' : '0.65') : '0');
    $('svgAlertText').textContent = `▲ MOTION ALERT — ${state.alertZone}`;

    const buzActive = state.motionAlert && !state.faults.buzzer && Math.sin(nowMs * 0.025) > 0;
    $('svgBuzzerRing').setAttribute('stroke', buzActive ? '#fff' : '#fb7185');
    $('svgBuzzerCore').setAttribute('fill', buzActive ? '#ff1744' : '#fb7185');
    $('svgStatusLed').setAttribute('fill',
      state.motionAlert ? '#ef4444' :
      state.fsm === 'CHARGING' ? '#22c55e' :
      state.fsm === 'RETURNING' ? '#f59e0b' :
      state.armed ? '#4ade80' : '#22d3ee'
    );

    // Horizon indicator
    $('horizonGroup').setAttribute('transform', `translate(0, ${(state.pitch * 0.6).toFixed(1)}) rotate(${(-state.roll).toFixed(1)})`);

    updateAudio(nowMs);
  }

  function syncUi(nowMs) {
    if (nowMs - lastSlowT < 90) return;
    lastSlowT = nowMs;

    // Header & chips
    const fsmEl = $('fsmBadge');
    fsmEl.textContent = state.motionAlert ? 'ALERT' : state.fsm;
    fsmEl.className = `chip chip-state ${state.motionAlert ? 's-alert' : state.fsm === 'CHARGING' ? 's-charging' : state.fsm === 'RETURNING' ? 's-rth' : ''}`;
    $('headerOrb').className = `status-orb ${state.motionAlert ? 'is-alert' : state.fsm === 'CHARGING' ? 'is-charging' : ''}`;
    $('headerBatChip').textContent = `3S: ${state.batV.toFixed(1)}V (${Math.round(state.batPct)}%)`;

    const ab = $('armBadge');
    ab.textContent = state.armed ? 'ARMED' : 'DISARMED';
    ab.className = `mini-chip ${state.armed ? 'armed' : ''}`;

    // SVG live labels
    $('fcLiveText').textContent = `LOOP: 250 Hz • ${state.fsm}`;
    $('imuLiveLbl').textContent = state.faults.imu ? 'IMU OFFLINE!' : `R: ${state.roll.toFixed(1)}°  P: ${state.pitch.toFixed(1)}°`;
    $('horizonLbl').textContent = `R ${state.roll.toFixed(1)}° | P ${state.pitch.toFixed(1)}°`;
    $('tofLiveLbl').textContent = state.faults.tof ? 'ToF OFFLINE!' : `ALT: ${state.altM.toFixed(2)} m`;
    $('flowLiveLbl').textContent = state.faults.flow ? 'FLOW OFFLINE!' : `Vx ${state.flowVx.toFixed(2)} | Vy ${state.flowVy.toFixed(2)}`;
    $('lidarLiveLbl').textContent = state.faults.lidar ? 'UART1 OFFLINE!' : `UART1 • MIN ${state.lidarMinM.toFixed(2)}m`;
    $('buzLiveLbl').textContent = state.faults.buzzer ? 'DISCONNECTED' : state.motionAlert ? 'BEEPING!' : 'IDLE';
    $('escLiveLbl').textContent = state.faults.esc ? 'ESC FAULT!' : `VBAT ${state.batV.toFixed(1)}V • ${state.currentA.toFixed(1)}A`;
    $('adcLiveLbl').textContent = `ADC1: ${(state.batV / VDIV_RATIO).toFixed(2)}V (G1)`;
    $('batLiveLbl').textContent = `${state.batV.toFixed(1)}V • ${Math.round(state.batPct)}%`;
    $('svgBatBar').setAttribute('width', String(Math.max(2, (state.batPct / 100) * 110)));
    $('svgBatBar').setAttribute('fill', state.batPct < 20 ? '#ef4444' : state.batPct < 40 ? '#f59e0b' : '#22c55e');
    $('dockLiveLbl').textContent = state.docked ? `DOCKED • CHARGING (${Math.round(state.batPct)}%)` : 'STANDBY • NOT DOCKED';

    // Motor labels & PWM bars
    ['m1', 'm2', 'm3', 'm4'].forEach((id) => {
      const us = state[id];
      $(`lbl-${id}`).textContent = `${us} µs`;
      $(`pwm-v-${id}`).textContent = String(us);
      $(`pwm-${id}`).style.width = `${Math.max(0, Math.min(100, ((us - 1000) / 1000) * 100))}%`;
    });

    // Live GET /status JSON view
    const statusObj = {
      state: state.fsm,
      armed: state.armed,
      bat_v: Number(state.batV.toFixed(2)),
      bat_pct: Number(state.batPct.toFixed(1)),
      docked: state.docked,
      roll: Number(state.roll.toFixed(1)),
      pitch: Number(state.pitch.toFixed(1)),
      alt_m: Number(state.altM.toFixed(2)),
      lidar_min_m: Number(state.lidarMinM.toFixed(2)),
      alert: state.motionAlert,
      zone: state.alertZone,
    };
    $('jsonStatus').textContent = JSON.stringify(statusObj, null, 2);

    refreshInspector();
  }

  function recordScope(nowMs) {
    if (nowMs - lastScopeT < 250) return;
    lastScopeT = nowMs;

    history.push({ bat: state.batPct, alt: state.altM, lid: state.lidarMinM });
    if (history.length > 90) history.shift();

    csvRows.push([
      simTime.toFixed(2), state.fsm, state.armed ? 1 : 0,
      state.batV.toFixed(2), state.batPct.toFixed(1),
      state.roll.toFixed(1), state.pitch.toFixed(1),
      state.altM.toFixed(2), state.lidarMinM.toFixed(2),
      state.m1, state.m2, state.m3, state.m4,
      state.motionAlert ? 1 : 0,
    ].join(','));
    if (csvRows.length > 2000) csvRows.splice(1, 1);
    $('recCountLbl').textContent = `${csvRows.length - 1} samples`;

    // Draw scope chart
    const W = scopeCanvas.width;
    const H = scopeCanvas.height;
    scopeCtx.clearRect(0, 0, W, H);
    scopeCtx.strokeStyle = 'rgba(56,102,152,0.18)';
    scopeCtx.lineWidth = 1;
    for (let y = 18; y < H; y += 20) {
      scopeCtx.beginPath(); scopeCtx.moveTo(0, y); scopeCtx.lineTo(W, y); scopeCtx.stroke();
    }
    const drawTrace = (fn, color) => {
      if (history.length < 2) return;
      scopeCtx.strokeStyle = color;
      scopeCtx.lineWidth = 1.8;
      scopeCtx.beginPath();
      history.forEach((pt, idx) => {
        const x = (idx / 89) * W;
        const y = H - 6 - Math.max(0, Math.min(1, fn(pt))) * (H - 12);
        if (idx === 0) scopeCtx.moveTo(x, y); else scopeCtx.lineTo(x, y);
      });
      scopeCtx.stroke();
    };
    drawTrace((p) => p.bat / 100, '#22c55e');
    drawTrace((p) => p.alt / 2.0, '#38bdf8');
    drawTrace((p) => p.lid / 5.0, '#22d3ee');
  }

  function loop(now) {
    const dt = Math.min(0.05, Math.max(0.001, (now - lastT) / 1000));
    lastT = now;
    stepPhysics(dt, now);
    syncUi(now);
    recordScope(now);
    requestAnimationFrame(loop);
  }

  // Init
  applyBusFilter();
  selectComponent('fc');
  logTerm('[BOOT] SentinelDrone #SD-01 Virtual HIL Test Bench ready.', 'ok');
  logTerm('Type "help" for research commands or click any module/scenario.', '');
  requestAnimationFrame(loop);
})();
