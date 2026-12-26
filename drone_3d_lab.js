(() => {
  'use strict';

  // =========================================================================
  // 1. HARDWARE CATALOG (Matches HARDWARE_DESIGN.md & sentinel_fc.ino)
  // =========================================================================
  const HW_INFO = {
    fc: { title: 'ESP32-S3 DevKitC-1', role: 'Flight Controller • 250 Hz Loop', desc: 'Runs complementary attitude filter, cascaded PID stabilization, X-quad mixer, battery <20% RTH failsafe, and local Wi-Fi AP HTTP/JSON API (192.168.4.1).', pins: 'GPIO1–21', volt: '3.3V Logic', bus: 'I²C/SPI/UART/PWM', faultable: false },
    imu: { title: 'MPU6050 IMU (GY-521)', role: '3-Axis Gyro + Accelerometer', desc: 'Provides angular rates and gravity vector at 250 Hz. If unplugged or faulted, sentinel_fc.ino locks out arming for safety.', pins: 'G8 SDA, G9 SCL', volt: '3.3V (0x68)', bus: 'I²C 400 kHz', faultable: true },
    tof: { title: 'VL53L1X Time-of-Flight', role: 'Downward Altitude Sensor (0–4 m)', desc: 'Measures exact height above the floor/dock for altitude hold and soft autonomous landing.', pins: 'G8 SDA, G9 SCL', volt: '3.3V (0x29)', bus: 'I²C 400 kHz', faultable: true },
    flow: { title: 'PMW3901 Optical Flow', role: 'GPS-Denied X/Y Velocity', desc: 'Tracks floor texture shift underneath the drone to eliminate indoor drift without GPS satellites.', pins: 'G10–G13 (SPI)', volt: '3.3V', bus: 'SPI', faultable: true },
    lidar: { title: 'RPLIDAR C1 / A1M8', role: '360° 2D Scanning LiDAR', desc: 'Raised top turret gives an unobstructed 360° scan of walls and pillars. Triggers retreat pitch if clearance < 0.85 m.', pins: 'G17 TX, G18 RX', volt: '5V / 3.3V UART', bus: 'UART1', faultable: true },
    cam: { title: 'ESP32-CAM (OV2640)', role: 'Forward Surveillance Camera', desc: 'Monitors 76° forward FOV pyramid. Sends "MOTION:<ZONE>\\n" over UART2 to flash alerts & trigger piezo buzzer.', pins: 'G15 TX, G16 RX', volt: '5V / 3.3V UART', bus: 'UART2', faultable: true },
    esc: { title: '4-in-1 25A Brushless ESC', role: 'Electronic Speed Controller', desc: 'Converts 400 Hz 1000–2000 µs PWM signals from GPIO4–7 into high-current 3-phase motor drive.', pins: 'G4–G7 (S1–S4)', volt: '11.1–12.6V', bus: 'PWM 400 Hz', faultable: true },
    m1: { title: 'Motor M1 — Front-Right (CCW)', role: '1507 Brushless + Duct Guard', desc: 'Mixer: base - roll + pitch + yaw.', pins: 'G4 → ESC S1', volt: '3-Phase', bus: 'PWM', faultable: false },
    m2: { title: 'Motor M2 — Rear-Right (CW)', role: '1507 Brushless + Duct Guard', desc: 'Mixer: base - roll - pitch - yaw.', pins: 'G5 → ESC S2', volt: '3-Phase', bus: 'PWM', faultable: false },
    m3: { title: 'Motor M3 — Rear-Left (CCW)', role: '1507 Brushless + Duct Guard', desc: 'Mixer: base + roll - pitch + yaw.', pins: 'G6 → ESC S3', volt: '3-Phase', bus: 'PWM', faultable: false },
    m4: { title: 'Motor M4 — Front-Left (CW)', role: '1507 Brushless + Duct Guard', desc: 'Mixer: base + roll + pitch - yaw.', pins: 'G7 → ESC S4', volt: '3-Phase', bus: 'PWM', faultable: false },
    bec: { title: '5V / 3A Buck BEC + Dividers', role: 'Logic Power & ADC1 Scaling', desc: 'Steps 3S LiPo down to clean 5V rail for ESP32-S3, LiDAR, CAM, and buzzer. Dual 100kΩ/22kΩ dividers scale voltage for ADC1.', pins: 'G1 BAT, G2 DOCK', volt: '5.0V / 2.27V max', bus: 'PWR + ADC1', faultable: false },
    battery: { title: '3S LiPo Pack + 3S BMS', role: 'Main Flight Battery (1800 mAh)', desc: 'Supplies XT30 flight power. Built-in 3S BMS handles cell balancing and over-charge protection during dock charging.', pins: 'XT30 → ESC/BEC', volt: '9.9V–12.6V', bus: 'VBAT', faultable: false },
    buzzer: { title: '5V Active Buzzer + 2N2222', role: 'Audible Alarm + Status LED', desc: 'Driven via NPN transistor on GPIO14 (1kΩ base resistor) with pulsing alarm waves on intrusion alerts.', pins: 'G14 Buz, G21 LED', volt: '5V / 3.3V', bus: 'GPIO', faultable: true },
    dock: { title: 'Auto-Charging Dock (12.6V)', role: 'Copper Plates + Pogo Pins', desc: 'Spring-loaded landing skid pogo pins mate with +12.6V / GND copper plates through an SS34 Schottky reverse-polarity diode into the 3S BMS.', pins: 'G2 DOCK_ADC', volt: '12.6V CC/CV', bus: 'CHG', faultable: false },
  };

  // =========================================================================
  // 2. SIMULATION & 3D CAMERA STATE
  // =========================================================================
  const ESC_MIN_US = 1000, ESC_IDLE_US = 1080, ESC_MAX_US = 2000;
  const BAT_EMPTY_V = 9.9, BAT_FULL_V = 12.6, BAT_LOW_PCT = 20.0;
  const TARGET_HOVER_ALT_M = 0.80, MIN_CLEARANCE_M = 0.85, VDIV_RATIO = 122 / 22;

  const state = {
    selectedId: 'fc',
    hoveredId: null,
    busFilter: 'ALL',
    showLabels: true,
    autoOrbit: false,
    buzzerAudio: true,
    explode: 0, // 0..1

    fsm: 'DISARMED',
    armed: false,
    lowBatLatched: false,
    docked: false,
    motionAlert: false,
    alertUntil: 0,
    alertZone: 'NONE',

    roll: 0, pitch: 0, yawRate: 0,
    altM: 0, visualAlt: 0,
    lidarMinM: 2.8, simWallDist: 2.8,
    flowVx: 0, flowVy: 0,
    batV: 12.12, batPct: 82.2, currentA: 0.35,

    cmdRoll: 0, cmdPitch: 0, cmdYaw: 0, cmdThr: 0.45,
    m1: 1000, m2: 1000, m3: 1000, m4: 1000,
    rotorAngle: [0, 0, 0, 0],
    lidarAngle: 0,

    faults: { imu: false, tof: false, flow: false, lidar: false, cam: false, esc: false, buzzer: false },
  };

  const cam = {
    yaw: 0.68,      // radians around Y
    pitch: 0.48,    // elevation radians
    targetYaw: 0.68,
    targetPitch: 0.48,
    dist: 6.9,
    targetDist: 6.9,
    fov: 540,
  };

  const history = [];
  const csvRows = ['time_s,state,armed,bat_v,bat_pct,roll_deg,pitch_deg,alt_m,lidar_min_m,m1_us,m2_us,m3_us,m4_us,alert'];
  let simTime = 0;

  // Web Audio buzzer
  let audioCtx = null, nextBeepMs = 0, beepFlip = false;
  function unlockAudio() {
    if (!audioCtx) {
      const AC = window.AudioContext || window.webkitAudioContext;
      if (AC) audioCtx = new AC();
    }
    if (audioCtx && audioCtx.state === 'suspended') audioCtx.resume().catch(() => {});
  }
  function updateAudio(nowMs) {
    if (!state.buzzerAudio || !state.motionAlert || state.faults.buzzer) return;
    if (!audioCtx || audioCtx.state !== 'running' || nowMs < nextBeepMs) return;
    nextBeepMs = nowMs + 260;
    const osc = audioCtx.createOscillator(), g = audioCtx.createGain();
    osc.type = 'sawtooth';
    osc.frequency.setValueAtTime(beepFlip ? 1680 : 1240, audioCtx.currentTime);
    beepFlip = !beepFlip;
    g.gain.setValueAtTime(0.0001, audioCtx.currentTime);
    g.gain.linearRampToValueAtTime(0.07, audioCtx.currentTime + 0.015);
    g.gain.exponentialRampToValueAtTime(0.0001, audioCtx.currentTime + 0.14);
    osc.connect(g); g.connect(audioCtx.destination);
    osc.start(); osc.stop(audioCtx.currentTime + 0.16);
  }

  // =========================================================================
  // 3. DOM REFS & LOGGING
  // =========================================================================
  const $ = (id) => document.getElementById(id);
  const canvas = $('canvas3d');
  const ctx = canvas.getContext('2d');
  const wrap = $('canvasWrap');
  const scopeCanvas = $('scopeCanvas');
  const scopeCtx = scopeCanvas.getContext('2d');
  const termLog = $('termLog');

  let viewW = 800, viewH = 520, dpr = 1;
  function resize3d() {
    const r = wrap.getBoundingClientRect();
    dpr = Math.min(window.devicePixelRatio || 1, 2);
    viewW = Math.max(300, Math.floor(r.width));
    viewH = Math.max(240, Math.floor(r.height));
    canvas.width = Math.floor(viewW * dpr);
    canvas.height = Math.floor(viewH * dpr);
  }
  let resizeRaf = 0;
  function scheduleResize() {
    if (resizeRaf) return;
    resizeRaf = requestAnimationFrame(() => { resizeRaf = 0; resize3d(); });
  }
  window.addEventListener('resize', scheduleResize);
  if (typeof ResizeObserver !== 'undefined') new ResizeObserver(scheduleResize).observe(wrap);
  resize3d();

  function logTerm(msg, cls = '') {
    const div = document.createElement('div');
    div.className = `tline ${cls}`;
    div.textContent = msg;
    termLog.appendChild(div);
    while (termLog.children.length > 90) termLog.firstChild.remove();
    termLog.scrollTop = termLog.scrollHeight;
  }

  // =========================================================================
  // 4. LIGHTWEIGHT 3D MATH & SOFTWARE RENDERER (100% Offline, 60 FPS)
  // =========================================================================
  const LIGHT = normalize3({ x: 0.42, y: 0.84, z: 0.34 });

  function normalize3(v) {
    const l = Math.hypot(v.x, v.y, v.z) || 1;
    return { x: v.x / l, y: v.y / l, z: v.z / l };
  }
  function sub3(a, b) { return { x: a.x - b.x, y: a.y - b.y, z: a.z - b.z }; }
  function cross3(a, b) {
    return { x: a.y * b.z - a.z * b.y, y: a.z * b.x - a.x * b.z, z: a.x * b.y - a.y * b.x };
  }
  function dot3(a, b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

  // Rotate local drone point by Roll (around Z) & Pitch (around X), then lift by visualAlt
  function localToWorld(p, isGround = false) {
    if (isGround) return { x: p.x, y: p.y, z: p.z };
    const r = (-state.roll * Math.PI) / 180;
    const pt = (state.pitch * Math.PI) / 180;
    // Pitch around X
    const cy = Math.cos(pt), sy = Math.sin(pt);
    const y1 = p.y * cy - p.z * sy;
    const z1 = p.y * sy + p.z * cy;
    // Roll around Z
    const cr = Math.cos(r), sr = Math.sin(r);
    const x2 = p.x * cr - y1 * sr;
    const y2 = p.x * sr + y1 * cr;
    return { x: x2, y: y2 + state.visualAlt, z: z1 };
  }

  // Project world point into screen space
  function project(w) {
    const cy = Math.cos(cam.yaw), sy = Math.sin(cam.yaw);
    const cp = Math.cos(cam.pitch), sp = Math.sin(cam.pitch);
    // Rotate world around Y
    const x1 = w.x * cy - w.z * sy;
    const z1 = w.x * sy + w.z * cy;
    // Slight look-at offset centered on drone/dock
    const targetY = 0.08 + state.visualAlt * 0.45;
    const dy = w.y - targetY;
    // Rotate around X (elevation)
    const y2 = dy * cp - z1 * sp;
    const z2 = dy * sp + z1 * cp + cam.dist;
    if (z2 < 0.35) return null;
    const scale = (cam.fov * Math.min(viewW, viewH) / 620) / z2;
    return { x: viewW * 0.5 + x1 * scale, y: viewH * 0.52 - y2 * scale, z: z2, s: scale };
  }

  function hexToRgb(hex) {
    const h = hex.replace('#', '');
    return [parseInt(h.slice(0, 2), 16), parseInt(h.slice(2, 4), 16), parseInt(h.slice(4, 6), 16)];
  }
  function shadeColor(hex, factor, alpha = 1) {
    const [r, g, b] = hexToRgb(hex);
    const f = Math.max(0.28, Math.min(1.25, factor));
    return `rgba(${Math.round(r * f)},${Math.round(g * f)},${Math.round(b * f)},${alpha})`;
  }

  // Draw queue (painter's algorithm by average Z)
  let drawList = [];
  let hitTargets = []; // Projected centers for click/hover selection

  function pushBox(id, cx, cy, cz, sx, sy, sz, color, stroke, opts = {}) {
    const ex = opts.ground ? 0 : (opts.layer || 0) * state.explode * 0.72;
    const hx = sx * 0.5, hy = sy * 0.5, hz = sz * 0.5;
    const localVerts = [
      { x: cx - hx, y: cy + ex - hy, z: cz - hz },
      { x: cx + hx, y: cy + ex - hy, z: cz - hz },
      { x: cx + hx, y: cy + ex + hy, z: cz - hz },
      { x: cx - hx, y: cy + ex + hy, z: cz - hz },
      { x: cx - hx, y: cy + ex - hy, z: cz + hz },
      { x: cx + hx, y: cy + ex - hy, z: cz + hz },
      { x: cx + hx, y: cy + ex + hy, z: cz + hz },
      { x: cx - hx, y: cy + ex + hy, z: cz + hz },
    ];
    const worldV = localVerts.map((v) => localToWorld(v, opts.ground));
    const projV = worldV.map(project);
    if (projV.some((p) => !p)) return;

    const faces = [
      [0, 3, 2, 1], // back
      [4, 5, 6, 7], // front
      [0, 1, 5, 4], // bottom
      [3, 7, 6, 2], // top
      [0, 4, 7, 3], // left
      [1, 2, 6, 5], // right
    ];

    const isSel = state.selectedId === id;
    const isHov = state.hoveredId === id;
    const isFault = Boolean(state.faults[id]);
    const alpha = isFault ? 0.42 : (opts.alpha ?? 1);

    for (const fi of faces) {
      const a = worldV[fi[0]], b = worldV[fi[1]], c = worldV[fi[2]];
      const n = normalize3(cross3(sub3(b, a), sub3(c, a)));
      const shade = 0.55 + Math.max(0, dot3(n, LIGHT)) * 0.62;
      const pts = fi.map((i) => projV[i]);
      const avgZ = (pts[0].z + pts[1].z + pts[2].z + pts[3].z) * 0.25;
      drawList.push({
        z: avgZ,
        draw: () => {
          ctx.beginPath();
          ctx.moveTo(pts[0].x, pts[0].y);
          for (let k = 1; k < 4; k++) ctx.lineTo(pts[k].x, pts[k].y);
          ctx.closePath();
          ctx.fillStyle = shadeColor(color, isHov ? shade + 0.16 : shade, alpha);
          ctx.fill();
          ctx.strokeStyle = isSel ? '#ffffff' : isFault ? '#ef4444' : (stroke || 'rgba(255,255,255,0.2)');
          ctx.lineWidth = isSel ? 1.8 : 0.9;
          ctx.stroke();
        },
      });
    }

    if (opts.registerHit !== false && id && HW_INFO[id]) {
      const centerW = localToWorld({ x: cx, y: cy + ex, z: cz }, opts.ground);
      const cp = project(centerW);
      if (cp) {
        hitTargets.push({
          id,
          x: cp.x,
          y: cp.y,
          r: Math.max(18, Math.max(sx, sz) * cp.s * 0.58),
          z: cp.z,
          label: opts.label || null,
          labelY: cy + ex + hy + 0.16,
          lx: cx, lz: cz, ground: Boolean(opts.ground),
        });
      }
    }
  }

  function pushCylinder(id, cx, cy, cz, r, h, segs, color, stroke, opts = {}) {
    const ex = opts.ground ? 0 : (opts.layer || 0) * state.explode * 0.72;
    const topW = [], botW = [];
    for (let i = 0; i < segs; i++) {
      const a = (i / segs) * Math.PI * 2;
      const x = cx + Math.cos(a) * r;
      const z = cz + Math.sin(a) * r;
      topW.push(localToWorld({ x, y: cy + ex + h * 0.5, z }, opts.ground));
      botW.push(localToWorld({ x, y: cy + ex - h * 0.5, z }, opts.ground));
    }
    const topP = topW.map(project), botP = botW.map(project);
    if (topP.some((p) => !p) || botP.some((p) => !p)) return;
    const isSel = state.selectedId === id;
    const isFault = Boolean(state.faults[id]);
    const alpha = isFault ? 0.42 : (opts.alpha ?? 1);

    for (let i = 0; i < segs; i++) {
      const j = (i + 1) % segs;
      const sideN = normalize3(sub3(topW[i], localToWorld({ x: cx, y: cy + ex + h * 0.5, z: cz }, opts.ground)));
      const shade = 0.52 + Math.max(0, dot3(sideN, LIGHT)) * 0.6;
      const avgZ = (topP[i].z + topP[j].z + botP[j].z + botP[i].z) * 0.25;
      drawList.push({
        z: avgZ,
        draw: () => {
          ctx.beginPath();
          ctx.moveTo(topP[i].x, topP[i].y);
          ctx.lineTo(topP[j].x, topP[j].y);
          ctx.lineTo(botP[j].x, botP[j].y);
          ctx.lineTo(botP[i].x, botP[i].y);
          ctx.closePath();
          ctx.fillStyle = shadeColor(color, shade, alpha);
          ctx.fill();
          ctx.strokeStyle = isSel ? '#fff' : (stroke || 'rgba(255,255,255,0.12)');
          ctx.lineWidth = isSel ? 1.4 : 0.6;
          ctx.stroke();
        },
      });
    }
    // Top cap
    const tAvgZ = topP.reduce((acc, p) => acc + p.z, 0) / segs;
    drawList.push({
      z: tAvgZ,
      draw: () => {
        ctx.beginPath();
        ctx.moveTo(topP[0].x, topP[0].y);
        for (let i = 1; i < segs; i++) ctx.lineTo(topP[i].x, topP[i].y);
        ctx.closePath();
        ctx.fillStyle = shadeColor(color, 1.05, alpha);
        ctx.fill();
        ctx.strokeStyle = isSel ? '#fff' : (stroke || 'rgba(255,255,255,0.22)');
        ctx.lineWidth = isSel ? 1.6 : 0.8;
        ctx.stroke();
      },
    });

    if (opts.registerHit !== false && id && HW_INFO[id]) {
      const cp = project(localToWorld({ x: cx, y: cy + ex, z: cz }, opts.ground));
      if (cp) {
        hitTargets.push({
          id, x: cp.x, y: cp.y, r: Math.max(18, r * cp.s * 1.15), z: cp.z,
          label: opts.label || null, labelY: cy + ex + h * 0.5 + 0.18, lx: cx, lz: cz, ground: Boolean(opts.ground),
        });
      }
    }
  }

  function pushLine3D(a, b, color, width = 1.5, dash = null, alpha = 1) {
    const pa = project(a), pb = project(b);
    if (!pa || !pb) return;
    drawList.push({
      z: (pa.z + pb.z) * 0.5,
      draw: () => {
        ctx.save();
        ctx.globalAlpha = alpha;
        ctx.strokeStyle = color;
        ctx.lineWidth = width;
        if (dash) ctx.setLineDash(dash);
        ctx.beginPath();
        ctx.moveTo(pa.x, pa.y);
        ctx.lineTo(pb.x, pb.y);
        ctx.stroke();
        ctx.restore();
      },
    });
  }

  function pushPoly3D(worldPts, fill, stroke, width = 1.2) {
    const proj = worldPts.map(project);
    if (proj.some((p) => !p)) return;
    const avgZ = proj.reduce((a, p) => a + p.z, 0) / proj.length;
    drawList.push({
      z: avgZ,
      draw: () => {
        ctx.beginPath();
        ctx.moveTo(proj[0].x, proj[0].y);
        for (let i = 1; i < proj.length; i++) ctx.lineTo(proj[i].x, proj[i].y);
        ctx.closePath();
        if (fill) { ctx.fillStyle = fill; ctx.fill(); }
        if (stroke) { ctx.strokeStyle = stroke; ctx.lineWidth = width; ctx.stroke(); }
      },
    });
  }

  function pushWireCurve(bus, color, ptsLocal, layerA, layerB, nowMs, groundEnd = false) {
    const match = state.busFilter === 'ALL' || state.busFilter === bus;
    const alpha = match ? 0.92 : 0.1;
    const worldPts = ptsLocal.map((p, idx) => {
      const t = idx / Math.max(1, ptsLocal.length - 1);
      const isG = groundEnd && idx === ptsLocal.length - 1;
      const ex = isG ? 0 : (layerA + (layerB - layerA) * t) * state.explode * 0.72;
      return localToWorld({ x: p.x, y: p.y + ex, z: p.z }, isG);
    });
    for (let i = 0; i < worldPts.length - 1; i++) {
      pushLine3D(worldPts[i], worldPts[i + 1], color, match ? 2.1 : 1.0, null, alpha);
    }
    // Animated signal pulse bead traveling along the harness
    if (match) {
      const speed = bus === 'CHG' ? (state.docked ? 1.4 : 0.25) : 0.95;
      const u = ((nowMs * 0.001 * speed) % 1);
      const segF = u * (worldPts.length - 1);
      const idx = Math.min(worldPts.length - 2, Math.floor(segF));
      const f = segF - idx;
      const bx = worldPts[idx].x + (worldPts[idx + 1].x - worldPts[idx].x) * f;
      const by = worldPts[idx].y + (worldPts[idx + 1].y - worldPts[idx].y) * f;
      const bz = worldPts[idx].z + (worldPts[idx + 1].z - worldPts[idx].z) * f;
      const bp = project({ x: bx, y: by, z: bz });
      if (bp) {
        drawList.push({
          z: bp.z - 0.05,
          draw: () => {
            ctx.fillStyle = color;
            ctx.globalAlpha = 0.4;
            ctx.beginPath();
            ctx.arc(bp.x, bp.y, 4.8, 0, Math.PI * 2);
            ctx.fill();
            ctx.globalAlpha = 1;
            ctx.fillStyle = '#ffffff';
            ctx.beginPath();
            ctx.arc(bp.x, bp.y, 2.3, 0, Math.PI * 2);
            ctx.fill();
          },
        });
      }
    }
  }

  function render3DScene(nowMs) {
    drawList = [];
    hitTargets = [];

    ctx.save();
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.scale(dpr, dpr);

    // Background radial studio gradient
    const bg = ctx.createRadialGradient(viewW * 0.5, viewH * 0.48, 30, viewW * 0.5, viewH * 0.5, Math.max(viewW, viewH) * 0.72);
    bg.addColorStop(0, '#0f1b2e');
    bg.addColorStop(1, '#050911');
    ctx.fillStyle = bg;
    ctx.fillRect(0, 0, viewW, viewH);

    // 1. Ground reference grid (y = -0.78)
    const gy = -0.78;
    for (let g = -4; g <= 4; g += 1) {
      pushLine3D({ x: g, y: gy, z: -4 }, { x: g, y: gy, z: 4 }, g === 0 ? 'rgba(56,189,248,0.22)' : 'rgba(56,102,152,0.14)', 1);
      pushLine3D({ x: -4, y: gy, z: g }, { x: 4, y: gy, z: g }, g === 0 ? 'rgba(56,189,248,0.22)' : 'rgba(56,102,152,0.14)', 1);
    }

    // 2. Ground Auto-Charging Dock Baseplate (stays fixed on ground!)
    pushBox('dock', 0, gy + 0.04, 0, 2.7, 0.08, 2.7, '#0f281f', '#22c55e', { ground: true, label: 'DOCK 12.6V' });
    pushBox('dock', -0.72, gy + 0.09, 0, 0.46, 0.04, 1.5, '#16a34a', '#86efac', { ground: true, registerHit: false });
    pushBox('dock',  0.72, gy + 0.09, 0, 0.46, 0.04, 1.5, '#64748b', '#cbd5e1', { ground: true, registerHit: false });

    // Soft drone shadow projected on the dock/ground
    const shScale = Math.max(0.55, 1.0 - state.visualAlt * 0.2);
    const shPts = [];
    for (let i = 0; i < 16; i++) {
      const a = (i / 16) * Math.PI * 2;
      shPts.push({ x: Math.cos(a) * 1.45 * shScale, y: gy + 0.095, z: Math.sin(a) * 1.45 * shScale });
    }
    pushPoly3D(shPts, `rgba(0,0,0,${Math.max(0.14, 0.42 - state.visualAlt * 0.14)})`, null, 0);

    // 3. Drone X-Frame Arms & Core Chassis (Layer 0)
    const armPts = [
      { x: 1.58, z: 1.46, id: 'm1', dir: -1, col: '#22d3ee', name: 'M1 FR' },
      { x: 1.58, z: -1.46, id: 'm2', dir: 1, col: '#38bdf8', name: 'M2 RR' },
      { x: -1.58, z: -1.46, id: 'm3', dir: -1, col: '#22d3ee', name: 'M3 RL' },
      { x: -1.58, z: 1.46, id: 'm4', dir: 1, col: '#38bdf8', name: 'M4 FL' },
    ];
    for (const a of armPts) {
      pushLine3D(localToWorld({ x: 0, y: 0, z: 0 }), localToWorld({ x: a.x, y: 0, z: a.z }), '#334155', 11);
      pushLine3D(localToWorld({ x: 0, y: 0.02, z: 0 }), localToWorld({ x: a.x, y: 0.02, z: a.z }), '#64748b', 2);
    }
    pushBox('esc', 0, 0.0, 0, 1.55, 0.1, 1.55, '#1e293b', '#475569', { registerHit: false });

    // 4. Motors, Cinewhoop Duct Guards & Spinning 3D Propellers
    armPts.forEach((m, i) => {
      pushCylinder(m.id, m.x, 0.16, m.z, 0.28, 0.26, 12, '#1e293b', '#94a3b8', { layer: 0.15, label: m.name });

      // Cinewhoop circular duct guard ring
      const segs = 20, ringR = 0.88, ringY = 0.18 + 0.15 * state.explode * 0.72;
      for (let k = 0; k < segs; k++) {
        const a1 = (k / segs) * Math.PI * 2;
        const a2 = ((k + 1) / segs) * Math.PI * 2;
        pushLine3D(
          localToWorld({ x: m.x + Math.cos(a1) * ringR, y: ringY, z: m.z + Math.sin(a1) * ringR }),
          localToWorld({ x: m.x + Math.cos(a2) * ringR, y: ringY, z: m.z + Math.sin(a2) * ringR }),
          state.selectedId === m.id ? '#ffffff' : 'rgba(56,189,248,0.45)',
          3.2
        );
      }

      // Spinning translucent rotor disc
      const rpm = Math.max(0, (state[m.id] - 1000) / 1000);
      const discPts = [];
      for (let k = 0; k < 14; k++) {
        const ang = (k / 14) * Math.PI * 2;
        discPts.push(localToWorld({ x: m.x + Math.cos(ang) * 0.8, y: ringY + 0.08, z: m.z + Math.sin(ang) * 0.8 }));
      }
      pushPoly3D(discPts, rpm > 0.05 ? `rgba(56,189,248,${0.08 + rpm * 0.18})` : 'rgba(148,163,184,0.06)', 'rgba(125,211,252,0.35)', 0.8);

      // 2 spinning propeller blades
      const ba = state.rotorAngle[i] * Math.PI / 180;
      const dx = Math.cos(ba) * 0.78, dz = Math.sin(ba) * 0.78;
      pushLine3D(localToWorld({ x: m.x - dx, y: ringY + 0.09, z: m.z - dz }), localToWorld({ x: m.x + dx, y: ringY + 0.09, z: m.z + dz }), '#e0f2fe', 4.5);
      const dx2 = -dz, dz2 = dx;
      pushLine3D(localToWorld({ x: m.x - dx2, y: ringY + 0.09, z: m.z - dz2 }), localToWorld({ x: m.x + dx2, y: ringY + 0.09, z: m.z + dz2 }), 'rgba(186,230,253,0.65)', 3.2);
    });

    // 5. Lower / Underbelly Stack (Negative layers separate DOWN in Exploded View!)
    pushBox('battery', 0, -0.28, -0.05, 1.05, 0.34, 1.48, '#166534', '#4ade80', { layer: -0.95, label: '3S LiPo+BMS' });
    pushBox('flow', -0.34, -0.50, 0.45, 0.42, 0.08, 0.42, '#831843', '#f472b6', { layer: -1.45, label: 'PMW3901' });
    pushBox('tof',   0.34, -0.50, 0.45, 0.36, 0.08, 0.36, '#4c1d95', '#a78bfa', { layer: -1.45, label: 'VL53L1X' });
    // Landing skids + pogo pins
    pushBox('dock', -0.72, -0.56, 0, 0.14, 0.36, 1.38, '#1e293b', '#94a3b8', { layer: -1.35, registerHit: false });
    pushBox('dock',  0.72, -0.56, 0, 0.14, 0.36, 1.38, '#1e293b', '#94a3b8', { layer: -1.35, registerHit: false });
    pushCylinder('dock', -0.72, -0.74, 0, 0.09, 0.1, 8, '#eab308', '#fef08a', { layer: -1.35, registerHit: false });
    pushCylinder('dock',  0.72, -0.74, 0, 0.09, 0.1, 8, '#eab308', '#fef08a', { layer: -1.35, registerHit: false });

    // Downward ToF range laser line to floor
    if (!state.faults.tof) {
      pushLine3D(
        localToWorld({ x: 0.34, y: -0.54 - 1.45 * state.explode * 0.72, z: 0.45 }),
        { x: 0.34, y: gy + 0.09, z: 0.45 },
        'rgba(167,139,250,0.65)', 1.4, [4, 4]
      );
    }

    // 6. Mid Deck (Layer ~0.2)
    pushBox('esc', 0, 0.09, 0, 1.02, 0.12, 1.02, '#92400e', '#fbbf24', { layer: 0.1, label: '4-in-1 ESC' });
    pushBox('bec', -0.68, 0.14, 0.08, 0.48, 0.14, 0.72, '#9a3412', '#fb923c', { layer: 0.45, label: '5V BEC' });

    // 7. Top Deck Electronics (Positive layers float UP in Exploded View!)
    pushBox('fc', 0, 0.28, 0.04, 0.96, 0.1, 1.24, '#0c4a6e', '#22d3ee', { layer: 0.85, label: 'ESP32-S3 FC' });
    pushBox('fc', 0, 0.35, -0.05, 0.48, 0.07, 0.48, '#cbd5e1', '#f8fafc', { layer: 0.85, registerHit: false }); // RF shield
    pushBox('imu', 0.62, 0.34, 0.14, 0.42, 0.09, 0.42, '#5b21b6', '#c4b5fd', { layer: 1.05, label: 'MPU6050' });
    pushBox('cam', 0, 0.24, 1.18, 0.64, 0.42, 0.26, '#075985', '#38bdf8', { layer: 0.75, label: 'ESP32-CAM' });
    pushCylinder('cam', 0, 0.24, 1.38, 0.16, 0.16, 10, '#0f172a', '#7dd3fc', { layer: 0.75, registerHit: false });
    pushCylinder('buzzer', 0.64, 0.36, -0.46, 0.2, 0.22, 12, '#881337', '#fb7185', { layer: 1.05, label: 'BUZZER' });

    // 360° RPLIDAR Turret (topmost layer)
    pushCylinder('lidar', 0, 0.64, -0.34, 0.56, 0.28, 16, '#164e63', '#22d3ee', { layer: 1.7, label: 'RPLIDAR' });
    pushCylinder('lidar', 0, 0.82, -0.34, 0.34, 0.14, 14, '#083344', '#67e8f9', { layer: 1.7, registerHit: false });

    // 8. Live 3D LiDAR 360° Scan Fan
    if (!state.faults.lidar) {
      const ly = 0.82 + 1.7 * state.explode * 0.72;
      const scanR = Math.min(2.6, Math.max(0.85, state.lidarMinM * 0.92));
      const lc = localToWorld({ x: 0, y: ly, z: -0.34 });
      const rayCol = state.lidarMinM < MIN_CLEARANCE_M ? '#ef4444' : '#22d3ee';
      for (let i = 0; i < 16; i++) {
        const a = ((state.lidarAngle + i * 22.5) * Math.PI) / 180;
        const end = localToWorld({ x: Math.cos(a) * scanR, y: ly, z: -0.34 + Math.sin(a) * scanR });
        pushLine3D(lc, end, rayCol, i === 0 ? 2.2 : 0.9, null, i === 0 ? 0.95 : 0.26);
      }
    }

    // 9. Forward 3D Camera FOV Pyramid Cone
    if (!state.faults.cam) {
      const cyOff = 0.24 + 0.75 * state.explode * 0.72;
      const apex = localToWorld({ x: 0, y: cyOff, z: 1.44 });
      const fz = 3.25;
      const c1 = localToWorld({ x: -1.15, y: cyOff + 0.52, z: fz });
      const c2 = localToWorld({ x:  1.15, y: cyOff + 0.52, z: fz });
      const c3 = localToWorld({ x:  1.15, y: cyOff - 0.52, z: fz });
      const c4 = localToWorld({ x: -1.15, y: cyOff - 0.52, z: fz });
      const fCol = state.motionAlert ? 'rgba(239,68,68,0.22)' : 'rgba(56,189,248,0.11)';
      const sCol = state.motionAlert ? 'rgba(248,113,113,0.75)' : 'rgba(56,189,248,0.42)';
      pushPoly3D([apex, c1, c2], fCol, sCol, 1);
      pushPoly3D([apex, c2, c3], fCol, sCol, 1);
      pushPoly3D([apex, c3, c4], fCol, sCol, 1);
      pushPoly3D([apex, c4, c1], fCol, sCol, 1);
    }

    // 10. 3D Color-Coded Wiring Harnesses
    pushWireCurve('PWR', '#f97316', [{ x: 0, y: -0.22, z: -0.05 }, { x: 0, y: 0.06, z: 0 }], -0.95, 0.1, nowMs);
    pushWireCurve('PWR', '#f97316', [{ x: -0.45, y: -0.22, z: 0.08 }, { x: -0.68, y: 0.12, z: 0.08 }], -0.95, 0.45, nowMs);
    pushWireCurve('PWR', '#fb923c', [{ x: -0.68, y: 0.16, z: 0.08 }, { x: -0.35, y: 0.28, z: 0.08 }], 0.45, 0.85, nowMs);
    pushWireCurve('CHG', '#22c55e', [{ x: 0, y: -0.28, z: 0 }, { x: -0.72, y: -0.72, z: 0 }, { x: -0.72, y: gy + 0.09, z: 0 }], -0.95, -1.35, nowMs, true);
    pushWireCurve('ADC', '#eab308', [{ x: -0.68, y: 0.16, z: 0.3 }, { x: -0.22, y: 0.28, z: 0.35 }], 0.45, 0.85, nowMs);
    pushWireCurve('I2C', '#a78bfa', [{ x: 0.28, y: 0.28, z: 0.14 }, { x: 0.62, y: 0.34, z: 0.14 }], 0.85, 1.05, nowMs);
    pushWireCurve('I2C', '#a78bfa', [{ x: 0.34, y: 0.26, z: 0.45 }, { x: 0.34, y: -0.48, z: 0.45 }], 0.85, -1.45, nowMs);
    pushWireCurve('SPI', '#f472b6', [{ x: -0.34, y: 0.26, z: 0.45 }, { x: -0.34, y: -0.48, z: 0.45 }], 0.85, -1.45, nowMs);
    pushWireCurve('UART1', '#22d3ee', [{ x: 0, y: 0.32, z: -0.34 }, { x: 0, y: 0.64, z: -0.34 }], 0.85, 1.7, nowMs);
    pushWireCurve('UART2', '#38bdf8', [{ x: 0, y: 0.28, z: 0.56 }, { x: 0, y: 0.24, z: 1.08 }], 0.85, 0.75, nowMs);
    pushWireCurve('GPIO', '#fb7185', [{ x: 0.34, y: 0.28, z: -0.32 }, { x: 0.64, y: 0.36, z: -0.46 }], 0.85, 1.05, nowMs);
    for (const m of armPts) {
      pushWireCurve('PWM', '#f59e0b', [{ x: 0, y: 0.1, z: 0 }, { x: m.x, y: 0.12, z: m.z }], 0.1, 0.15, nowMs);
    }

    // 11. Active Buzzer Alarm Wave Rings
    if (state.motionAlert && !state.faults.buzzer) {
      const wave = ((nowMs * 0.004) % 1);
      const bz = localToWorld({ x: 0.64, y: 0.42 + 1.05 * state.explode * 0.72, z: -0.46 });
      const bp = project(bz);
      if (bp) {
        drawList.push({
          z: bp.z - 0.1,
          draw: () => {
            ctx.strokeStyle = `rgba(248,113,113,${1 - wave})`;
            ctx.lineWidth = 2.4;
            ctx.beginPath();
            ctx.arc(bp.x, bp.y, 10 + wave * 34, 0, Math.PI * 2);
            ctx.stroke();
          },
        });
      }
    }

    // 12. Charging glowing arc when docked
    if (state.docked && state.fsm === 'CHARGING') {
      const pulse = 0.5 + 0.5 * Math.sin(nowMs * 0.009);
      pushLine3D({ x: -0.72, y: gy + 0.1, z: 0 }, localToWorld({ x: -0.72, y: -0.58, z: 0 }), `rgba(74,222,128,${0.4 + pulse * 0.6})`, 5);
      pushLine3D({ x: 0.72, y: gy + 0.1, z: 0 }, localToWorld({ x: 0.72, y: -0.58, z: 0 }), `rgba(74,222,128,${0.4 + pulse * 0.6})`, 5);
    }

    // Painter's sort back-to-front
    drawList.sort((a, b) => b.z - a.z);
    for (let i = 0; i < drawList.length; i++) drawList[i].draw();

    // Crisp 3D screen-space labels (nudged slightly outward when exploded)
    if (state.showLabels) {
      ctx.font = '700 9px ui-monospace, Consolas, monospace';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      for (const ht of hitTargets) {
        if (!ht.label) continue;
        const spread = 1 + state.explode * 0.25;
        const lp = project(localToWorld({ x: ht.lx * spread, y: ht.labelY, z: ht.lz * spread }, ht.ground));
        if (!lp) continue;
        const w = ctx.measureText(ht.label).width + 8;
        const isSel = state.selectedId === ht.id;
        ctx.fillStyle = isSel ? 'rgba(34,211,238,0.92)' : 'rgba(7,13,24,0.78)';
        ctx.strokeStyle = isSel ? '#fff' : state.faults[ht.id] ? '#ef4444' : 'rgba(56,102,152,0.7)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        if (ctx.roundRect) ctx.roundRect(lp.x - w / 2, lp.y - 7, w, 14, 4);
        else ctx.rect(lp.x - w / 2, lp.y - 7, w, 14);
        ctx.fill(); ctx.stroke();
        ctx.fillStyle = isSel ? '#041f29' : '#e2e8f0';
        ctx.fillText(ht.label, lp.x, lp.y + 0.5);
      }
    }

    ctx.restore();
  }

  // =========================================================================
  // 5. ORBIT, ZOOM & 3D COMPONENT PICKING
  // =========================================================================
  let dragging = false, movedDist = 0, lastPx = 0, lastPy = 0;

  function pickAt(sx, sy) {
    let best = null, bestScore = Infinity;
    for (const ht of hitTargets) {
      const d = Math.hypot(sx - ht.x, sy - ht.y);
      if (d <= ht.r) {
        const score = ht.z + d * 0.02;
        if (score < bestScore) { bestScore = score; best = ht; }
      }
    }
    return best;
  }

  canvas.addEventListener('pointerdown', (e) => {
    unlockAudio();
    dragging = true;
    movedDist = 0;
    lastPx = e.clientX; lastPy = e.clientY;
    canvas.setPointerCapture(e.pointerId);
    canvas.classList.add('is-dragging');
  });

  canvas.addEventListener('pointermove', (e) => {
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left, sy = e.clientY - rect.top;
    if (dragging) {
      const dx = e.clientX - lastPx, dy = e.clientY - lastPy;
      lastPx = e.clientX; lastPy = e.clientY;
      movedDist += Math.hypot(dx, dy);
      cam.targetYaw += dx * 0.0085;
      cam.targetPitch = Math.max(-1.18, Math.min(1.42, cam.targetPitch + dy * 0.0075));
      state.autoOrbit = false;
      $('chkAutoSpin').checked = false;
      document.querySelectorAll('.vp-btn').forEach((b) => b.classList.remove('active'));
      return;
    }
    const hit = pickAt(sx, sy);
    state.hoveredId = hit ? hit.id : null;
    canvas.classList.toggle('is-hover', Boolean(hit));
    const tip = $('hoverTip');
    if (hit) {
      tip.hidden = false;
      tip.textContent = HW_INFO[hit.id].title;
      tip.style.left = `${Math.min(viewW - 180, sx + 14)}px`;
      tip.style.top = `${Math.max(8, sy - 22)}px`;
    } else {
      tip.hidden = true;
    }
  });

  canvas.addEventListener('pointerup', (e) => {
    if (!dragging) return;
    dragging = false;
    canvas.classList.remove('is-dragging');
    try { canvas.releasePointerCapture(e.pointerId); } catch (_) {}
    if (movedDist < 6) {
      const rect = canvas.getBoundingClientRect();
      const hit = pickAt(e.clientX - rect.left, e.clientY - rect.top);
      if (hit) selectComponent(hit.id);
    }
  });

  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    cam.targetDist = Math.max(3.6, Math.min(12.5, cam.targetDist + e.deltaY * 0.0045));
  }, { passive: false });

  // View preset buttons
  const PRESETS = {
    iso:    { yaw: 0.68, pitch: 0.48, dist: 6.9 },
    top:    { yaw: 0.0,  pitch: 1.40, dist: 6.7 },
    front:  { yaw: Math.PI, pitch: 0.14, dist: 6.3 },
    side:   { yaw: Math.PI * 0.5, pitch: 0.14, dist: 6.3 },
    bottom: { yaw: 0.62, pitch: -0.78, dist: 6.4 },
  };
  document.querySelectorAll('.vp-btn').forEach((b) => {
    b.addEventListener('click', () => {
      const p = PRESETS[b.dataset.view];
      if (!p) return;
      cam.targetYaw = p.yaw; cam.targetPitch = p.pitch; cam.targetDist = p.dist;
      state.autoOrbit = false; $('chkAutoSpin').checked = false;
      document.querySelectorAll('.vp-btn').forEach((x) => x.classList.toggle('active', x === b));
    });
  });

  $('sldExplode').addEventListener('input', (e) => {
    state.explode = Number(e.target.value) / 100;
    $('valExplode').textContent = `${e.target.value}%`;
  });

  // =========================================================================
  // 6. INSPECTOR, BUSES, IOT COMMANDS & SCENARIOS
  // =========================================================================
  function selectComponent(id) {
    state.selectedId = id;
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
    $('inspStatus').textContent = faulted ? 'FAULTED' : 'ONLINE';
    $('inspStatus').className = `status-tag ${faulted ? 'fault' : 'ok'}`;
    const btn = $('btnToggleFault');
    btn.disabled = !info.faultable;
    btn.classList.toggle('is-faulted', faulted);
    btn.textContent = !info.faultable ? 'Core / Passive Component' : faulted ? 'Reconnect / Clear Fault' : 'Disconnect / Fault Component';

    let live = 'OK';
    if (faulted) live = 'NO SIGNAL';
    else if (state.selectedId === 'fc') live = `250 Hz • ${state.fsm}`;
    else if (state.selectedId === 'imu') live = `R ${state.roll.toFixed(1)}° P ${state.pitch.toFixed(1)}°`;
    else if (state.selectedId === 'tof') live = `${state.altM.toFixed(2)} m`;
    else if (state.selectedId === 'flow') live = `${state.flowVx.toFixed(2)}, ${state.flowVy.toFixed(2)}`;
    else if (state.selectedId === 'lidar') live = `MIN ${state.lidarMinM.toFixed(2)} m`;
    else if (state.selectedId === 'cam') live = state.motionAlert ? `ALERT: ${state.alertZone}` : 'Monitoring';
    else if (state.selectedId === 'esc') live = `${state.currentA.toFixed(1)} A`;
    else if (state.selectedId === 'battery') live = `${state.batV.toFixed(1)}V (${Math.round(state.batPct)}%)`;
    else if (state.selectedId === 'bec') live = `5.0V | ${(state.batV / VDIV_RATIO).toFixed(2)}V`;
    else if (state.selectedId === 'buzzer') live = state.motionAlert ? 'BEEPING!' : 'IDLE';
    else if (state.selectedId === 'dock') live = state.docked ? 'CHARGING 12.6V' : 'STANDBY';
    else if (['m1', 'm2', 'm3', 'm4'].includes(state.selectedId)) live = `${state[state.selectedId]} µs`;
    $('inspLive').textContent = live;
  }

  function setFault(id, on) {
    if (!HW_INFO[id]?.faultable) return;
    state.faults[id] = on;
    logTerm(`[FAULT] ${HW_INFO[id].title}: ${on ? 'DISCONNECTED' : 'RECONNECTED'}`, on ? 'err' : 'ok');
    if ((id === 'imu' || id === 'esc') && on && state.armed) disarm(`${id.toUpperCase()} fault lockout`);
    refreshInspector();
  }

  $('btnToggleFault').addEventListener('click', () => {
    if (HW_INFO[state.selectedId]?.faultable) setFault(state.selectedId, !state.faults[state.selectedId]);
  });

  document.querySelectorAll('.bus-btn').forEach((b) => {
    b.addEventListener('click', () => {
      state.busFilter = b.dataset.bus;
      document.querySelectorAll('.bus-btn').forEach((x) => x.classList.toggle('active', x === b));
    });
  });

  function arm(modeAfter = 'PATROL') {
    unlockAudio();
    if (state.faults.imu) { logTerm('GET /arm?v=1 -> BLOCKED (MPU6050 offline)', 'err'); return; }
    if (state.faults.esc) { logTerm('GET /arm?v=1 -> BLOCKED (ESC fault)', 'err'); return; }
    state.docked = false; state.armed = true; state.fsm = modeAfter;
    logTerm(`GET /arm?v=1 -> ARMED (${state.fsm})`, 'ok');
  }
  function disarm(reason = 'operator') {
    state.armed = false; state.fsm = 'DISARMED';
    state.m1 = state.m2 = state.m3 = state.m4 = ESC_MIN_US;
    logTerm(`GET /arm?v=0 -> DISARMED (${reason})`, 'warn');
  }
  function setMode(m) {
    unlockAudio();
    $('btnAuto').classList.toggle('active', m === 'auto');
    $('btnManual').classList.toggle('active', m === 'manual');
    if (state.armed) state.fsm = m === 'auto' ? 'PATROL' : 'MANUAL';
    logTerm(`GET /mode?m=${m} -> ${state.fsm}`, 'ok');
  }
  function triggerRth() {
    unlockAudio();
    if (!state.armed && state.fsm !== 'CHARGING') { logTerm('GET /rth -> IGNORED (disarmed)', 'warn'); return; }
    if (state.fsm !== 'CHARGING') { state.fsm = 'RETURNING'; logTerm('GET /rth -> RETURNING TO DOCK', 'warn'); }
  }
  function triggerMotion(zone = 'ATRIUM') {
    unlockAudio();
    if (state.faults.cam) { logTerm('CAM UART2 offline — alert dropped!', 'err'); return; }
    state.motionAlert = true; state.alertZone = zone.toUpperCase(); state.alertUntil = performance.now() + 4200;
    logTerm(`UART2 RX: "MOTION:${state.alertZone}\\n" -> BUZZER + ALERT!`, 'err');
  }
  function resetAll() {
    Object.keys(state.faults).forEach((k) => state.faults[k] = false);
    state.fsm = 'DISARMED'; state.armed = false; state.docked = false;
    state.lowBatLatched = false; state.motionAlert = false; state.alertZone = 'NONE';
    state.roll = 0; state.pitch = 0; state.altM = 0; state.batPct = 82.2; state.simWallDist = 2.8;
    state.cmdRoll = 0; state.cmdPitch = 0; state.cmdYaw = 0; state.cmdThr = 0.45;
    $('sldRoll').value = 0; $('sldPitch').value = 0; $('sldYaw').value = 0; $('sldThr').value = 0.45;
    state.explode = 0; $('sldExplode').value = 0; $('valExplode').textContent = '0%';
    syncSliderLabels(); logTerm('[SYSTEM] 3D Hardware Lab reset.', 'ok');
  }

  $('btnArm').addEventListener('click', () => arm($('btnManual').classList.contains('active') ? 'MANUAL' : 'PATROL'));
  $('btnDisarm').addEventListener('click', () => disarm('button'));
  $('btnAuto').addEventListener('click', () => setMode('auto'));
  $('btnManual').addEventListener('click', () => setMode('manual'));
  $('btnRth').addEventListener('click', triggerRth);
  $('btnResetLab').addEventListener('click', resetAll);
  $('chkLabels').addEventListener('change', (e) => { state.showLabels = e.target.checked; });
  $('chkAutoSpin').addEventListener('change', (e) => { state.autoOrbit = e.target.checked; });
  $('chkAudio').addEventListener('change', (e) => { state.buzzerAudio = e.target.checked; if (e.target.checked) unlockAudio(); });
  $('btnClearTerm').addEventListener('click', () => { termLog.innerHTML = ''; logTerm('Console cleared.'); });
  $('btnCopyJson').addEventListener('click', () => {
    if (navigator.clipboard) navigator.clipboard.writeText($('jsonStatus').textContent).catch(() => {});
    logTerm('Copied GET /status JSON.', 'ok');
  });
  $('btnExportCsv').addEventListener('click', () => {
    const blob = new Blob([csvRows.join('\n')], { type: 'text/csv' });
    const a = document.createElement('a');
    a.href = URL.createObjectURL(blob); a.download = `sentinel_3d_telemetry_${Date.now()}.csv`; a.click();
    logTerm(`[EXPORT] Downloaded ${csvRows.length - 1} rows.`, 'ok');
  });

  function syncSliderLabels() {
    $('valRoll').textContent = `${state.cmdRoll}°`;
    $('valPitch').textContent = `${state.cmdPitch}°`;
    $('valYaw').textContent = `${state.cmdYaw}°/s`;
    $('valThr').textContent = state.cmdThr.toFixed(2);
  }
  ['sldRoll', 'sldPitch', 'sldYaw', 'sldThr'].forEach((id) => {
    $(id).addEventListener('input', () => {
      state.cmdRoll = Number($('sldRoll').value); state.cmdPitch = Number($('sldPitch').value);
      state.cmdYaw = Number($('sldYaw').value); state.cmdThr = Number($('sldThr').value);
      syncSliderLabels();
    });
  });

  document.querySelectorAll('.scen-btn').forEach((btn) => {
    btn.addEventListener('click', () => {
      unlockAudio();
      const s = btn.dataset.scen;
      if (s === 'hover') { setFault('imu', false); arm('PATROL'); state.simWallDist = 2.8; }
      else if (s === 'intruder') triggerMotion('ATRIUM');
      else if (s === 'obstacle') { if (!state.armed) arm('PATROL'); state.simWallDist = 0.62; logTerm('[TEST] Wall 0.62m -> LiDAR brake pitch!', 'warn'); }
      else if (s === 'lowbat') { if (!state.armed) arm('PATROL'); state.batPct = 18; state.lowBatLatched = false; logTerm('[TEST] Battery 18% -> <20% auto-RTH!', 'warn'); }
      else if (s === 'dockcharge') { state.armed = false; state.docked = true; state.fsm = 'CHARGING'; state.altM = 0; state.batPct = Math.min(state.batPct, 35); logTerm('[TEST] Docked on 12.6V plates -> CHARGING!', 'ok'); }
      else if (s === 'imufault') { selectComponent('imu'); setFault('imu', true); }
      else if (s === 'tiltcut') { if (!state.armed) arm('MANUAL'); state.roll = 61; logTerm('[TEST] Injected 61° flip cutoff!', 'err'); }
    });
  });

  $('termForm').addEventListener('submit', (e) => {
    e.preventDefault();
    const raw = $('termInput').value.trim();
    $('termInput').value = '';
    if (!raw) return;
    logTerm(`> ${raw}`, 'cmd');
    const [cmd, a1, a2] = raw.split(/\s+/);
    const c = cmd.toLowerCase();
    if (c === 'help') logTerm('status, arm, disarm, mode auto|manual, rth, motion [ZONE], bat <0-100>, wall <m>, tilt <r> <p>, thr <0-1>, explode <0-100>, fault <part> on|off, reset');
    else if (c === 'status') logTerm($('jsonStatus').textContent.replace(/\s+/g, ' '), 'ok');
    else if (c === 'arm') arm(a1 === 'manual' ? 'MANUAL' : 'PATROL');
    else if (c === 'disarm') disarm('command');
    else if (c === 'mode' && (a1 === 'auto' || a1 === 'manual')) setMode(a1);
    else if (c === 'rth') triggerRth();
    else if (c === 'motion') triggerMotion(a1 || 'CONCOURSE');
    else if (c === 'bat') { state.batPct = Math.max(0, Math.min(100, Number(a1) || 0)); state.lowBatLatched = false; logTerm(`Battery -> ${state.batPct.toFixed(1)}%`, 'warn'); }
    else if (c === 'wall') { state.simWallDist = Math.max(0.2, Math.min(8, Number(a1) || 2.8)); logTerm(`Wall -> ${state.simWallDist.toFixed(2)}m`, 'ok'); }
    else if (c === 'explode') { const p = Math.max(0, Math.min(100, Number(a1) || 0)); state.explode = p / 100; $('sldExplode').value = p; $('valExplode').textContent = `${p}%`; logTerm(`Exploded view -> ${p}%`, 'ok'); }
    else if (c === 'tilt') { state.cmdRoll = Math.max(-18, Math.min(18, Number(a1) || 0)); state.cmdPitch = Math.max(-18, Math.min(18, Number(a2) || 0)); $('sldRoll').value = state.cmdRoll; $('sldPitch').value = state.cmdPitch; syncSliderLabels(); }
    else if (c === 'thr') { state.cmdThr = Math.max(0, Math.min(1, Number(a1) || 0)); $('sldThr').value = state.cmdThr; syncSliderLabels(); }
    else if (c === 'fault' && a1 in state.faults && (a2 === 'on' || a2 === 'off')) setFault(a1, a2 === 'on');
    else if (c === 'reset') resetAll();
    else logTerm(`Unknown "${c}". Type "help".`, 'err');
  });

  window.addEventListener('keydown', (e) => {
    if (document.activeElement === $('termInput') || !state.armed || state.fsm !== 'MANUAL') return;
    if (e.code === 'KeyW' || e.code === 'ArrowUp') state.cmdPitch = 10;
    if (e.code === 'KeyS' || e.code === 'ArrowDown') state.cmdPitch = -10;
    if (e.code === 'KeyA' || e.code === 'ArrowLeft') state.cmdRoll = -10;
    if (e.code === 'KeyD' || e.code === 'ArrowRight') state.cmdRoll = 10;
    $('sldRoll').value = state.cmdRoll; $('sldPitch').value = state.cmdPitch; syncSliderLabels();
  });
  window.addEventListener('keyup', (e) => {
    if (document.activeElement === $('termInput')) return;
    if (['KeyW', 'KeyS', 'ArrowUp', 'ArrowDown'].includes(e.code)) { state.cmdPitch = 0; $('sldPitch').value = 0; syncSliderLabels(); }
    if (['KeyA', 'KeyD', 'ArrowLeft', 'ArrowRight'].includes(e.code)) { state.cmdRoll = 0; $('sldRoll').value = 0; syncSliderLabels(); }
  });

  // =========================================================================
  // 7. MAIN SIMULATION & RENDER LOOP
  // =========================================================================
  let lastT = performance.now(), lastSlowT = 0, lastScopeT = 0, fpsCount = 0, fpsT = 0, fps = 60;

  function stepPhysics(dt, nowMs) {
    simTime += dt;
    if (state.autoOrbit) cam.targetYaw += dt * 0.35;
    cam.yaw += (cam.targetYaw - cam.yaw) * Math.min(1, dt * 8);
    cam.pitch += (cam.targetPitch - cam.pitch) * Math.min(1, dt * 8);
    cam.dist += (cam.targetDist - cam.dist) * Math.min(1, dt * 8);

    if (state.motionAlert && nowMs > state.alertUntil) state.motionAlert = false;
    state.lidarAngle = (state.lidarAngle + dt * 260) % 360;
    state.lidarMinM = state.faults.lidar ? 0 : Math.max(0.2, state.simWallDist + Math.sin(simTime * 2.2) * 0.08);

    if (state.fsm === 'CHARGING') {
      state.armed = false; state.docked = true; state.altM = 0;
      state.batPct = Math.min(100, state.batPct + dt * 10.5);
      state.currentA = -1.6;
      if (state.batPct >= 100) { state.lowBatLatched = false; state.docked = false; arm('TAKEOFF'); logTerm('[FSM] 100% charged -> TAKEOFF!', 'ok'); }
    } else if (state.armed) {
      state.batPct = Math.max(0, state.batPct - dt * (0.55 + state.currentA * 0.07));
      if (state.batPct < BAT_LOW_PCT && !state.lowBatLatched && state.fsm !== 'RETURNING' && state.fsm !== 'LANDING') {
        state.lowBatLatched = true; state.fsm = 'RETURNING'; logTerm('[FSM] Battery < 20%! Auto-RTH initiated.', 'warn');
      }
    } else { state.currentA = 0.35; }
    state.batV = BAT_EMPTY_V + (BAT_FULL_V - BAT_EMPTY_V) * (state.batPct / 100);

    if (state.armed && (Math.abs(state.roll) > 55 || Math.abs(state.pitch) > 55)) disarm('SAFETY: >55° flip cutoff');

    if (state.armed && !state.faults.imu && !state.faults.esc) {
      let tR = 0, tP = 0, tY = 0, baseThr = 1380;
      if (state.fsm === 'MANUAL') {
        tR = state.cmdRoll; tP = state.cmdPitch; tY = state.cmdYaw;
        baseThr = ESC_IDLE_US + state.cmdThr * 720;
      } else {
        if (!state.faults.lidar && state.lidarMinM < MIN_CLEARANCE_M) tP = -6;
        else if (state.fsm === 'PATROL') { tP = Math.sin(simTime * 0.7) * 4; tR = Math.cos(simTime * 0.5) * 3; }
        baseThr += ((state.fsm === 'LANDING' ? 0 : TARGET_HOVER_ALT_M) - state.altM) * 180;
      }
      if (state.fsm === 'RETURNING') {
        state.simWallDist = Math.min(2.8, state.simWallDist + dt * 0.6);
        if (Math.sin(simTime * 0.4) > 0.85 || (state.altM > 0.65 && (nowMs % 3500) < 60)) {
          state.fsm = 'LANDING'; logTerm('[FSM] Dock beacon acquired -> LANDING.', 'ok');
        }
      }
      if (state.fsm === 'LANDING') {
        state.altM = Math.max(0, state.altM - dt * 0.35);
        if (state.altM <= 0.05) { state.altM = 0; state.armed = false; state.docked = true; state.fsm = 'CHARGING'; logTerm('[FSM] Landed on dock -> CHARGING...', 'ok'); }
      } else if (state.fsm === 'TAKEOFF') {
        state.altM = Math.min(TARGET_HOVER_ALT_M, state.altM + dt * 0.45);
        if (state.altM >= TARGET_HOVER_ALT_M - 0.04) { state.fsm = 'PATROL'; logTerm('[FSM] Hover reached -> PATROL.', 'ok'); }
      } else if (!state.faults.tof) {
        const tgt = state.fsm === 'MANUAL' ? Math.max(0, (state.cmdThr - 0.25) * 2.2) : TARGET_HOVER_ALT_M;
        state.altM += (tgt - state.altM) * Math.min(1, dt * 2.4);
      }

      state.roll += (tR - state.roll) * Math.min(1, dt * 4.5);
      state.pitch += (tP - state.pitch) * Math.min(1, dt * 4.5);
      state.flowVx = state.faults.flow ? 0 : state.pitch * 0.09;
      state.flowVy = state.faults.flow ? 0 : state.roll * 0.09;

      const rOut = (tR - state.roll) * 2.4 + tR * 2.1;
      const pOut = (tP - state.pitch) * 2.4 + tP * 2.1;
      const yOut = tY * 1.4;
      baseThr = Math.max(ESC_IDLE_US, Math.min(1800, baseThr));
      state.m1 = Math.round(Math.max(ESC_MIN_US, Math.min(ESC_MAX_US, baseThr - rOut + pOut + yOut)));
      state.m2 = Math.round(Math.max(ESC_MIN_US, Math.min(ESC_MAX_US, baseThr - rOut - pOut - yOut)));
      state.m3 = Math.round(Math.max(ESC_MIN_US, Math.min(ESC_MAX_US, baseThr + rOut - pOut + yOut)));
      state.m4 = Math.round(Math.max(ESC_MIN_US, Math.min(ESC_MAX_US, baseThr + rOut + pOut - yOut)));
      state.currentA = 2.2 + ((state.m1 + state.m2 + state.m3 + state.m4) / 4 - 1000) * 0.011;
    } else {
      state.m1 = state.m2 = state.m3 = state.m4 = ESC_MIN_US;
      state.altM = Math.max(0, state.altM - dt * 0.9);
      state.roll *= 0.92; state.pitch *= 0.92;
      state.flowVx = 0; state.flowVy = 0;
    }

    // Visual lift above dock in 3D scene
    state.visualAlt += (state.altM * 1.15 - state.visualAlt) * Math.min(1, dt * 6);

    const ms = [state.m1, state.m2, state.m3, state.m4], dirs = [-1, 1, -1, 1];
    for (let i = 0; i < 4; i++) {
      state.rotorAngle[i] = (state.rotorAngle[i] + dirs[i] * ((ms[i] - 1000) / 1000) * dt * 1500) % 360;
    }
    updateAudio(nowMs);
  }

  function syncUi(nowMs) {
    if (nowMs - lastSlowT < 90) return;
    lastSlowT = nowMs;

    const fsmEl = $('fsmBadge');
    fsmEl.textContent = state.motionAlert ? 'ALERT' : state.fsm;
    fsmEl.className = `chip chip-state ${state.motionAlert ? 's-alert' : state.fsm === 'CHARGING' ? 's-charging' : state.fsm === 'RETURNING' ? 's-rth' : ''}`;
    $('headerOrb').className = `status-orb ${state.motionAlert ? 'is-alert' : state.fsm === 'CHARGING' ? 'is-charging' : ''}`;
    $('headerBatChip').textContent = `3S: ${state.batV.toFixed(1)}V (${Math.round(state.batPct)}%)`;
    $('armBadge').textContent = state.armed ? 'ARMED' : 'DISARMED';
    $('armBadge').className = `mini-chip ${state.armed ? 'armed' : ''}`;
    $('alert3dPill').classList.toggle('active', state.motionAlert);
    $('alert3dPill').textContent = `▲ MOTION ALERT — ${state.alertZone}`;
    $('fpsLbl').textContent = `${fps} FPS`;

    ['m1', 'm2', 'm3', 'm4'].forEach((id) => {
      $(`pwm-v-${id}`).textContent = String(state[id]);
      $(`pwm-${id}`).style.width = `${((state[id] - 1000) / 1000) * 100}%`;
    });

    $('jsonStatus').textContent = JSON.stringify({
      state: state.fsm, armed: state.armed,
      bat_v: Number(state.batV.toFixed(2)), bat_pct: Number(state.batPct.toFixed(1)),
      docked: state.docked, roll: Number(state.roll.toFixed(1)), pitch: Number(state.pitch.toFixed(1)),
      alt_m: Number(state.altM.toFixed(2)), lidar_min_m: Number(state.lidarMinM.toFixed(2)),
      alert: state.motionAlert, zone: state.alertZone,
    }, null, 2);

    refreshInspector();
  }

  function recordScope(nowMs) {
    if (nowMs - lastScopeT < 250) return;
    lastScopeT = nowMs;
    history.push({ bat: state.batPct, alt: state.altM, lid: state.lidarMinM });
    if (history.length > 90) history.shift();
    csvRows.push([simTime.toFixed(2), state.fsm, state.armed ? 1 : 0, state.batV.toFixed(2), state.batPct.toFixed(1), state.roll.toFixed(1), state.pitch.toFixed(1), state.altM.toFixed(2), state.lidarMinM.toFixed(2), state.m1, state.m2, state.m3, state.m4, state.motionAlert ? 1 : 0].join(','));
    if (csvRows.length > 2000) csvRows.splice(1, 1);
    $('recCountLbl').textContent = `${csvRows.length - 1} samples`;

    const W = scopeCanvas.width, H = scopeCanvas.height;
    scopeCtx.clearRect(0, 0, W, H);
    scopeCtx.strokeStyle = 'rgba(56,102,152,0.18)'; scopeCtx.lineWidth = 1;
    for (let y = 18; y < H; y += 20) { scopeCtx.beginPath(); scopeCtx.moveTo(0, y); scopeCtx.lineTo(W, y); scopeCtx.stroke(); }
    const trace = (fn, col) => {
      if (history.length < 2) return;
      scopeCtx.strokeStyle = col; scopeCtx.lineWidth = 1.8; scopeCtx.beginPath();
      history.forEach((p, i) => {
        const x = (i / 89) * W, y = H - 6 - Math.max(0, Math.min(1, fn(p))) * (H - 12);
        if (i === 0) scopeCtx.moveTo(x, y); else scopeCtx.lineTo(x, y);
      });
      scopeCtx.stroke();
    };
    trace((p) => p.bat / 100, '#22c55e');
    trace((p) => p.alt / 2.0, '#38bdf8');
    trace((p) => p.lid / 5.0, '#22d3ee');
  }

  function loop(now) {
    const dt = Math.min(0.05, Math.max(0.001, (now - lastT) / 1000));
    lastT = now;
    fpsCount++; fpsT += dt;
    if (fpsT >= 0.5) { fps = Math.round(fpsCount / fpsT); fpsCount = 0; fpsT = 0; }

    stepPhysics(dt, now);
    render3DScene(now);
    syncUi(now);
    recordScope(now);
    requestAnimationFrame(loop);
  }

  selectComponent('fc');
  logTerm('[BOOT] SentinelDrone 3D Hardware Twin ready (100% offline).', 'ok');
  logTerm('Try "explode 80", "arm", "motion ATRIUM", or drag to orbit.', '');
  requestAnimationFrame(loop);
})();
