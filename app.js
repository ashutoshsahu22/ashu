(() => {
  'use strict';

  // =========================================================================
  // 1. WORLD CONFIGURATION (Indoor Campus Floorplan in Local Meters)
  // =========================================================================
  const WORLD = {
    width: 24,   // meters
    height: 15,  // meters
    gridStep: 1, // 1m grid cells
    wallThickness: 0.28,
  };

  // Auto-Charging Dock in top-left corner
  const DOCK = {
    x: 1.9,
    y: 1.9,
    size: 2.1,
    radius: 0.42,
  };

  // Interior walls & structural pillars (AABB in meters: x, y, w, h)
  // Carefully spaced so corridors are wide, navigable, and showcase occlusion.
  const OBSTACLES = [
    // Upper divider separating Dock Lobby from Atrium
    { x: 5.5, y: 0.28, w: 0.45, h: 4.1, label: 'WALL' },
    // Central office/server bay block (upper-right)
    { x: 10.6, y: 2.9, w: 4.6, h: 2.6, label: 'SERVER BAY' },
    // Right wing partition
    { x: 18.8, y: 0.28, w: 0.45, h: 5.2, label: 'WALL' },
    // Lower-left storage room block
    { x: 3.3, y: 8.6, w: 3.8, h: 2.7, label: 'STORAGE' },
    // Center-bottom structural pillar pair
    { x: 11.4, y: 9.7, w: 1.3, h: 1.3, label: 'PILLAR' },
    { x: 15.6, y: 9.7, w: 1.3, h: 1.3, label: 'PILLAR' },
    // Lower-right partition
    { x: 20.1, y: 8.8, w: 0.45, h: 5.92, label: 'WALL' },
    // Small landmark pillar in mid-left corridor
    { x: 7.4, y: 5.9, w: 1.0, h: 1.0, label: 'PILLAR' },
  ];

  // Named surveillance zones for alerts & telemetry
  const ZONES = [
    { name: 'DOCK BAY',   x: 0,    y: 0,   w: 5.5,  h: 6.2 },
    { name: 'ATRIUM',     x: 5.5,  y: 0,   w: 13.3, h: 8.4 },
    { name: 'EAST WING',  x: 18.8, y: 0,   w: 5.2,  h: 8.8 },
    { name: 'SOUTH HALL', x: 0,    y: 6.2, w: 10.5, h: 8.8 },
    { name: 'CONCOURSE',  x: 10.5, y: 8.4, w: 9.6,  h: 6.6 },
    { name: 'LAB EXIT',   x: 20.1, y: 8.8, w: 3.9,  h: 6.2 },
  ];

  // Autonomous patrol loop waypoints (guaranteed obstacle-free)
  const PATROL_WAYPOINTS = [
    { x: 3.5,  y: 5.8 },
    { x: 8.2,  y: 2.2 },
    { x: 16.9, y: 2.0 },
    { x: 21.6, y: 2.6 },
    { x: 21.8, y: 7.2 },
    { x: 17.8, y: 7.6 },
    { x: 18.1, y: 12.6 },
    { x: 13.6, y: 12.8 },
    { x: 8.9,  y: 12.6 },
    { x: 1.9,  y: 12.9 },
    { x: 1.9,  y: 6.8 },
  ];

  // Precompute wall line segments for fast LiDAR & camera cone raycasting
  const SEGMENTS = [];
  function addRectSegments(x, y, w, h) {
    SEGMENTS.push({ x1: x, y1: y, x2: x + w, y2: y });
    SEGMENTS.push({ x1: x + w, y1: y, x2: x + w, y2: y + h });
    SEGMENTS.push({ x1: x + w, y1: y + h, x2: x, y2: y + h });
    SEGMENTS.push({ x1: x, y1: y + h, x2: x, y2: y });
  }
  const wt = WORLD.wallThickness;
  addRectSegments(wt, wt, WORLD.width - wt * 2, WORLD.height - wt * 2);
  for (const ob of OBSTACLES) addRectSegments(ob.x, ob.y, ob.w, ob.h);

  // Optical Flow structural landmark corners (for GPS-denied visual anchor lines)
  const LANDMARKS = [];
  for (const ob of OBSTACLES) {
    LANDMARKS.push(
      { x: ob.x, y: ob.y },
      { x: ob.x + ob.w, y: ob.y },
      { x: ob.x + ob.w, y: ob.y + ob.h },
      { x: ob.x, y: ob.y + ob.h }
    );
  }
  // Add perimeter corner markers
  LANDMARKS.push(
    { x: wt, y: wt },
    { x: WORLD.width - wt, y: wt },
    { x: WORLD.width - wt, y: WORLD.height - wt },
    { x: wt, y: WORLD.height - wt },
    { x: DOCK.x, y: DOCK.y }
  );

  // =========================================================================
  // 2. GRID-BASED A* PATHFINDER (Stuck-free RTH & Patrol Navigation)
  // =========================================================================
  const NAV_CELL = 0.5; // 48 x 30 nav grid
  const NAV_COLS = Math.floor(WORLD.width / NAV_CELL);
  const NAV_ROWS = Math.floor(WORLD.height / NAV_CELL);
  const DRONE_CLEARANCE = 0.52;
  const navBlocked = new Uint8Array(NAV_COLS * NAV_ROWS);

  function rectContainsExpanded(rx, ry, rw, rh, px, py, pad) {
    return px >= rx - pad && px <= rx + rw + pad && py >= ry - pad && py <= ry + rh + pad;
  }

  for (let r = 0; r < NAV_ROWS; r++) {
    for (let c = 0; c < NAV_COLS; c++) {
      const wx = (c + 0.5) * NAV_CELL;
      const wy = (r + 0.5) * NAV_CELL;
      let blocked =
        wx < wt + DRONE_CLEARANCE ||
        wy < wt + DRONE_CLEARANCE ||
        wx > WORLD.width - wt - DRONE_CLEARANCE ||
        wy > WORLD.height - wt - DRONE_CLEARANCE;
      if (!blocked) {
        for (const ob of OBSTACLES) {
          if (rectContainsExpanded(ob.x, ob.y, ob.w, ob.h, wx, wy, DRONE_CLEARANCE)) {
            blocked = true;
            break;
          }
        }
      }
      navBlocked[r * NAV_COLS + c] = blocked ? 1 : 0;
    }
  }

  function findNearestFreeCell(c0, r0) {
    c0 = Math.max(0, Math.min(NAV_COLS - 1, c0));
    r0 = Math.max(0, Math.min(NAV_ROWS - 1, r0));
    if (!navBlocked[r0 * NAV_COLS + c0]) return { c: c0, r: r0 };
    for (let rad = 1; rad < 8; rad++) {
      for (let dr = -rad; dr <= rad; dr++) {
        for (let dc = -rad; dc <= rad; dc++) {
          const c = c0 + dc;
          const r = r0 + dr;
          if (c >= 0 && r >= 0 && c < NAV_COLS && r < NAV_ROWS && !navBlocked[r * NAV_COLS + c]) {
            return { c, r };
          }
        }
      }
    }
    return { c: c0, r: r0 };
  }

  const DIRS8 = [
    [1, 0, 1], [-1, 0, 1], [0, 1, 1], [0, -1, 1],
    [1, 1, 1.414], [-1, 1, 1.414], [1, -1, 1.414], [-1, -1, 1.414],
  ];

  function computePath(sx, sy, tx, ty) {
    const start = findNearestFreeCell(Math.floor(sx / NAV_CELL), Math.floor(sy / NAV_CELL));
    const goal = findNearestFreeCell(Math.floor(tx / NAV_CELL), Math.floor(ty / NAV_CELL));
    const size = NAV_COLS * NAV_ROWS;
    const gScore = new Float32Array(size);
    gScore.fill(1e9);
    const parent = new Int32Array(size);
    parent.fill(-1);
    const closed = new Uint8Array(size);

    const startIdx = start.r * NAV_COLS + start.c;
    const goalIdx = goal.r * NAV_COLS + goal.c;
    gScore[startIdx] = 0;

    // Simple sorted open list (grid is small: 1440 cells max)
    const open = [{ idx: startIdx, f: Math.hypot(goal.c - start.c, goal.r - start.r) }];

    while (open.length > 0) {
      let bestI = 0;
      for (let i = 1; i < open.length; i++) {
        if (open[i].f < open[bestI].f) bestI = i;
      }
      const current = open.splice(bestI, 1)[0];
      const ci = current.idx;
      if (ci === goalIdx) break;
      if (closed[ci]) continue;
      closed[ci] = 1;

      const cc = ci % NAV_COLS;
      const cr = (ci - cc) / NAV_COLS;

      for (const [dc, dr, cost] of DIRS8) {
        const nc = cc + dc;
        const nr = cr + dr;
        if (nc < 0 || nr < 0 || nc >= NAV_COLS || nr >= NAV_ROWS) continue;
        const ni = nr * NAV_COLS + nc;
        if (closed[ni] || navBlocked[ni]) continue;
        // Prevent diagonal corner clipping
        if (dc !== 0 && dr !== 0) {
          if (navBlocked[cr * NAV_COLS + nc] || navBlocked[nr * NAV_COLS + cc]) continue;
        }
        const tentative = gScore[ci] + cost;
        if (tentative < gScore[ni]) {
          parent[ni] = ci;
          gScore[ni] = tentative;
          const h = Math.hypot(goal.c - nc, goal.r - nr);
          open.push({ idx: ni, f: tentative + h });
        }
      }
    }

    if (parent[goalIdx] === -1 && startIdx !== goalIdx) {
      return [{ x: tx, y: ty }];
    }

    const raw = [];
    let cur = goalIdx;
    while (cur !== -1) {
      const c = cur % NAV_COLS;
      const r = (cur - c) / NAV_COLS;
      raw.push({ x: (c + 0.5) * NAV_CELL, y: (r + 0.5) * NAV_CELL });
      if (cur === startIdx) break;
      cur = parent[cur];
    }
    raw.reverse();
    // Simplify collinear waypoints slightly for smooth flight
    if (raw.length > 0) {
      raw[raw.length - 1] = { x: tx, y: ty };
    }
    const simplified = [];
    for (let i = 0; i < raw.length; i++) {
      if (i === 0 || i === raw.length - 1 || i % 2 === 0) {
        simplified.push(raw[i]);
      }
    }
    return simplified;
  }

  // =========================================================================
  // 3. RAYCASTING HELPERS (LiDAR & Line-of-Sight Occluded Camera Cone)
  // =========================================================================
  function raycastSegments(ox, oy, dx, dy, maxDist) {
    let bestT = maxDist;
    for (let i = 0; i < SEGMENTS.length; i++) {
      const s = SEGMENTS[i];
      const sx = s.x2 - s.x1;
      const sy = s.y2 - s.y1;
      const denom = dx * sy - dy * sx;
      if (Math.abs(denom) < 1e-7) continue;
      const qx = s.x1 - ox;
      const qy = s.y1 - oy;
      const t = (qx * sy - qy * sx) / denom;
      if (t < 0 || t >= bestT) continue;
      const u = (qx * dy - qy * dx) / denom;
      if (u >= 0 && u <= 1) {
        bestT = t;
      }
    }
    return bestT;
  }

  function hasLineOfSight(x1, y1, x2, y2) {
    const vx = x2 - x1;
    const vy = y2 - y1;
    const dist = Math.hypot(vx, vy);
    if (dist < 1e-4) return true;
    const hit = raycastSegments(x1, y1, vx / dist, vy / dist, dist);
    return hit >= dist - 0.06;
  }

  function normalizeAngle(a) {
    while (a > Math.PI) a -= Math.PI * 2;
    while (a < -Math.PI) a += Math.PI * 2;
    return a;
  }

  function getZoneName(x, y) {
    for (const z of ZONES) {
      if (x >= z.x && x <= z.x + z.w && y >= z.y && y <= z.y + z.h) {
        return z.name;
      }
    }
    return 'CORRIDOR';
  }

  function resolveCircleCollisions(entity, radius) {
    // Clamp inside outer walls
    entity.x = Math.max(wt + radius, Math.min(WORLD.width - wt - radius, entity.x));
    entity.y = Math.max(wt + radius, Math.min(WORLD.height - wt - radius, entity.y));

    for (const ob of OBSTACLES) {
      const closestX = Math.max(ob.x, Math.min(entity.x, ob.x + ob.w));
      const closestY = Math.max(ob.y, Math.min(entity.y, ob.y + ob.h));
      const dx = entity.x - closestX;
      const dy = entity.y - closestY;
      const distSq = dx * dx + dy * dy;
      if (distSq < radius * radius) {
        const dist = Math.sqrt(distSq);
        if (dist > 1e-5) {
          const push = radius - dist;
          entity.x += (dx / dist) * push;
          entity.y += (dy / dist) * push;
        } else {
          // Inside rect fallback: push along shallowest axis
          const dl = entity.x - ob.x;
          const dr = ob.x + ob.w - entity.x;
          const dt = entity.y - ob.y;
          const db = ob.y + ob.h - entity.y;
          const m = Math.min(dl, dr, dt, db);
          if (m === dl) entity.x = ob.x - radius;
          else if (m === dr) entity.x = ob.x + ob.w + radius;
          else if (m === dt) entity.y = ob.y - radius;
          else entity.y = ob.y + ob.h + radius;
        }
      }
    }
  }

  // =========================================================================
  // 4. WEB AUDIO API BUZZER ALARM (Offline, Zero Assets)
  // =========================================================================
  class BuzzerAlarm {
    constructor() {
      this.ctx = null;
      this.enabled = true;
      this.active = false;
      this.nextBeepAt = 0;
      this.toggle = false;
    }

    unlock() {
      if (!this.ctx) {
        const AudioCtx = window.AudioContext || window.webkitAudioContext;
        if (AudioCtx) {
          this.ctx = new AudioCtx();
        }
      }
      if (this.ctx && this.ctx.state === 'suspended') {
        this.ctx.resume().catch(() => {});
      }
    }

    setEnabled(flag) {
      this.enabled = flag;
      if (flag) this.unlock();
    }

    update(nowMs, isAlertActive) {
      this.active = isAlertActive;
      if (!this.enabled || !isAlertActive || !this.ctx || this.ctx.state !== 'running') {
        return;
      }
      if (nowMs >= this.nextBeepAt) {
        this._playBeep();
        this.nextBeepAt = nowMs + 280;
      }
    }

    _playBeep() {
      const ctx = this.ctx;
      const now = ctx.currentTime;
      const osc = ctx.createOscillator();
      const gain = ctx.createGain();
      osc.type = 'sawtooth';
      osc.frequency.setValueAtTime(this.toggle ? 1680 : 1240, now);
      this.toggle = !this.toggle;

      gain.gain.setValueAtTime(0.0001, now);
      gain.gain.linearRampToValueAtTime(0.085, now + 0.015);
      gain.gain.exponentialRampToValueAtTime(0.0001, now + 0.16);

      osc.connect(gain);
      gain.connect(ctx.destination);
      osc.start(now);
      osc.stop(now + 0.18);
    }
  }

  const buzzer = new BuzzerAlarm();

  // =========================================================================
  // 5. SIMULATION STATE
  // =========================================================================
  const LIDAR_COUNT = 20;
  const LIDAR_MAX_RANGE = 5.4;
  const CAM_RANGE = 5.8;
  const CAM_HALF_FOV = (38 * Math.PI) / 180; // 76° total horizontal FOV
  const LOW_BATTERY_THRESHOLD = 20;
  const NORMAL_DRAIN_PER_SEC = 1.65; // ~48s from 100% -> 20% for crisp demo pacing
  const CHARGE_RATE_PER_SEC = 18.0;  // ~4.5s from 20% -> 100%

  const drone = {
    x: 3.1,
    y: 2.3,
    vx: 0,
    vy: 0,
    angle: 0.25,
    radius: 0.36,
    altitude: 1.0, // 1 = hovering/flying, 0 = landed on dock
    rotorPhase: 0,
    battery: 100,
    mode: 'AUTO',          // 'AUTO' | 'MANUAL'
    state: 'PATROL',       // 'PATROL' | 'MANUAL' | 'RETURNING' | 'LANDING' | 'CHARGING' | 'TAKEOFF'
    patrolIdx: 0,
    path: [],
    trail: [],
    lidarRays: new Array(LIDAR_COUNT),
    minClearance: 2.0,
    flowAnchors: [],
    alertActive: false,
    alertZone: '',
    lastAlertLogTime: 0,
    lowBatTriggered: false,
    rthReason: '',
  };

  for (let i = 0; i < LIDAR_COUNT; i++) {
    drone.lidarRays[i] = { angle: 0, dist: LIDAR_MAX_RANGE, hx: 0, hy: 0, hit: false };
  }

  const intruders = [];
  let nextIntruderId = 1;
  let draggingIntruder = null;
  let hoveredIntruder = null;

  const keys = { up: false, down: false, left: false, right: false };
  const padKeys = { up: false, down: false, left: false, right: false };

  let showPlannedPath = true;
  let fastDrain = false;

  // =========================================================================
  // 6. DOM REFERENCES & EVENT LOG
  // =========================================================================
  const canvas = document.getElementById('simCanvas');
  const ctx = canvas.getContext('2d');
  const canvasWrapper = document.getElementById('canvasWrapper');
  const offscreen = document.createElement('canvas');
  const offCtx = offscreen.getContext('2d');

  const ui = {
    headerStatusDot: document.getElementById('headerStatusDot'),
    fpsBadge: document.getElementById('fpsBadge'),
    alertVignette: document.getElementById('alertVignette'),
    alertBanner: document.getElementById('alertBanner'),
    alertBannerText: document.getElementById('alertBannerText'),
    alertBannerZone: document.getElementById('alertBannerZone'),
    batteryBanner: document.getElementById('batteryBanner'),
    batteryBannerText: document.getElementById('batteryBannerText'),
    controlHint: document.getElementById('controlHint'),
    phoneClock: document.getElementById('phoneClock'),
    miniBatFill: document.getElementById('miniBatFill'),
    stateChip: document.getElementById('stateChip'),
    batteryText: document.getElementById('batteryText'),
    batteryBarFill: document.getElementById('batteryBarFill'),
    batterySubText: document.getElementById('batterySubText'),
    lowBatDemoBtn: document.getElementById('lowBatDemoBtn'),
    telPos: document.getElementById('telPos'),
    telClearance: document.getElementById('telClearance'),
    telZone: document.getElementById('telZone'),
    telSensor: document.getElementById('telSensor'),
    btnAutoMode: document.getElementById('btnAutoMode'),
    btnManualMode: document.getElementById('btnManualMode'),
    manualPad: document.getElementById('manualPad'),
    btnReturnCharge: document.getElementById('btnReturnCharge'),
    rthBtnLabel: document.getElementById('rthBtnLabel'),
    intruderCountBadge: document.getElementById('intruderCountBadge'),
    btnSpawnIntruder: document.getElementById('btnSpawnIntruder'),
    btnClearIntruders: document.getElementById('btnClearIntruders'),
    chkSound: document.getElementById('chkSound'),
    chkShowPath: document.getElementById('chkShowPath'),
    chkFastDrain: document.getElementById('chkFastDrain'),
    btnClearLog: document.getElementById('btnClearLog'),
    eventLog: document.getElementById('eventLog'),
  };

  function formatTime(date = new Date()) {
    return date.toTimeString().slice(0, 8);
  }

  function addLog(message, type = 'info') {
    const li = document.createElement('li');
    li.className = `log-item log-${type}`;
    const timeSpan = document.createElement('span');
    timeSpan.className = 'log-time';
    timeSpan.textContent = `[${formatTime()}]`;
    li.appendChild(timeSpan);
    li.appendChild(document.createTextNode(message));
    ui.eventLog.prepend(li);
    while (ui.eventLog.children.length > 45) {
      ui.eventLog.lastChild.remove();
    }
  }

  function updateClock() {
    const d = new Date();
    ui.phoneClock.textContent = d.toTimeString().slice(0, 5);
  }
  updateClock();
  setInterval(updateClock, 15000);

  // =========================================================================
  // 7. INTRUDER MANAGEMENT (Spawn, Autonomous Walk, Drag-and-Drop)
  // =========================================================================
  const INTRUDER_SPAWNS = [
    { x: 14.5, y: 7.4 },
    { x: 8.6,  y: 12.2 },
    { x: 17.5, y: 2.3 },
    { x: 22.0, y: 11.4 },
    { x: 5.8,  y: 13.0 },
    { x: 12.5, y: 12.8 },
  ];

  function spawnIntruder(customPos) {
    let pos = customPos;
    if (!pos) {
      pos = INTRUDER_SPAWNS[(nextIntruderId - 1) % INTRUDER_SPAWNS.length];
      // Nudge slightly if multiple
      pos = {
        x: pos.x + (Math.random() - 0.5) * 0.8,
        y: pos.y + (Math.random() - 0.5) * 0.8,
      };
    }
    const angle = Math.random() * Math.PI * 2;
    const speed = 1.15 + Math.random() * 0.45;
    const ent = {
      id: nextIntruderId++,
      x: pos.x,
      y: pos.y,
      vx: Math.cos(angle) * speed,
      vy: Math.sin(angle) * speed,
      speed,
      radius: 0.3,
      detected: false,
      dragging: false,
      lastX: pos.x,
      lastY: pos.y,
      moving: true,
      pulse: Math.random() * Math.PI * 2,
      turnTimer: 1.5 + Math.random() * 2.5,
    };
    resolveCircleCollisions(ent, ent.radius + 0.05);
    intruders.push(ent);
    updateIntruderBadge();
    addLog(`Intruder #${ent.id} entered ${getZoneName(ent.x, ent.y)}`, 'warn');
    return ent;
  }

  function updateIntruderBadge() {
    ui.intruderCountBadge.textContent = `${intruders.length} Active`;
  }

  // =========================================================================
  // 8. MODE & RTH TRANSITIONS
  // =========================================================================
  function setMode(newMode) {
    buzzer.unlock();
    drone.mode = newMode;
    ui.btnAutoMode.classList.toggle('active', newMode === 'AUTO');
    ui.btnManualMode.classList.toggle('active', newMode === 'MANUAL');
    ui.btnAutoMode.setAttribute('aria-selected', newMode === 'AUTO' ? 'true' : 'false');
    ui.btnManualMode.setAttribute('aria-selected', newMode === 'MANUAL' ? 'true' : 'false');
    ui.manualPad.hidden = newMode !== 'MANUAL';

    if (drone.state === 'CHARGING' || drone.state === 'LANDING') {
      addLog(`Mode queued: ${newMode === 'AUTO' ? 'AUTO PATROL' : 'MANUAL'} (finishing charge)`, 'info');
      return;
    }

    if (newMode === 'MANUAL') {
      if (drone.state === 'RETURNING') {
        addLog('Manual override — RTH paused', 'warn');
      } else {
        addLog('Switched to MANUAL CONTROL (WASD / Arrows)', 'info');
      }
      drone.state = 'MANUAL';
      drone.path = [];
      ui.controlHint.textContent = 'WASD / Arrows to fly • Drag intruder dot into camera cone';
    } else {
      drone.state = 'PATROL';
      assignPatrolPath();
      addLog('Switched to AUTO PATROL mode', 'info');
      ui.controlHint.textContent = 'Drag intruder dot into view • Switch to Manual for WASD / Arrows';
    }
  }

  function triggerReturnToCharge(reason = 'User requested Return to Charge') {
    buzzer.unlock();
    if (drone.state === 'CHARGING') {
      addLog('Already docked and charging', 'charge');
      return;
    }
    if (drone.state === 'LANDING') return;
    drone.rthReason = reason;
    drone.state = 'RETURNING';
    drone.path = computePath(drone.x, drone.y, DOCK.x, DOCK.y);
    addLog(`${reason} — Routing to dock`, 'warn');
  }

  function assignPatrolPath() {
    const wp = PATROL_WAYPOINTS[drone.patrolIdx % PATROL_WAYPOINTS.length];
    drone.path = computePath(drone.x, drone.y, wp.x, wp.y);
  }

  // =========================================================================
  // 9. UI EVENT BINDINGS
  // =========================================================================
  ui.btnAutoMode.addEventListener('click', () => setMode('AUTO'));
  ui.btnManualMode.addEventListener('click', () => setMode('MANUAL'));

  ui.btnReturnCharge.addEventListener('click', () => {
    if (drone.state === 'RETURNING' && !drone.lowBatTriggered) {
      // Allow user to cancel manual RTH
      if (drone.mode === 'AUTO') {
        drone.state = 'PATROL';
        assignPatrolPath();
      } else {
        drone.state = 'MANUAL';
        drone.path = [];
      }
      addLog('Return to Charge cancelled by operator', 'info');
    } else {
      triggerReturnToCharge('Manual Return to Charge');
    }
  });

  ui.btnSpawnIntruder.addEventListener('click', () => {
    buzzer.unlock();
    spawnIntruder();
  });

  ui.btnClearIntruders.addEventListener('click', () => {
    intruders.length = 0;
    draggingIntruder = null;
    drone.alertActive = false;
    updateIntruderBadge();
    addLog('Zone cleared — intruders removed', 'info');
  });

  ui.lowBatDemoBtn.addEventListener('click', () => {
    buzzer.unlock();
    if (drone.state === 'CHARGING' || drone.state === 'LANDING') return;
    drone.battery = 22;
    drone.lowBatTriggered = false;
    addLog('Demo preset: Battery set to 22% (watch <20% auto-RTH)', 'warn');
  });

  ui.chkSound.addEventListener('change', (e) => {
    buzzer.setEnabled(e.target.checked);
    addLog(`Buzzer alarm audio ${e.target.checked ? 'enabled' : 'muted'}`, 'info');
  });

  ui.chkShowPath.addEventListener('change', (e) => {
    showPlannedPath = e.target.checked;
  });

  ui.chkFastDrain.addEventListener('change', (e) => {
    fastDrain = e.target.checked;
    addLog(`Battery drain rate: ${fastDrain ? '2× Demo' : '1× Normal'}`, 'info');
  });

  ui.btnClearLog.addEventListener('click', () => {
    ui.eventLog.innerHTML = '';
    addLog('Log cleared', 'info');
  });

  // Keyboard controls (WASD + Arrows)
  const keyMap = {
    KeyW: 'up', ArrowUp: 'up',
    KeyS: 'down', ArrowDown: 'down',
    KeyA: 'left', ArrowLeft: 'left',
    KeyD: 'right', ArrowRight: 'right',
  };

  window.addEventListener('keydown', (e) => {
    const dir = keyMap[e.code];
    if (!dir) return;
    buzzer.unlock();
    if (['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(e.code)) {
      e.preventDefault();
    }
    keys[dir] = true;
  });

  window.addEventListener('keyup', (e) => {
    const dir = keyMap[e.code];
    if (!dir) return;
    keys[dir] = false;
  });

  window.addEventListener('blur', () => {
    keys.up = keys.down = keys.left = keys.right = false;
    padKeys.up = padKeys.down = padKeys.left = padKeys.right = false;
  });

  // On-screen D-pad buttons in phone panel
  document.querySelectorAll('.dpad-btn').forEach((btn) => {
    const dir = btn.dataset.dir;
    const press = (e) => {
      e.preventDefault();
      buzzer.unlock();
      padKeys[dir] = true;
      btn.classList.add('pressed');
    };
    const release = () => {
      padKeys[dir] = false;
      btn.classList.remove('pressed');
    };
    btn.addEventListener('pointerdown', press);
    btn.addEventListener('pointerup', release);
    btn.addEventListener('pointerleave', release);
    btn.addEventListener('pointercancel', release);
  });

  // Unlock Web Audio on any first pointer interaction
  canvas.addEventListener('pointerdown', () => buzzer.unlock(), { once: true });

  // =========================================================================
  // 10. CANVAS SIZING & STATIC FLOORPLAN PRE-RENDER
  // =========================================================================
  let view = { width: 800, height: 500, scale: 32, ox: 0, oy: 0, dpr: 1 };

  function worldToScreen(wx, wy) {
    return { x: view.ox + wx * view.scale, y: view.oy + wy * view.scale };
  }

  function screenToWorld(sx, sy) {
    return { x: (sx - view.ox) / view.scale, y: (sy - view.oy) / view.scale };
  }

  function resizeCanvas() {
    const rect = canvasWrapper.getBoundingClientRect();
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    view.width = Math.max(300, Math.floor(rect.width));
    view.height = Math.max(220, Math.floor(rect.height));
    view.dpr = dpr;

    canvas.width = Math.floor(view.width * dpr);
    canvas.height = Math.floor(view.height * dpr);
    offscreen.width = canvas.width;
    offscreen.height = canvas.height;

    const padX = 28;
    const padTop = 46;
    const padBottom = 58;
    const scaleX = (view.width - padX * 2) / WORLD.width;
    const scaleY = (view.height - padTop - padBottom) / WORLD.height;
    view.scale = Math.max(10, Math.min(scaleX, scaleY));
    view.ox = (view.width - WORLD.width * view.scale) * 0.5;
    view.oy = padTop + (view.height - padTop - padBottom - WORLD.height * view.scale) * 0.5;

    renderStaticMap();
  }

  function renderStaticMap() {
    const c = offCtx;
    c.save();
    c.scale(view.dpr, view.dpr);

    // Outer background
    c.fillStyle = '#070c14';
    c.fillRect(0, 0, view.width, view.height);

    const { ox, oy, scale } = view;
    const W = WORLD.width * scale;
    const H = WORLD.height * scale;

    // Floor base
    const floorGrad = c.createLinearGradient(ox, oy, ox + W, oy + H);
    floorGrad.addColorStop(0, '#0e1726');
    floorGrad.addColorStop(1, '#0b121f');
    c.fillStyle = floorGrad;
    c.fillRect(ox, oy, W, H);

    // Subtle metric grid
    c.lineWidth = 1;
    for (let x = 0; x <= WORLD.width; x += WORLD.gridStep) {
      const px = Math.round(ox + x * scale) + 0.5;
      c.strokeStyle = x % 4 === 0 ? 'rgba(56, 102, 152, 0.22)' : 'rgba(56, 102, 152, 0.09)';
      c.beginPath();
      c.moveTo(px, oy);
      c.lineTo(px, oy + H);
      c.stroke();
    }
    for (let y = 0; y <= WORLD.height; y += WORLD.gridStep) {
      const py = Math.round(oy + y * scale) + 0.5;
      c.strokeStyle = y % 4 === 0 ? 'rgba(56, 102, 152, 0.22)' : 'rgba(56, 102, 152, 0.09)';
      c.beginPath();
      c.moveTo(ox, py);
      c.lineTo(ox + W, py);
      c.stroke();
    }

    // Subtle optical-flow floor micro-texture dots
    c.fillStyle = 'rgba(148, 163, 184, 0.1)';
    for (let x = 1; x < WORLD.width; x += 1) {
      for (let y = 1; y < WORLD.height; y += 1) {
        c.fillRect(ox + x * scale - 0.8, oy + y * scale - 0.8, 1.6, 1.6);
      }
    }

    // Zone labels
    c.font = `700 ${Math.max(10, scale * 0.34)}px ui-monospace, Consolas, monospace`;
    c.fillStyle = 'rgba(142, 163, 194, 0.22)';
    c.textAlign = 'left';
    c.textBaseline = 'top';
    for (const z of ZONES) {
      if (z.name === 'DOCK BAY') continue;
      c.fillText(z.name, ox + (z.x + 0.6) * scale, oy + (z.y + 0.55) * scale);
    }

    // Local metric ruler ticks on top/left edge
    c.font = `600 ${Math.max(8, scale * 0.24)}px ui-monospace, Consolas, monospace`;
    c.fillStyle = 'rgba(100, 128, 168, 0.55)';
    c.textAlign = 'center';
    c.textBaseline = 'bottom';
    for (let x = 4; x < WORLD.width; x += 4) {
      c.fillText(`${x}m`, ox + x * scale, oy - 4);
    }
    c.textAlign = 'right';
    c.textBaseline = 'middle';
    for (let y = 4; y < WORLD.height; y += 4) {
      c.fillText(`${y}m`, ox - 5, oy + y * scale);
    }

    // Auto-Charging Dock pad base
    const dx = ox + DOCK.x * scale;
    const dy = oy + DOCK.y * scale;
    const ds = DOCK.size * scale;
    c.save();
    c.fillStyle = 'rgba(34, 197, 94, 0.08)';
    c.strokeStyle = 'rgba(34, 197, 94, 0.65)';
    c.lineWidth = 2;
    c.setLineDash([scale * 0.2, scale * 0.12]);
    c.fillRect(dx - ds * 0.5, dy - ds * 0.5, ds, ds);
    c.strokeRect(dx - ds * 0.5, dy - ds * 0.5, ds, ds);
    c.setLineDash([]);

    // Inner charging circle + lightning glyph
    c.strokeStyle = 'rgba(74, 222, 128, 0.45)';
    c.lineWidth = 1.6;
    c.beginPath();
    c.arc(dx, dy, DOCK.radius * scale * 1.45, 0, Math.PI * 2);
    c.stroke();

    // Pad contact bars
    c.fillStyle = 'rgba(74, 222, 128, 0.55)';
    c.fillRect(dx - ds * 0.3, dy - ds * 0.34, ds * 0.6, Math.max(2, scale * 0.06));
    c.fillRect(dx - ds * 0.3, dy + ds * 0.28, ds * 0.6, Math.max(2, scale * 0.06));

    // Subtle lightning bolt icon at dock center
    const bs = scale * 0.36;
    c.fillStyle = 'rgba(74, 222, 128, 0.45)';
    c.beginPath();
    c.moveTo(dx + bs * 0.12, dy - bs * 0.95);
    c.lineTo(dx - bs * 0.48, dy + bs * 0.08);
    c.lineTo(dx - bs * 0.02, dy + bs * 0.08);
    c.lineTo(dx - bs * 0.16, dy + bs * 0.95);
    c.lineTo(dx + bs * 0.48, dy - bs * 0.08);
    c.lineTo(dx + bs * 0.02, dy - bs * 0.08);
    c.closePath();
    c.fill();

    // Dock label
    c.font = `700 ${Math.max(8, scale * 0.22)}px ui-monospace, Consolas, monospace`;
    c.fillStyle = '#86efac';
    c.textAlign = 'center';
    c.textBaseline = 'top';
    c.fillText('AUTO-CHARGING DOCK', dx, dy + ds * 0.5 + 4);
    c.restore();

    // Interior walls & obstacles
    for (const ob of OBSTACLES) {
      const bx = ox + ob.x * scale;
      const by = oy + ob.y * scale;
      const bw = ob.w * scale;
      const bh = ob.h * scale;

      // Subtle shadow
      c.fillStyle = 'rgba(0, 0, 0, 0.42)';
      c.fillRect(bx + 3, by + 4, bw, bh);

      // Wall fill
      c.fillStyle = '#1b2b44';
      c.fillRect(bx, by, bw, bh);

      // Diagonal hatching for structural blocks
      if (ob.label !== 'WALL') {
        c.save();
        c.beginPath();
        c.rect(bx, by, bw, bh);
        c.clip();
        c.strokeStyle = 'rgba(56, 189, 248, 0.08)';
        c.lineWidth = 2;
        const step = 10;
        for (let i = -bh; i < bw + bh; i += step) {
          c.beginPath();
          c.moveTo(bx + i, by);
          c.lineTo(bx + i - bh, by + bh);
          c.stroke();
        }
        c.restore();
      }

      // Crisp bevel border
      c.strokeStyle = '#3b5882';
      c.lineWidth = 1.5;
      c.strokeRect(bx, by, bw, bh);

      // Optional label
      if (ob.label && ob.label !== 'WALL' && ob.label !== 'PILLAR') {
        c.font = `700 ${Math.max(9, scale * 0.27)}px ui-monospace, Consolas, monospace`;
        c.fillStyle = 'rgba(191, 219, 254, 0.52)';
        c.textAlign = 'center';
        c.textBaseline = 'middle';
        c.fillText(ob.label, bx + bw * 0.5, by + bh * 0.5);
      }
    }

    // Optical-flow landmark corner ticks
    c.strokeStyle = 'rgba(167, 139, 250, 0.45)';
    c.lineWidth = 1.2;
    for (const lm of LANDMARKS) {
      const lx = ox + lm.x * scale;
      const ly = oy + lm.y * scale;
      c.beginPath();
      c.moveTo(lx - 3, ly);
      c.lineTo(lx + 3, ly);
      c.moveTo(lx, ly - 3);
      c.lineTo(lx, ly + 3);
      c.stroke();
    }

    // Outer perimeter border walls
    const t = wt * scale;
    c.fillStyle = '#20324e';
    c.fillRect(ox, oy, W, t);
    c.fillRect(ox, oy + H - t, W, t);
    c.fillRect(ox, oy, t, H);
    c.fillRect(ox + W - t, oy, t, H);

    c.strokeStyle = '#4f73a6';
    c.lineWidth = 1.5;
    c.strokeRect(ox + t, oy + t, W - t * 2, H - t * 2);

    c.restore();
  }

  let resizeRaf = 0;
  function scheduleResize() {
    if (resizeRaf) return;
    resizeRaf = requestAnimationFrame(() => {
      resizeRaf = 0;
      resizeCanvas();
    });
  }

  window.addEventListener('resize', scheduleResize);
  if (typeof ResizeObserver !== 'undefined') {
    new ResizeObserver(scheduleResize).observe(canvasWrapper);
  }
  resizeCanvas();

  // =========================================================================
  // 11. DRAG & DROP INTERACTION FOR INTRUDER DOT
  // =========================================================================
  function getCanvasPointerPos(e) {
    const rect = canvas.getBoundingClientRect();
    return { x: e.clientX - rect.left, y: e.clientY - rect.top };
  }

  function findIntruderAt(wx, wy, hitPad = 0.35) {
    let best = null;
    let bestD = Infinity;
    for (const ent of intruders) {
      const d = Math.hypot(ent.x - wx, ent.y - wy);
      if (d <= ent.radius + hitPad && d < bestD) {
        best = ent;
        bestD = d;
      }
    }
    return best;
  }

  canvas.addEventListener('pointerdown', (e) => {
    const pt = getCanvasPointerPos(e);
    const w = screenToWorld(pt.x, pt.y);
    const hit = findIntruderAt(w.x, w.y, 0.45);
    if (hit) {
      draggingIntruder = hit;
      hit.dragging = true;
      canvas.setPointerCapture(e.pointerId);
      canvas.classList.add('is-dragging');
      e.preventDefault();
    }
  });

  canvas.addEventListener('pointermove', (e) => {
    const pt = getCanvasPointerPos(e);
    const w = screenToWorld(pt.x, pt.y);
    if (draggingIntruder) {
      draggingIntruder.x = w.x;
      draggingIntruder.y = w.y;
      resolveCircleCollisions(draggingIntruder, draggingIntruder.radius + 0.04);
      draggingIntruder.moving = true;
      return;
    }
    hoveredIntruder = findIntruderAt(w.x, w.y, 0.35);
    canvas.classList.toggle('is-hover-intruder', Boolean(hoveredIntruder));
  });

  function endDrag(e) {
    if (!draggingIntruder) return;
    draggingIntruder.dragging = false;
    // Give a gentle walk direction after drop
    const ang = Math.random() * Math.PI * 2;
    draggingIntruder.vx = Math.cos(ang) * draggingIntruder.speed;
    draggingIntruder.vy = Math.sin(ang) * draggingIntruder.speed;
    draggingIntruder = null;
    canvas.classList.remove('is-dragging');
    try { canvas.releasePointerCapture(e.pointerId); } catch (_) {}
  }

  canvas.addEventListener('pointerup', endDrag);
  canvas.addEventListener('pointercancel', endDrag);

  // Double-click anywhere open in the arena to drop an intruder there
  canvas.addEventListener('dblclick', (e) => {
    const pt = getCanvasPointerPos(e);
    const w = screenToWorld(pt.x, pt.y);
    if (w.x > wt + 0.3 && w.y > wt + 0.3 && w.x < WORLD.width - wt - 0.3 && w.y < WORLD.height - wt - 0.3) {
      spawnIntruder(w);
    }
  });

  // =========================================================================
  // 12. SIMULATION UPDATE
  // =========================================================================
  function steerAlongPath(dt, maxSpeed, arrivalDist) {
    if (drone.path.length === 0) return true;
    const target = drone.path[0];
    const dx = target.x - drone.x;
    const dy = target.y - drone.y;
    const dist = Math.hypot(dx, dy);

    const isLast = drone.path.length === 1;
    if (dist < (isLast ? arrivalDist : 0.42)) {
      drone.path.shift();
      return drone.path.length === 0;
    }

    const desiredSpeed = isLast ? Math.min(maxSpeed, Math.max(0.6, dist * 2.2)) : maxSpeed;
    const dvx = (dx / dist) * desiredSpeed;
    const dvy = (dy / dist) * desiredSpeed;
    const blend = 1 - Math.exp(-5.5 * dt);
    drone.vx += (dvx - drone.vx) * blend;
    drone.vy += (dvy - drone.vy) * blend;

    const targetAngle = Math.atan2(dy, dx);
    drone.angle += normalizeAngle(targetAngle - drone.angle) * (1 - Math.exp(-7 * dt));
    return false;
  }

  function updateDrone(dt) {
    const drainMult = fastDrain ? 2.0 : 1.0;

    // 1. State machine
    if (drone.state === 'CHARGING') {
      drone.vx = 0;
      drone.vy = 0;
      drone.altitude = 0;
      drone.battery = Math.min(100, drone.battery + CHARGE_RATE_PER_SEC * dt);
      drone.rotorPhase += dt * 4;
      if (drone.battery >= 100) {
        drone.battery = 100;
        drone.lowBatTriggered = false;
        drone.state = 'TAKEOFF';
        addLog('Battery 100% — Undocking and resuming patrol', 'charge');
      }
      return;
    }

    if (drone.state === 'TAKEOFF') {
      drone.vx = 0;
      drone.vy = 0;
      drone.altitude = Math.min(1, drone.altitude + dt * 2.2);
      drone.rotorPhase += dt * 28;
      if (drone.altitude >= 1) {
        drone.mode = 'AUTO';
        ui.btnAutoMode.classList.add('active');
        ui.btnManualMode.classList.remove('active');
        ui.btnAutoMode.setAttribute('aria-selected', 'true');
        ui.btnManualMode.setAttribute('aria-selected', 'false');
        ui.manualPad.hidden = true;
        drone.state = 'PATROL';
        assignPatrolPath();
        addLog('Patrol resumed automatically', 'info');
      }
      return;
    }

    if (drone.state === 'LANDING') {
      // Gently center on dock while descending
      drone.x += (DOCK.x - drone.x) * Math.min(1, dt * 6);
      drone.y += (DOCK.y - drone.y) * Math.min(1, dt * 6);
      drone.vx = 0;
      drone.vy = 0;
      drone.altitude = Math.max(0, drone.altitude - dt * 1.6);
      drone.rotorPhase += dt * (10 + drone.altitude * 22);
      if (drone.altitude <= 0) {
        drone.state = 'CHARGING';
        addLog('Landed on Auto-Charging Dock — Recharging...', 'charge');
      }
      return;
    }

    // Active flight states drain battery
    const speedMag = Math.hypot(drone.vx, drone.vy);
    const drain = (NORMAL_DRAIN_PER_SEC * (0.72 + speedMag * 0.11)) * drainMult;
    drone.battery = Math.max(0, drone.battery - drain * dt);

    // Failsafe: below 20% auto-returns to dock (even from Patrol or Manual)
    if (drone.battery < LOW_BATTERY_THRESHOLD && !drone.lowBatTriggered && drone.state !== 'RETURNING') {
      drone.lowBatTriggered = true;
      triggerReturnToCharge('Battery below 20%');
    }

    if (drone.state === 'RETURNING') {
      if (drone.path.length === 0) {
        drone.path = computePath(drone.x, drone.y, DOCK.x, DOCK.y);
      }
      const arrived = steerAlongPath(dt, 3.6, 0.22);
      if (arrived || Math.hypot(DOCK.x - drone.x, DOCK.y - drone.y) < 0.28) {
        drone.state = 'LANDING';
        drone.path = [];
        addLog('Reached dock perimeter — Auto-landing', 'charge');
      }
    } else if (drone.state === 'PATROL') {
      if (drone.path.length === 0) {
        drone.patrolIdx = (drone.patrolIdx + 1) % PATROL_WAYPOINTS.length;
        assignPatrolPath();
      }
      const arrived = steerAlongPath(dt, 2.7, 0.35);
      if (arrived) {
        drone.patrolIdx = (drone.patrolIdx + 1) % PATROL_WAYPOINTS.length;
        assignPatrolPath();
      }
    } else if (drone.state === 'MANUAL') {
      const ix = (keys.right || padKeys.right ? 1 : 0) - (keys.left || padKeys.left ? 1 : 0);
      const iy = (keys.down || padKeys.down ? 1 : 0) - (keys.up || padKeys.up ? 1 : 0);
      let tvx = 0;
      let tvy = 0;
      if (ix !== 0 || iy !== 0) {
        const len = Math.hypot(ix, iy);
        const manualSpeed = 3.8;
        tvx = (ix / len) * manualSpeed;
        tvy = (iy / len) * manualSpeed;
        const targetAngle = Math.atan2(tvy, tvx);
        drone.angle += normalizeAngle(targetAngle - drone.angle) * (1 - Math.exp(-9 * dt));
      }
      const accel = 1 - Math.exp(-7.5 * dt);
      drone.vx += (tvx - drone.vx) * accel;
      drone.vy += (tvy - drone.vy) * accel;
    }

    // Integrate position & resolve wall collisions
    drone.x += drone.vx * dt;
    drone.y += drone.vy * dt;
    resolveCircleCollisions(drone, drone.radius);
    drone.altitude = 1;
    drone.rotorPhase += dt * (26 + speedMag * 5);

    // Trail history (ring-trimmed)
    const last = drone.trail[drone.trail.length - 1];
    if (!last || Math.hypot(drone.x - last.x, drone.y - last.y) > 0.18) {
      drone.trail.push({ x: drone.x, y: drone.y });
      if (drone.trail.length > 42) drone.trail.shift();
    }
  }

  function updateSensors() {
    // 1. 2D LiDAR 360° rays
    let minD = LIDAR_MAX_RANGE;
    for (let i = 0; i < LIDAR_COUNT; i++) {
      const ang = drone.angle + (i / LIDAR_COUNT) * Math.PI * 2;
      const dx = Math.cos(ang);
      const dy = Math.sin(ang);
      const dist = raycastSegments(drone.x, drone.y, dx, dy, LIDAR_MAX_RANGE);
      const ray = drone.lidarRays[i];
      ray.angle = ang;
      ray.dist = dist;
      ray.hx = drone.x + dx * dist;
      ray.hy = drone.y + dy * dist;
      ray.hit = dist < LIDAR_MAX_RANGE - 0.02;
      if (dist < minD) minD = dist;
    }
    drone.minClearance = minD;

    // 2. Optical Flow local landmark anchors (nearest 4 visible corners within 5.5m)
    const visible = [];
    for (const lm of LANDMARKS) {
      const d = Math.hypot(lm.x - drone.x, lm.y - drone.y);
      if (d > 0.4 && d < 5.6 && hasLineOfSight(drone.x, drone.y, lm.x, lm.y)) {
        visible.push({ x: lm.x, y: lm.y, d });
      }
    }
    visible.sort((a, b) => a.d - b.d);
    drone.flowAnchors = visible.slice(0, 4);
  }

  function updateIntrudersAndDetection(dt, nowMs) {
    let anyDetected = false;
    let alertZone = '';
    let alertId = null;

    for (const ent of intruders) {
      ent.pulse += dt * 5;
      ent.lastX = ent.x;
      ent.lastY = ent.y;

      if (!ent.dragging) {
        ent.turnTimer -= dt;
        if (ent.turnTimer <= 0) {
          ent.turnTimer = 2.0 + Math.random() * 2.8;
          const jitter = (Math.random() - 0.5) * 1.1;
          const a = Math.atan2(ent.vy, ent.vx) + jitter;
          ent.vx = Math.cos(a) * ent.speed;
          ent.vy = Math.sin(a) * ent.speed;
        }

        const prevX = ent.x;
        const prevY = ent.y;
        ent.x += ent.vx * dt;
        ent.y += ent.vy * dt;

        // Bounce cleanly off walls/obstacles
        const ox = ent.x;
        const oy = ent.y;
        resolveCircleCollisions(ent, ent.radius + 0.04);
        const collidedX = Math.abs(ent.x - ox) > 1e-4;
        const collidedY = Math.abs(ent.y - oy) > 1e-4;
        if (collidedX) ent.vx = -ent.vx;
        if (collidedY) ent.vy = -ent.vy;
        if (Math.hypot(ent.x - prevX, ent.y - prevY) < 0.002) {
          const a = Math.random() * Math.PI * 2;
          ent.vx = Math.cos(a) * ent.speed;
          ent.vy = Math.sin(a) * ent.speed;
        }
        ent.moving = true;
      }

      // True displacement check (also active while dragging so drag-into-cone alerts immediately)
      const movedDist = Math.hypot(ent.x - ent.lastX, ent.y - ent.lastY);
      ent.moving = ent.dragging || movedDist > 0.002;

      // Check camera cone detection (active whenever drone is airborne and target is moving)
      let detected = false;
      if (drone.altitude > 0.25 && ent.moving) {
        const dx = ent.x - drone.x;
        const dy = ent.y - drone.y;
        const dist = Math.hypot(dx, dy);
        if (dist <= CAM_RANGE) {
          const ang = Math.atan2(dy, dx);
          const diff = Math.abs(normalizeAngle(ang - drone.angle));
          if (diff <= CAM_HALF_FOV && hasLineOfSight(drone.x, drone.y, ent.x, ent.y)) {
            detected = true;
          }
        }
      }

      ent.detected = detected;
      if (detected) {
        anyDetected = true;
        alertZone = getZoneName(ent.x, ent.y);
        alertId = ent.id;
      }
    }

    const wasAlert = drone.alertActive;
    drone.alertActive = anyDetected;
    drone.alertZone = alertZone;

    if (anyDetected && (!wasAlert || nowMs - drone.lastAlertLogTime > 4000)) {
      drone.lastAlertLogTime = nowMs;
      addLog(`ALERT! Motion detected (#${alertId}) in ${alertZone}`, 'alert');
    }

    buzzer.update(nowMs, anyDetected);
  }

  // =========================================================================
  // 13. LIVE CANVAS RENDERING
  // =========================================================================
  function renderFrame(nowMs) {
    const { ox, oy, scale, dpr } = view;
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.drawImage(offscreen, 0, 0);

    ctx.save();
    ctx.scale(dpr, dpr);

    // Subtle pulsing charging ring around dock when docked or returning
    if (drone.state === 'CHARGING' || drone.state === 'RETURNING' || drone.state === 'LANDING') {
      const ds = worldToScreen(DOCK.x, DOCK.y);
      const pulse = 0.5 + 0.5 * Math.sin(nowMs * 0.006);
      ctx.strokeStyle = drone.state === 'CHARGING'
        ? `rgba(74, 222, 128, ${0.35 + pulse * 0.5})`
        : `rgba(251, 191, 36, ${0.3 + pulse * 0.45})`;
      ctx.lineWidth = 2.5;
      ctx.beginPath();
      ctx.arc(ds.x, ds.y, (DOCK.radius * 1.65 + pulse * 0.25) * scale, 0, Math.PI * 2);
      ctx.stroke();

      if (drone.state === 'CHARGING') {
        ctx.strokeStyle = '#4ade80';
        ctx.lineWidth = 4;
        ctx.beginPath();
        ctx.arc(
          ds.x,
          ds.y,
          DOCK.radius * 1.95 * scale,
          -Math.PI * 0.5,
          -Math.PI * 0.5 + (drone.battery / 100) * Math.PI * 2
        );
        ctx.stroke();
      }
    }

    // 1. Flight trail
    if (drone.trail.length > 1) {
      ctx.lineWidth = 2;
      ctx.lineCap = 'round';
      for (let i = 1; i < drone.trail.length; i++) {
        const a = (i / drone.trail.length) * 0.38;
        const p1 = worldToScreen(drone.trail[i - 1].x, drone.trail[i - 1].y);
        const p2 = worldToScreen(drone.trail[i].x, drone.trail[i].y);
        ctx.strokeStyle = drone.state === 'RETURNING'
          ? `rgba(245, 158, 11, ${a})`
          : `rgba(34, 211, 238, ${a})`;
        ctx.beginPath();
        ctx.moveTo(p1.x, p1.y);
        ctx.lineTo(p2.x, p2.y);
        ctx.stroke();
      }
    }

    // 2. Planned A* path (when enabled)
    if (showPlannedPath && drone.path.length > 0 && drone.altitude > 0.2) {
      ctx.save();
      ctx.setLineDash([6, 6]);
      ctx.lineWidth = 1.8;
      ctx.strokeStyle = drone.state === 'RETURNING'
        ? 'rgba(251, 191, 36, 0.78)'
        : 'rgba(56, 189, 248, 0.42)';
      ctx.beginPath();
      const dp = worldToScreen(drone.x, drone.y);
      ctx.moveTo(dp.x, dp.y);
      for (const wp of drone.path) {
        const p = worldToScreen(wp.x, wp.y);
        ctx.lineTo(p.x, p.y);
      }
      ctx.stroke();
      ctx.restore();
    }

    // 3. Camera FOV cone (occluded by walls via raycasting)
    if (drone.altitude > 0.2) {
      const dp = worldToScreen(drone.x, drone.y);
      const coneSteps = 34;
      ctx.save();
      ctx.beginPath();
      ctx.moveTo(dp.x, dp.y);
      for (let i = 0; i <= coneSteps; i++) {
        const a = drone.angle - CAM_HALF_FOV + (i / coneSteps) * CAM_HALF_FOV * 2;
        const d = raycastSegments(drone.x, drone.y, Math.cos(a), Math.sin(a), CAM_RANGE);
        ctx.lineTo(dp.x + Math.cos(a) * d * scale, dp.y + Math.sin(a) * d * scale);
      }
      ctx.closePath();

      const grad = ctx.createRadialGradient(dp.x, dp.y, 4, dp.x, dp.y, CAM_RANGE * scale);
      if (drone.alertActive) {
        grad.addColorStop(0, 'rgba(239, 68, 68, 0.45)');
        grad.addColorStop(1, 'rgba(239, 68, 68, 0.08)');
        ctx.fillStyle = grad;
        ctx.fill();
        ctx.strokeStyle = 'rgba(248, 113, 113, 0.85)';
      } else {
        grad.addColorStop(0, 'rgba(56, 189, 248, 0.28)');
        grad.addColorStop(1, 'rgba(56, 189, 248, 0.03)');
        ctx.fillStyle = grad;
        ctx.fill();
        ctx.strokeStyle = 'rgba(56, 189, 248, 0.45)';
      }
      ctx.lineWidth = 1.4;
      ctx.stroke();
      ctx.restore();
    }

    // 4. Optical Flow landmark lock lines (purple dashed vectors)
    const dp = worldToScreen(drone.x, drone.y);
    ctx.save();
    ctx.setLineDash([3, 4]);
    ctx.lineWidth = 1.1;
    for (const anc of drone.flowAnchors) {
      const ap = worldToScreen(anc.x, anc.y);
      ctx.strokeStyle = 'rgba(167, 139, 250, 0.45)';
      ctx.beginPath();
      ctx.moveTo(dp.x, dp.y);
      ctx.lineTo(ap.x, ap.y);
      ctx.stroke();

      ctx.fillStyle = '#c4b5fd';
      ctx.beginPath();
      ctx.arc(ap.x, ap.y, 3, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();

    // 5. 2D LiDAR rays & distance hit dots
    for (let i = 0; i < LIDAR_COUNT; i++) {
      const r = drone.lidarRays[i];
      const hp = worldToScreen(r.hx, r.hy);
      let rayColor = 'rgba(34, 211, 238, 0.26)';
      let dotColor = 'rgba(34, 211, 238, 0.72)';
      if (r.hit && r.dist < 1.15) {
        rayColor = 'rgba(239, 68, 68, 0.55)';
        dotColor = '#f87171';
      } else if (r.hit && r.dist < 2.0) {
        rayColor = 'rgba(245, 158, 11, 0.42)';
        dotColor = '#fbbf24';
      }
      ctx.strokeStyle = rayColor;
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(dp.x, dp.y);
      ctx.lineTo(hp.x, hp.y);
      ctx.stroke();

      if (r.hit) {
        ctx.fillStyle = dotColor;
        ctx.beginPath();
        ctx.arc(hp.x, hp.y, 2.2, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // 6. Intruder dots
    for (const ent of intruders) {
      const ep = worldToScreen(ent.x, ent.y);
      const rPx = ent.radius * scale;
      const wave = 0.5 + 0.5 * Math.sin(ent.pulse);

      // Halo
      ctx.strokeStyle = ent.detected
        ? `rgba(239, 68, 68, ${0.5 + wave * 0.45})`
        : `rgba(248, 113, 113, ${0.25 + wave * 0.25})`;
      ctx.lineWidth = ent.detected ? 2.5 : 1.5;
      ctx.beginPath();
      ctx.arc(ep.x, ep.y, rPx + (ent.detected ? 10 : 6) + wave * 5, 0, Math.PI * 2);
      ctx.stroke();

      // Target lock reticle when detected
      if (ent.detected) {
        const box = rPx + 11;
        ctx.strokeStyle = '#ff5252';
        ctx.lineWidth = 2;
        ctx.strokeRect(ep.x - box, ep.y - box, box * 2, box * 2);
        ctx.font = `800 ${Math.max(9, scale * 0.24)}px ui-monospace, Consolas, monospace`;
        ctx.fillStyle = '#fecaca';
        ctx.textAlign = 'center';
        ctx.textBaseline = 'bottom';
        ctx.fillText(`DETECTED #${ent.id}`, ep.x, ep.y - box - 4);
      }

      // Direction vector
      const ang = Math.atan2(ent.vy, ent.vx);
      if (!ent.dragging) {
        ctx.strokeStyle = 'rgba(252, 165, 165, 0.7)';
        ctx.lineWidth = 1.6;
        ctx.beginPath();
        ctx.moveTo(ep.x, ep.y);
        ctx.lineTo(ep.x + Math.cos(ang) * (rPx + 8), ep.y + Math.sin(ang) * (rPx + 8));
        ctx.stroke();
      }

      // Main dot
      ctx.fillStyle = ent.dragging ? '#ff8a80' : '#ef4444';
      ctx.beginPath();
      ctx.arc(ep.x, ep.y, rPx, 0, Math.PI * 2);
      ctx.fill();
      ctx.strokeStyle = hoveredIntruder === ent || ent.dragging ? '#fff' : '#fecaca';
      ctx.lineWidth = hoveredIntruder === ent || ent.dragging ? 2.4 : 1.4;
      ctx.stroke();

      // Label inside/below dot
      ctx.font = `700 ${Math.max(8, scale * 0.2)}px ui-monospace, Consolas, monospace`;
      ctx.fillStyle = 'rgba(254, 202, 202, 0.85)';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'top';
      if (!ent.detected) {
        ctx.fillText(`INTRUDER`, ep.x, ep.y + rPx + 4);
      }
    }

    // 7. Quadcopter Drone Body (top-down with shadow & spinning rotors)
    drawDrone(dp.x, dp.y, scale);

    // 8. Canvas Top-Left Minimal HUD Readout
    ctx.fillStyle = 'rgba(9, 14, 23, 0.72)';
    ctx.strokeStyle = 'rgba(31, 48, 74, 0.9)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    if (ctx.roundRect) {
      ctx.roundRect(12, 10, 212, 26, 7);
    } else {
      ctx.rect(12, 10, 212, 26);
    }
    ctx.fill();
    ctx.stroke();
    ctx.font = '700 10.5px ui-monospace, Consolas, monospace';
    ctx.fillStyle = '#93c5fd';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'middle';
    ctx.fillText(`LOCAL SLAM: (${drone.x.toFixed(1)}m, ${drone.y.toFixed(1)}m)`, 22, 23);

    ctx.restore();
  }

  function drawDrone(cx, cy, scale) {
    const altScale = 0.86 + drone.altitude * 0.18;
    const bodyR = Math.max(8, drone.radius * scale * 0.85 * altScale);
    const armLen = bodyR * 1.42;

    // Ground drop shadow
    ctx.fillStyle = `rgba(0, 0, 0, ${0.42 - drone.altitude * 0.12})`;
    ctx.beginPath();
    ctx.ellipse(
      cx + 3 + drone.altitude * 6,
      cy + 3 + drone.altitude * 7,
      armLen * 0.92,
      armLen * 0.78,
      drone.angle,
      0,
      Math.PI * 2
    );
    ctx.fill();

    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(drone.angle);

    // 4 quadcopter arms (X-frame)
    ctx.strokeStyle = '#cbd5e1';
    ctx.lineWidth = Math.max(2.5, bodyR * 0.24);
    ctx.lineCap = 'round';
    const armAngles = [Math.PI * 0.25, Math.PI * 0.75, -Math.PI * 0.75, -Math.PI * 0.25];
    for (const a of armAngles) {
      const rx = Math.cos(a) * armLen;
      const ry = Math.sin(a) * armLen;
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(rx, ry);
      ctx.stroke();

      // Spinning rotor disc
      const rotorR = bodyR * 0.62;
      ctx.fillStyle = drone.altitude > 0.1
        ? 'rgba(148, 163, 184, 0.2)'
        : 'rgba(148, 163, 184, 0.08)';
      ctx.strokeStyle = (a === Math.PI * 0.25 || a === -Math.PI * 0.25)
        ? 'rgba(34, 211, 238, 0.65)'
        : 'rgba(148, 163, 184, 0.5)';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.arc(rx, ry, rotorR, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();

      // Spinning blades
      const bladeA = drone.rotorPhase + a * 3;
      ctx.strokeStyle = 'rgba(226, 232, 240, 0.65)';
      ctx.lineWidth = 1.4;
      ctx.beginPath();
      ctx.moveTo(rx - Math.cos(bladeA) * rotorR * 0.85, ry - Math.sin(bladeA) * rotorR * 0.85);
      ctx.lineTo(rx + Math.cos(bladeA) * rotorR * 0.85, ry + Math.sin(bladeA) * rotorR * 0.85);
      ctx.stroke();
    }

    // Center chassis
    ctx.fillStyle = '#0f172a';
    ctx.strokeStyle = '#94a3b8';
    ctx.lineWidth = 1.6;
    ctx.beginPath();
    ctx.arc(0, 0, bodyR * 0.72, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    // Forward camera gimbal nose indicator
    ctx.fillStyle = drone.alertActive ? '#ef4444' : '#38bdf8';
    ctx.beginPath();
    ctx.moveTo(bodyR * 0.96, 0);
    ctx.lineTo(bodyR * 0.35, -bodyR * 0.36);
    ctx.lineTo(bodyR * 0.35, bodyR * 0.36);
    ctx.closePath();
    ctx.fill();

    // Center status LED
    let ledColor = '#22d3ee';
    if (drone.alertActive) ledColor = '#ef4444';
    else if (drone.state === 'CHARGING') ledColor = '#22c55e';
    else if (drone.state === 'RETURNING' || drone.state === 'LANDING') ledColor = '#f59e0b';
    else if (drone.state === 'MANUAL') ledColor = '#a78bfa';

    ctx.fillStyle = ledColor;
    ctx.beginPath();
    ctx.arc(0, 0, bodyR * 0.28, 0, Math.PI * 2);
    ctx.fill();

    ctx.restore();
  }

  // =========================================================================
  // 14. TELEMETRY & UI SYNC (Throttled lightly for ultra-smooth FPS)
  // =========================================================================
  let lastUiUpdate = 0;
  let frameCounter = 0;
  let fpsTimer = 0;
  let currentFps = 60;

  function syncUi(nowMs) {
    if (nowMs - lastUiUpdate < 90) return;
    lastUiUpdate = nowMs;

    const bat = Math.round(drone.battery);
    ui.batteryText.textContent = `${bat}%`;
    ui.batteryBarFill.style.width = `${drone.battery.toFixed(1)}%`;
    ui.miniBatFill.style.width = `${drone.battery.toFixed(1)}%`;

    let batGrad = 'linear-gradient(90deg, #16a34a, #4ade80)';
    let batColor = '#4ade80';
    if (drone.battery < LOW_BATTERY_THRESHOLD) {
      batGrad = 'linear-gradient(90deg, #b91c1c, #f87171)';
      batColor = '#f87171';
    } else if (drone.battery < 40) {
      batGrad = 'linear-gradient(90deg, #d97706, #fbbf24)';
      batColor = '#fbbf24';
    }
    ui.batteryBarFill.style.background = batGrad;
    ui.batteryText.style.color = batColor;
    ui.miniBatFill.style.background = batColor;

    if (drone.state === 'CHARGING') {
      ui.batterySubText.textContent = 'Dock connected • Fast charging to 100%';
    } else if (drone.state === 'RETURNING' || drone.state === 'LANDING') {
      ui.batterySubText.textContent = 'Returning to Auto-Charging Dock...';
    } else {
      ui.batterySubText.textContent = `Discharge active • Auto-RTH at 20%`;
    }

    // Telemetry
    ui.telPos.textContent = `${drone.x.toFixed(1)}, ${drone.y.toFixed(1)}`;
    ui.telClearance.textContent = `${drone.minClearance.toFixed(2)} m`;
    ui.telZone.textContent = getZoneName(drone.x, drone.y);
    ui.telSensor.textContent = drone.alertActive ? 'ALERT!' : 'CLEAR';
    ui.telSensor.className = `tel-val ${drone.alertActive ? 'tel-alert' : 'tel-ok'}`;

    // State chip & alert visuals
    let chipLabel = drone.state;
    let chipState = drone.state;
    if (drone.alertActive) {
      chipLabel = 'ALERT';
      chipState = 'ALERT';
    } else if (drone.state === 'PATROL') {
      chipLabel = 'PATROLLING';
    } else if (drone.state === 'TAKEOFF') {
      chipLabel = 'LAUNCHING';
    }
    ui.stateChip.textContent = chipLabel;
    ui.stateChip.dataset.state = chipState;

    ui.headerStatusDot.classList.toggle('is-alert', drone.alertActive);
    ui.headerStatusDot.classList.toggle('is-charging', !drone.alertActive && drone.state === 'CHARGING');

    // Alert overlays
    ui.alertVignette.classList.toggle('active', drone.alertActive);
    ui.alertBanner.classList.toggle('active', drone.alertActive);
    if (drone.alertActive) {
      ui.alertBannerZone.textContent = `ZONE: ${drone.alertZone}`;
    }

    // Low battery RTH banner
    const showLowBat = drone.battery < LOW_BATTERY_THRESHOLD && drone.state !== 'CHARGING';
    ui.batteryBanner.classList.toggle('active', showLowBat);
    if (showLowBat) {
      ui.batteryBannerText.textContent =
        drone.state === 'LANDING'
          ? 'LOW BATTERY — LANDING ON CHARGING DOCK'
          : `LOW BATTERY (${bat}%) — RETURNING TO CHARGING DOCK`;
    }

    // RTH button label
    if (drone.state === 'CHARGING') {
      ui.btnReturnCharge.classList.add('is-active');
      ui.rthBtnLabel.textContent = `Charging (${bat}%)`;
    } else if (drone.state === 'RETURNING' && !drone.lowBatTriggered) {
      ui.btnReturnCharge.classList.add('is-active');
      ui.rthBtnLabel.textContent = 'Cancel Return to Charge';
    } else if (drone.state === 'RETURNING' || drone.state === 'LANDING') {
      ui.btnReturnCharge.classList.add('is-active');
      ui.rthBtnLabel.textContent = 'Returning to Dock...';
    } else {
      ui.btnReturnCharge.classList.remove('is-active');
      ui.rthBtnLabel.textContent = 'Return to Charge';
    }

    ui.fpsBadge.textContent = `${currentFps} FPS`;
  }

  // =========================================================================
  // 15. MAIN LOOP
  // =========================================================================
  let lastTime = performance.now();

  function tick(now) {
    const dt = Math.min(0.05, Math.max(0.001, (now - lastTime) / 1000));
    lastTime = now;

    frameCounter++;
    fpsTimer += dt;
    if (fpsTimer >= 0.5) {
      currentFps = Math.round(frameCounter / fpsTimer);
      frameCounter = 0;
      fpsTimer = 0;
    }

    updateDrone(dt);
    updateSensors();
    updateIntrudersAndDetection(dt, now);
    renderFrame(now);
    syncUi(now);

    requestAnimationFrame(tick);
  }

  // Initialize simulator with one roaming intruder & patrol path
  assignPatrolPath();
  spawnIntruder({ x: 14.8, y: 7.3 });
  addLog('GPS-Denied SLAM online (Optical Flow + 2D LiDAR)', 'info');
  addLog('Auto Patrol started — Drag intruder dot to test alert', 'info');

  requestAnimationFrame(tick);
})();
