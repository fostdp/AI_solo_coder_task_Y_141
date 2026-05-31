(() => {
  'use strict';

  const canvas = document.getElementById('scene');
  const ctx = canvas.getContext('2d');
  const W = canvas.width;
  const H = canvas.height;

  // ========== 6DoF 物理引擎实例 ==========
  const { PhysicsSolver6DoF, CONSTANTS } = window.WindShipPhysics || {};
  const solver = new PhysicsSolver6DoF();
  const phys = solver.state;

  // ========== 渲染/UI状态 (与物理解耦) ==========
  const uiState = {
    running: true,
    time: 0,
    dt: 1 / 60,
    shipX: W / 2,
    shipY: H / 2,
    score: 0,
    particles: [],
    wakeTrail: [],
    sailFlutter: 0,
    wavePhase: 0,
    records: [],
    streamlines: [],
    timeSeries: [],
    _tsTimer: 0,
    _tsSampleInterval: 0.5
  };

  // ========== DOM refs ==========
  const $ = (id) => document.getElementById(id);
  const ui = {
    sail: $('sail'), heading: $('heading'), engine: $('engine'),
    windspd: $('windspd'), winddir: $('winddir'),
    valSail: $('val-sail'), valHeading: $('val-heading'), valEngine: $('val-engine'),
    valWindspd: $('val-windspd'), valWinddir: $('val-winddir'),
    hudSpeed: $('hud-speed'), hudHeading: $('hud-heading'), hudSail: $('hud-sail'),
    hudHeel: $('hud-heel'), hudThrust: $('hud-thrust'),
    hudBaseFuel: $('hud-basefuel'), hudRealFuel: $('hud-realfuel'),
    hudFuel: $('hud-fuel'), hudTotal: $('hud-total'), hudScore: $('hud-score'),
    status: $('status-text'),
    pauseBtn: $('pause-btn'), resetBtn: $('reset-btn'),
    saveBtn: $('save-btn'), clearBtn: $('clear-btn'),
    recordsTable: $('records-table').querySelector('tbody')
  };

  // ========== 控制输入 ==========
  const controls = {
    targetHeading: 45,
    targetSail: 0,
    enginePower: 50,
    windSpeed: 15,
    windDir: 90
  };

  // ========== Storage ==========
  const STORAGE_KEY = 'windShipRecords_v2';
  function loadRecords() {
    try {
      const raw = localStorage.getItem(STORAGE_KEY);
      uiState.records = raw ? JSON.parse(raw) : [];
    } catch (e) { uiState.records = []; }
  }
  function saveRecords() {
    try { localStorage.setItem(STORAGE_KEY, JSON.stringify(uiState.records)); } catch (e) {}
  }
  function addRecord(params) {
    uiState.records.unshift(params);
    if (uiState.records.length > 50) uiState.records.pop();
    saveRecords();
  }
  function renderRecords() {
    ui.recordsTable.innerHTML = uiState.records.map(r => `
      <tr>
        <td>${r.time}</td>
        <td>${r.heading}°</td>
        <td>${r.sail}°</td>
        <td>${r.heel}°</td>
        <td>${r.wind}kn</td>
        <td>${r.baselineFuel.toFixed(1)}</td>
        <td>${r.actualFuel.toFixed(1)}</td>
        <td>${r.savingsPct.toFixed(1)}%</td>
        <td>${r.total.toFixed(1)}</td>
      </tr>
    `).join('');
  }

  // ========== 物理同步 ==========
  function syncPhysicsState() {
    phys.enginePower = controls.enginePower;
    phys.windSpeed = controls.windSpeed;
    phys.windDir = controls.windDir;
  }

  // ========== 时间序列采样 ==========
  function sampleTimeSeries(dt) {
    uiState._tsTimer += dt;
    if (uiState._tsTimer >= uiState._tsSampleInterval) {
      uiState._tsTimer = 0;
      const savingsPct = phys.baselineFuelRate > 0
        ? (phys.fuelSavingsRate / phys.baselineFuelRate) * 100 : 0;
      uiState.timeSeries.push({
        t: +uiState.time.toFixed(2),
        thrust: +phys.sailFx.toFixed(2),
        savingsPct: +savingsPct.toFixed(2),
        heel: +phys.heelDeg.toFixed(2),
        speed: +phys.speedKnots.toFixed(2)
      });
      if (uiState.timeSeries.length > 240) uiState.timeSeries.shift();
    }
  }

  // ========== 帆面流线粒子初始化 ==========
  function initStreamlines() {
    uiState.streamlines = [];
    const count = 14;
    for (let i = 0; i < count; i++) {
      uiState.streamlines.push({
        u: Math.random(),
        v: (Math.random() - 0.5) * 0.8,
        speed: 0.015 + Math.random() * 0.02,
        seed: Math.random() * 1000
      });
    }
  }

  // ========== 粒子系统 ==========
  function initParticles() {
    uiState.particles = [];
    for (let i = 0; i < 120; i++) {
      uiState.particles.push({
        x: Math.random() * W,
        y: Math.random() * H,
        life: Math.random() * 1,
        speed: 0.5 + Math.random() * 1.5
      });
    }
  }

  function updateParticles(dt) {
    const windRad = (controls.windDir) * Math.PI / 180;
    const wx = Math.sin(windRad);
    const wy = -Math.cos(windRad);
    const speed = Math.max(0.3, controls.windSpeed * 0.25);
    for (const p of uiState.particles) {
      p.x += wx * speed * p.speed * 60 * dt;
      p.y += wy * speed * p.speed * 60 * dt;
      p.life += dt * 0.6;
      if (p.x < -10) p.x = W + 10;
      if (p.x > W + 10) p.x = -10;
      if (p.y < -10) p.y = H + 10;
      if (p.y > H + 10) p.y = -10;
      if (p.life > 1) p.life = 0;
    }

    uiState.wavePhase += dt * phys.speedKnots * 0.3;
    uiState.sailFlutter = Math.sin(uiState.time * 4) * 0.05 * Math.min(1, controls.windSpeed / 20);

    // Wake trail
    const rad = phys.headingDeg * Math.PI / 180;
    const tailX = uiState.shipX - Math.sin(rad) * 60;
    const tailY = uiState.shipY + Math.cos(rad) * 60;
    uiState.wakeTrail.push({ x: tailX, y: tailY, t: uiState.time });
    if (uiState.wakeTrail.length > 60) uiState.wakeTrail.shift();
  }

  // ========== 渲染 ==========
  function drawBackground() {
    const grad = ctx.createLinearGradient(0, 0, 0, H);
    grad.addColorStop(0, '#0a3560');
    grad.addColorStop(0.5, '#062747');
    grad.addColorStop(1, '#02162a');
    ctx.fillStyle = grad;
    ctx.fillRect(0, 0, W, H);

    ctx.strokeStyle = 'rgba(100,180,230,0.25)';
    ctx.lineWidth = 1;
    ctx.beginPath();
    ctx.moveTo(0, H * 0.4);
    ctx.lineTo(W, H * 0.4);
    ctx.stroke();

    ctx.strokeStyle = 'rgba(120,200,240,0.08)';
    ctx.lineWidth = 1;
    for (let i = 0; i < 20; i++) {
      const y = H * 0.45 + i * 18 + Math.sin(uiState.wavePhase + i) * 3;
      ctx.beginPath();
      for (let x = 0; x <= W; x += 20) {
        const yy = y + Math.sin(x * 0.02 + uiState.wavePhase + i * 0.5) * 2;
        if (x === 0) ctx.moveTo(x, yy); else ctx.lineTo(x, yy);
      }
      ctx.stroke();
    }
  }

  function drawWindParticles() {
    const windRad = controls.windDir * Math.PI / 180;
    ctx.save();
    for (const p of uiState.particles) {
      const alpha = 0.15 + p.life * 0.4;
      ctx.strokeStyle = `rgba(180,230,255,${alpha})`;
      ctx.lineWidth = 1;
      const len = 8 + p.speed * 8;
      const x2 = p.x + Math.sin(windRad) * len;
      const y2 = p.y - Math.cos(windRad) * len;
      ctx.beginPath();
      ctx.moveTo(p.x, p.y);
      ctx.lineTo(x2, y2);
      ctx.stroke();
    }
    ctx.restore();
  }

  function drawCompass() {
    const cx = W - 70, cy = 70, r = 42;
    ctx.save();
    ctx.translate(cx, cy);
    ctx.fillStyle = 'rgba(10,30,50,0.75)';
    ctx.strokeStyle = '#3bd4ff';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.arc(0, 0, r, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    ctx.strokeStyle = 'rgba(200,230,255,0.5)';
    ctx.lineWidth = 1;
    for (let i = 0; i < 12; i++) {
      const a = (i * 30) * Math.PI / 180;
      const r1 = r - 4, r2 = r - (i % 3 === 0 ? 10 : 7);
      ctx.beginPath();
      ctx.moveTo(Math.sin(a) * r1, -Math.cos(a) * r1);
      ctx.lineTo(Math.sin(a) * r2, -Math.cos(a) * r2);
      ctx.stroke();
    }
    ctx.fillStyle = '#ffd166';
    ctx.font = 'bold 12px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText('N', 0, -r + 14);

    const hRad = phys.headingDeg * Math.PI / 180;
    ctx.strokeStyle = '#ef4444';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(Math.sin(hRad) * (r - 8), -Math.cos(hRad) * (r - 8));
    ctx.stroke();

    const wRad = controls.windDir * Math.PI / 180;
    ctx.strokeStyle = '#3bd4ff';
    ctx.lineWidth = 2;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(0, 0);
    ctx.lineTo(Math.sin(wRad) * (r - 14), -Math.cos(wRad) * (r - 14));
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.restore();
  }

  function drawWake() {
    if (phys.speedKnots < 0.5) return;
    ctx.save();
    for (let i = 0; i < uiState.wakeTrail.length; i++) {
      const w = uiState.wakeTrail[i];
      const age = (uiState.time - w.t);
      if (age > 2) continue;
      const alpha = Math.max(0, 0.4 - age * 0.2);
      ctx.fillStyle = `rgba(180,230,255,${alpha})`;
      const size = 4 + age * 6;
      ctx.beginPath();
      ctx.ellipse(w.x, w.y, size, size * 0.3, 0, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();
  }

  // ========== 帆面流线动画 ==========
  function drawSailStreamlines(sailAngleRad) {
    if (controls.windSpeed < 3) return;

    const sailHeight = 76;
    const sailWidth = 42;
    const stalled = phys.sailStalled;
    const flowDir = Math.sign(phys.sailAlpha) || 1;

    ctx.save();

    for (const sl of uiState.streamlines) {
      sl.u += sl.speed * (0.5 + Math.abs(phys.sailFx) / 150);
      if (sl.u > 1) {
        sl.u = 0;
        sl.v = (Math.random() - 0.5) * 0.8;
      }

      const t = sl.u;
      const flutter = Math.sin(uiState.time * 3 + sl.seed) * 1.5 * Math.min(1, controls.windSpeed / 20);

      const baseX = t * sailWidth;
      const bulge = Math.sin(t * Math.PI) * sailWidth * 0.25;
      const localX = baseX + bulge + flutter * 0.5;
      const localY = (sl.v * (1 - t * 0.3)) * sailHeight * 0.5;

      const wobble = stalled ? Math.sin(uiState.time * 8 + sl.seed * 3) * 6 : 0;
      const finalY = localY + wobble;

      const segCount = 3;
      const segAlpha = stalled ? 0.35 : 0.55;
      const hue = stalled ? 0 : 200;
      const sat = stalled ? 70 : 65;
      const light = stalled ? 55 : 65;

      for (let s = 0; s < segCount; s++) {
        const tt = t - s * 0.03;
        if (tt < 0) continue;
        const bx = tt * sailWidth + Math.sin(tt * Math.PI) * sailWidth * 0.25 + flutter * 0.3;
        const by = (sl.v * (1 - tt * 0.3)) * sailHeight * 0.5 + (stalled ? Math.sin(uiState.time * 8 + sl.seed * 3 + s) * 3 : 0);
        const alpha = segAlpha * (1 - s / segCount);
        ctx.fillStyle = `hsla(${hue}, ${sat}%, ${light}%, ${alpha})`;
        const dotSize = 1.8 + (1 - s / segCount) * 1.5;
        ctx.beginPath();
        ctx.arc(bx, by, dotSize, 0, Math.PI * 2);
        ctx.fill();
      }

      if (stalled && t > 0.3 && t < 0.7 && Math.random() > 0.85) {
        ctx.fillStyle = 'rgba(239,68,68,0.5)';
        ctx.beginPath();
        ctx.arc(localX + flowDir * 5, finalY + (Math.random() - 0.5) * 20, 2.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    ctx.restore();
  }

  function drawShip() {
    ctx.save();
    ctx.translate(uiState.shipX, uiState.shipY);
    const rad = phys.headingDeg * Math.PI / 180;
    ctx.rotate(rad);
    const heelRad = phys.heelDeg * Math.PI / 180;
    ctx.rotate(heelRad * 0.3);

    ctx.fillStyle = 'rgba(0,0,0,0.3)';
    ctx.beginPath();
    ctx.ellipse(4, 8, 70, 18, 0, 0, Math.PI * 2);
    ctx.fill();

    const hullGrad = ctx.createLinearGradient(0, -15, 0, 15);
    hullGrad.addColorStop(0, '#e8edf2');
    hullGrad.addColorStop(0.5, '#b5c2d1');
    hullGrad.addColorStop(1, '#3a4a5c');
    ctx.fillStyle = hullGrad;
    ctx.strokeStyle = '#1b2a3c';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.moveTo(70, 0);
    ctx.quadraticCurveTo(60, -14, 20, -15);
    ctx.lineTo(-55, -14);
    ctx.quadraticCurveTo(-62, 0, -55, 14);
    ctx.lineTo(20, 15);
    ctx.quadraticCurveTo(60, 14, 70, 0);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    ctx.strokeStyle = '#c43e3e';
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-50, -10);
    ctx.lineTo(55, -10);
    ctx.stroke();

    ctx.fillStyle = '#d9dee5';
    ctx.strokeStyle = '#1b2a3c';
    ctx.lineWidth = 1;
    ctx.fillRect(-35, -10, 28, 20);
    ctx.strokeRect(-35, -10, 28, 20);
    ctx.fillStyle = '#2a4560';
    for (let i = 0; i < 4; i++) {
      ctx.fillRect(-32 + i * 7, -8, 4, 4);
      ctx.fillRect(-32 + i * 7, 2, 4, 4);
    }

    ctx.fillStyle = '#8b5a2b';
    ctx.fillRect(-10, -18, 10, 10);
    ctx.strokeRect(-10, -18, 10, 10);

    ctx.strokeStyle = '#2a2a2a';
    ctx.lineWidth = 3;
    ctx.beginPath();
    ctx.moveTo(15, -8);
    ctx.lineTo(15, -80);
    ctx.stroke();
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(-25, -40);
    ctx.lineTo(55, -40);
    ctx.stroke();

    const sailAngle = (phys.sailAngle + uiState.sailFlutter * 15) * Math.PI / 180;
    ctx.save();
    ctx.translate(15, -40);
    ctx.rotate(sailAngle);

    const sailGrad = ctx.createLinearGradient(0, -30, 0, 30);
    sailGrad.addColorStop(0, '#fff5e1');
    sailGrad.addColorStop(1, '#f0d8a8');
    ctx.fillStyle = sailGrad;
    ctx.strokeStyle = '#8a6a3a';
    ctx.lineWidth = 1.2;
    ctx.beginPath();
    ctx.moveTo(0, -38);
    ctx.quadraticCurveTo(35 + Math.sin(uiState.time * 3) * 2, -20, 42, 0);
    ctx.quadraticCurveTo(35, 20, 0, 38);
    ctx.lineTo(0, -38);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();

    ctx.strokeStyle = 'rgba(138,106,58,0.5)';
    ctx.lineWidth = 0.6;
    for (let i = -30; i <= 30; i += 12) {
      ctx.beginPath();
      ctx.moveTo(0, i);
      const bx = 40 * (1 - Math.abs(i) / 40);
      ctx.lineTo(bx, i);
      ctx.stroke();
    }

    if (controls.windSpeed > 2) {
      const thrustSign = Math.sign(phys.sailFx) || 1;
      const alpha = phys.sailStalled ? 0.2 : 0.4 + 0.4 * Math.min(1, Math.abs(phys.sailFx) / 100);
      const color = phys.sailStalled ? 'rgba(239,68,68,' : 'rgba(59,212,255,';
      ctx.fillStyle = color + alpha + ')';
      ctx.beginPath();
      ctx.arc(20, -10 + thrustSign * 5, 3, 0, Math.PI * 2);
      ctx.fill();
    }
    ctx.restore();

    if (phys.speedKnots > 0.5) {
      ctx.strokeStyle = 'rgba(255,255,255,0.5)';
      ctx.lineWidth = 1.5;
      ctx.beginPath();
      const bamp = Math.min(8, phys.speedKnots * 0.3);
      ctx.moveTo(68, -3);
      ctx.quadraticCurveTo(82, -bamp, 90, -bamp * 0.5);
      ctx.moveTo(68, 3);
      ctx.quadraticCurveTo(82, bamp, 90, bamp * 0.5);
      ctx.stroke();
    }

    ctx.restore();
  }

  function drawWindArrow() {
    const cx = W - 70, cy = 170;
    ctx.save();
    ctx.translate(cx, cy);
    ctx.fillStyle = 'rgba(10,30,50,0.75)';
    ctx.strokeStyle = '#3bd4ff';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.arc(0, 0, 32, 0, Math.PI * 2);
    ctx.fill();
    ctx.stroke();

    const wRad = controls.windDir * Math.PI / 180;
    const toRad = wRad + Math.PI;
    ctx.strokeStyle = '#3bd4ff';
    ctx.fillStyle = '#3bd4ff';
    ctx.lineWidth = 2;
    const len = 22;
    const hx = Math.sin(toRad) * len;
    const hy = -Math.cos(toRad) * len;
    ctx.beginPath();
    ctx.moveTo(-hx * 0.5, -hy * 0.5);
    ctx.lineTo(hx, hy);
    ctx.stroke();
    ctx.beginPath();
    const ah = 5;
    const perpX = Math.cos(toRad) * ah;
    const perpY = Math.sin(toRad) * ah;
    ctx.moveTo(hx, hy);
    ctx.lineTo(hx - Math.sin(toRad) * ah + perpX, hy + Math.cos(toRad) * ah - perpY);
    ctx.lineTo(hx - Math.sin(toRad) * ah - perpX, hy + Math.cos(toRad) * ah + perpY);
    ctx.closePath();
    ctx.fill();

    ctx.fillStyle = '#e6f1ff';
    ctx.font = '11px sans-serif';
    ctx.textAlign = 'center';
    ctx.fillText(`${controls.windSpeed}kn @ ${controls.windDir}°`, 0, 48);
    ctx.restore();
  }

  function drawThrustBar() {
    const x = 20, y = H - 50, w = 280, h = 26;
    ctx.save();
    ctx.fillStyle = 'rgba(6,20,36,0.85)';
    ctx.strokeStyle = '#1f4a6d';
    ctx.lineWidth = 1;
    ctx.fillRect(x, y, w, h);
    ctx.strokeRect(x, y, w, h);

    const mid = x + w / 2;
    ctx.strokeStyle = 'rgba(200,230,255,0.4)';
    ctx.beginPath();
    ctx.moveTo(mid, y); ctx.lineTo(mid, y + h);
    ctx.stroke();

    const thrustRatio = Math.max(-1, Math.min(1, phys.sailFx / 100));
    if (thrustRatio > 0) {
      ctx.fillStyle = phys.sailStalled ? '#ff9f43' : '#4ade80';
      ctx.fillRect(mid, y + 3, (w / 2 - 3) * thrustRatio, h - 6);
    } else if (thrustRatio < 0) {
      ctx.fillStyle = '#ef4444';
      const bw = (w / 2 - 3) * -thrustRatio;
      ctx.fillRect(mid - bw, y + 3, bw, h - 6);
    }

    ctx.fillStyle = phys.sailStalled ? '#ff9f43' : '#ffd166';
    ctx.font = 'bold 11px sans-serif';
    ctx.textAlign = 'left';
    const stallText = phys.sailStalled ? ' [失速]' : '';
    ctx.fillText(`帆推力: ${phys.sailFx.toFixed(1)} kN${stallText}`, x + 6, y - 4);
    ctx.textAlign = 'right';
    ctx.fillStyle = '#9bb0c8';
    ctx.fillText('-100', x + 4, y + h + 14);
    ctx.fillText('+100', x + w - 4, y + h + 14);
    ctx.restore();
  }

  function drawHeelIndicator() {
    const x = 320, y = H - 50, w = 220, h = 26;
    ctx.save();
    ctx.fillStyle = 'rgba(6,20,36,0.85)';
    ctx.strokeStyle = '#1f4a6d';
    ctx.lineWidth = 1;
    ctx.fillRect(x, y, w, h);
    ctx.strokeRect(x, y, w, h);

    const mid = x + w / 2;
    ctx.strokeStyle = 'rgba(200,230,255,0.4)';
    ctx.beginPath();
    ctx.moveTo(mid, y); ctx.lineTo(mid, y + h);
    ctx.stroke();

    const heelRatio = Math.max(-1, Math.min(1, phys.heelDeg / CONSTANTS.HEEL_ANGLE_MAX));
    if (heelRatio > 0) {
      ctx.fillStyle = '#ff9f43';
      ctx.fillRect(mid, y + 3, (w / 2 - 3) * heelRatio, h - 6);
    } else if (heelRatio < 0) {
      ctx.fillStyle = '#ff6b6b';
      const bw = (w / 2 - 3) * -heelRatio;
      ctx.fillRect(mid - bw, y + 3, bw, h - 6);
    }

    ctx.fillStyle = 'rgba(239,68,68,0.25)';
    const dangerW = (w / 2 - 3) * 0.6;
    ctx.fillRect(x + 3, y + 3, dangerW, h - 6);
    ctx.fillRect(x + w - 3 - dangerW, y + 3, dangerW, h - 6);

    ctx.fillStyle = '#ffd166';
    ctx.font = 'bold 11px sans-serif';
    ctx.textAlign = 'left';
    ctx.fillText(`横倾角: ${phys.heelDeg.toFixed(1)}°`, x + 6, y - 4);
    ctx.textAlign = 'right';
    ctx.fillStyle = '#9bb0c8';
    ctx.fillText(`-${CONSTANTS.HEEL_ANGLE_MAX}`, x + 4, y + h + 14);
    ctx.fillText(`+${CONSTANTS.HEEL_ANGLE_MAX}`, x + w - 4, y + h + 14);
    ctx.restore();
  }

  function render() {
    drawBackground();
    drawWindParticles();
    drawWake();
    drawShip();
    drawCompass();
    drawWindArrow();
    drawThrustBar();
    drawHeelIndicator();
  }

  // ========== HUD 更新 ==========
  function updateHUD() {
    ui.hudSpeed.textContent = phys.speedKnots.toFixed(1) + ' kn';
    ui.hudHeading.textContent = Math.round(phys.headingDeg) + '°';
    ui.hudSail.textContent = Math.round(phys.sailAngle) + '°';
    ui.hudHeel.textContent = phys.heelDeg.toFixed(1) + '°';
    ui.hudThrust.textContent = phys.sailFx.toFixed(1) + ' kN';
    ui.hudBaseFuel.textContent = phys.baselineFuelRate.toFixed(1) + ' L/h';
    ui.hudRealFuel.textContent = phys.actualFuelRate.toFixed(1) + ' L/h';
    const fuelRatePct = phys.baselineFuelRate > 0
      ? (phys.fuelSavingsRate / phys.baselineFuelRate) * 100
      : 0;
    ui.hudFuel.textContent = fuelRatePct.toFixed(1) + '%';
    ui.hudTotal.textContent = phys.totalFuelSaved.toFixed(1) + ' L';
    ui.hudScore.textContent = Math.round(uiState.score);

    ui.valSail.textContent = Math.round(controls.targetSail) + '°';
    ui.valHeading.textContent = Math.round(controls.targetHeading) + '°';
    ui.valEngine.textContent = controls.enginePower + '%';
    ui.valWindspd.textContent = controls.windSpeed;
    ui.valWinddir.textContent = controls.windDir + '°';
  }

  // ========== 事件绑定 ==========
  function bindControls() {
    ui.sail.addEventListener('input', (e) => { controls.targetSail = parseFloat(e.target.value); });
    ui.heading.addEventListener('input', (e) => { controls.targetHeading = parseFloat(e.target.value); });
    ui.engine.addEventListener('input', (e) => { controls.enginePower = parseFloat(e.target.value); });
    ui.windspd.addEventListener('input', (e) => { controls.windSpeed = parseFloat(e.target.value); });
    ui.winddir.addEventListener('input', (e) => { controls.windDir = parseFloat(e.target.value); });

    ui.pauseBtn.addEventListener('click', () => {
      uiState.running = !uiState.running;
      ui.pauseBtn.textContent = uiState.running ? '暂停' : '继续';
      ui.status.textContent = uiState.running ? '航行中' : '已暂停';
    });

    ui.resetBtn.addEventListener('click', () => {
      phys.u = 0;
      phys.v = 0;
      phys.r = 0;
      phys.p = 0;
      phys.psi = controls.targetHeading;
      phys.phi = 0;
      phys.totalFuelSaved = 0;
      phys.sailAngle = controls.targetSail;
      uiState.score = 0;
      uiState.wakeTrail = [];
      ui.status.textContent = '已重置';
    });

    ui.saveBtn.addEventListener('click', () => {
      const now = new Date();
      const t = now.toLocaleTimeString('zh-CN', { hour12: false });
      const savingsPct = phys.baselineFuelRate > 0
        ? (phys.fuelSavingsRate / phys.baselineFuelRate) * 100
        : 0;
      addRecord({
        time: t,
        heading: Math.round(phys.headingDeg),
        sail: Math.round(phys.sailAngle),
        heel: Math.round(phys.heelDeg),
        wind: controls.windSpeed,
        baselineFuel: +phys.baselineFuelRate.toFixed(1),
        actualFuel: +phys.actualFuelRate.toFixed(1),
        savingsPct: +savingsPct.toFixed(2),
        total: +phys.totalFuelSaved.toFixed(1)
      });
      renderRecords();
      ui.status.textContent = '记录已保存 ✓';
    });

    ui.clearBtn.addEventListener('click', () => {
      uiState.records = [];
      saveRecords();
      renderRecords();
      ui.status.textContent = '记录已清空';
    });

    window.addEventListener('keydown', (e) => {
      if (e.target.tagName === 'INPUT') return;
      switch (e.key.toLowerCase()) {
        case 'a': controls.targetSail = Math.max(-90, controls.targetSail - 2); ui.sail.value = controls.targetSail; break;
        case 'd': controls.targetSail = Math.min(90, controls.targetSail + 2); ui.sail.value = controls.targetSail; break;
        case 'q': controls.targetHeading = ((controls.targetHeading - 3) % 360 + 360) % 360; ui.heading.value = controls.targetHeading; break;
        case 'e': controls.targetHeading = ((controls.targetHeading + 3) % 360 + 360) % 360; ui.heading.value = controls.targetHeading; break;
        case 'w': controls.enginePower = Math.min(100, controls.enginePower + 5); ui.engine.value = controls.enginePower; break;
        case 's': controls.enginePower = Math.max(0, controls.enginePower - 5); ui.engine.value = controls.enginePower; break;
        case ' ':
          ui.pauseBtn.click();
          e.preventDefault();
          break;
      }
    });
  }

  // ========== 主循环 ==========
  let lastT = performance.now();
  function loop(now) {
    const dt = Math.min(0.05, (now - lastT) / 1000);
    lastT = now;

    if (uiState.running) {
      uiState.time += dt;
      syncPhysicsState();
      solver.update(dt, controls.targetHeading, controls.targetSail);
      updateParticles(dt);
      uiState.score += phys.fuelSavingsRate * dt * 0.1;

      // 视觉平滑移动
      const rad = phys.headingDeg * Math.PI / 180;
      const driftSpd = phys.speedKnots * 0.5;
      uiState.shipX += Math.sin(rad) * driftSpd * dt * 10;
      uiState.shipY -= Math.cos(rad) * driftSpd * dt * 10;
      const cx = W / 2, cy = H / 2;
      uiState.shipX += (cx - uiState.shipX) * Math.min(1, 0.3 * dt);
      uiState.shipY += (cy - uiState.shipY) * Math.min(1, 0.3 * dt);
    }

    render();
    updateHUD();
    requestAnimationFrame(loop);
  }

  // ========== 初始化 ==========
  function init() {
    loadRecords();
    renderRecords();
    initParticles();
    bindControls();
    ui.status.textContent = '航行中 [6DoF引擎]';
    requestAnimationFrame((t) => { lastT = t; loop(t); });
  }

  init();
})();
