(function () {
  'use strict';
  const A = window.PIDAnalysis, F = window.PIDField;
  const $ = (id) => document.getElementById(id);
  const COLORS = { GOOD: '#3fb950', OVERSHOOT: '#f85149', UNDERSHOOT: '#d29922', OSCILLATING: '#bc8cff', CHAINED: '#8b949e' };
  const GAP = '#9aa4b2';
  const nice = A.nice;

  const state = {
    text: '', runs: [], runIndex: -1, analyses: [], recs: null, sel: -1, t: 0,
    view: { cx: 0, cy: 0, span: 150 }, playing: false, liveSource: null, following: true, manualCfg: null,
    mode: 'analyze',
  };
  const P = () => window.PIDPlanner;

  // ------------------------------------------------------------------ settings
  const num = (id, d) => { const v = parseFloat($(id).value); return Number.isFinite(v) ? v : d; };
  const tol = () => ({ lin: Math.max(0.05, num('tolLin', 0.5)), ang: Math.max(0.1, num('tolAng', 1)) });
  const startPose = () => ({ x: num('startX', 0), y: num('startY', 0), h: num('startH', 0) });
  const LABELS = { kP: 'kP', kI: 'kI', kD: 'kD', windup: 'anti windup', smallError: 'small error', smallTimeout: 'small timeout (ms)',
    largeError: 'large error', largeTimeout: 'large timeout (ms)', slew: 'slew' };

  function buildGainInputs() {
    const box = $('gainsInputs');
    box.innerHTML = '';
    const cfg = currentCfg();
    for (const kind of ['lin', 'ang']) {
      const h = document.createElement('div');
      h.className = 'hint';
      h.style.margin = kind === 'lin' ? '0 0 2px' : '8px 0 2px';
      h.textContent = kind === 'lin' ? 'linearController' : 'angularController';
      box.appendChild(h);
      for (const k of ['kP', 'kI', 'kD', 'windup', 'smallError', 'largeError']) {
        const l = document.createElement('label');
        l.innerHTML = `${LABELS[k]} <input type="number" step="any" data-kind="${kind}" data-k="${k}" value="${cfg[kind][k]}">`;
        box.appendChild(l);
      }
    }
    box.querySelectorAll('input').forEach((inp) => inp.addEventListener('change', () => {
      const c = JSON.parse(JSON.stringify(currentCfg()));
      const v = parseFloat(inp.value);
      if (Number.isFinite(v)) c[inp.dataset.kind][inp.dataset.k] = v;
      state.manualCfg = c;
      const run = curRun();
      if (run) run.cfg = c;
      reanalyse();
    }));
  }
  function currentCfg() {
    const run = curRun();
    if (run && run.cfgFromRobot && !state.manualCfg) return run.cfg;
    return state.manualCfg || (run ? run.cfg : A.DEFAULT_CFG);
  }

  // ------------------------------------------------------------------ data loading
  function setStatus(msg, live) { $('status').textContent = msg; $('status').classList.toggle('live', !!live); }

  function loadText(text, source) {
    state.text = text;
    state.runs = A.parseLog(text);
    state.runIndex = state.runs.length - 1;
    state.sel = -1;
    state.manualCfg = null;
    refreshRunSelect();
    reanalyse(true);
    const run = curRun();
    setStatus(run ? `${source}: ${state.runs.length} run(s), ${run.samples.length} samples, ${run.motions.length} motions`
      : `${source}: no PID log lines found (lines should start with @T / @M — did the robot call chassis.startPidLog()?)`);
  }

  function refreshRunSelect() {
    const sel = $('runSel');
    sel.innerHTML = '';
    state.runs.forEach((r, i) => {
      const o = document.createElement('option');
      o.value = i;
      const dur = r.samples.length ? (r.samples[r.samples.length - 1].t - r.samples[0].t) / 1000 : 0;
      o.textContent = `#${i + 1} · ${r.motions.length} motions · ${dur.toFixed(1)} s`;
      sel.appendChild(o);
    });
    sel.value = state.runIndex;
    sel.disabled = state.runs.length < 2;
  }

  const curRun = () => state.runs[state.runIndex] || null;

  function reanalyse(resetView) {
    const run = curRun();
    if (run && state.manualCfg && !run.cfgFromRobot) run.cfg = state.manualCfg;
    state.analyses = run ? A.analyzeRun(run, tol()) : [];
    state.recs = run ? A.recommend(run, state.analyses, tol()) : null;
    if (run && run.samples.length) {
      const s = $('scrub');
      s.min = run.samples[0].t;
      s.max = run.samples[run.samples.length - 1].t;
      if (resetView || state.following) state.t = +s.max;
      s.value = state.t;
    }
    if (resetView) fitView();
    $('gainsSrc').textContent = run && run.cfgFromRobot ? '(from robot)' : '(edit to match main.cpp)';
    buildGainInputs();
    renderSummary();
    renderRecs();
    renderMotions();
    renderDetail();
    setTime(state.t);
  }

  // ------------------------------------------------------------------ coordinates
  function toField(x, y) {
    const p = startPose(), r = (p.h * Math.PI) / 180;
    return [p.x + x * Math.cos(r) + y * Math.sin(r), p.y - x * Math.sin(r) + y * Math.cos(r)];
  }
  const toFieldHeading = (h) => h + startPose().h;

  // ------------------------------------------------------------------ field drawing
  const canvas = $('field'), ctx = canvas.getContext('2d');
  let scale = 1, W = 0, H = 0;

  function fitView() {
    const run = curRun();
    if (!run || !run.samples.length) { state.view = { cx: 0, cy: 0, span: 150 }; return; }
    state.view = { cx: 0, cy: 0, span: 150 };
  }
  function zoomToMotion() {
    const a = state.analyses[state.sel];
    if (!a || !a.samples.length) return;
    let pts = a.samples.map((s) => toField(s.x, s.y));
    if (a.kind === 'lin') pts.push(toField(a.motion.tx, a.motion.ty));
    const xs = pts.map((p) => p[0]), ys = pts.map((p) => p[1]);
    const minX = Math.min(...xs), maxX = Math.max(...xs), minY = Math.min(...ys), maxY = Math.max(...ys);
    const span = Math.max(maxX - minX, maxY - minY, a.kind === 'ang' ? 0 : 6) + (a.kind === 'ang' ? 70 : 24);
    state.view = { cx: (minX + maxX) / 2, cy: (minY + maxY) / 2, span };
    draw();
  }

  function resize() {
    const r = canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    W = r.width; H = r.height;
    canvas.width = Math.round(W * dpr); canvas.height = Math.round(H * dpr);
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    draw();
    drawChart();
  }

  function worldTransform() {
    scale = Math.min(W, H) / state.view.span;
    ctx.translate(W / 2, H / 2);
    ctx.scale(scale, -scale);
    ctx.translate(-state.view.cx, -state.view.cy);
  }
  const screenFromWorld = (x, y) => [W / 2 + (x - state.view.cx) * scale, H / 2 - (y - state.view.cy) * scale];
  const worldFromScreen = (sx, sy) => [state.view.cx + (sx - W / 2) / scale, state.view.cy - (sy - H / 2) / scale];

  function draw() {
    if (!W) return;
    const dpr = window.devicePixelRatio || 1;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = '#0b0e13';
    ctx.fillRect(0, 0, W, H);
    ctx.save();
    worldTransform();
    F.drawField(ctx, $('bgSel').value, scale);
    const run = curRun();
    if (state.mode === 'plan') {
      if (run && $('planOverlay').checked) { ctx.globalAlpha = 0.45; drawRun(run, true); ctx.globalAlpha = 1; }
      P().drawWorld(ctx, scale);
      if (state.placing) drawStartGhost();
      ctx.restore();
      if (state.placing) drawLabels(); else P().drawScreen(ctx);
      drawHover();
      return;
    }
    if (run) drawRun(run);
    if (state.placing) drawStartGhost();
    ctx.restore();
    if (run || state.placing) drawLabels(run);
    drawHover();
  }

  // ---- hover readout: the coordinates to type into your auton to drive to the spot under the mouse
  function codeFrameInfo() {
    // field coordinates if the auton uses setPose(); otherwise (0,0) = the robot's start spot
    if (state.mode === 'plan' && P().usesFieldCoords()) return { field: true, toCode: (x, y) => [x, y], h0: 0 };
    const p = startPose(), r = (p.h * Math.PI) / 180, c = Math.cos(r), s = Math.sin(r);
    return { field: false, toCode: (x, y) => { const dx = x - p.x, dy = y - p.y; return [dx * c - dy * s, dx * s + dy * c]; }, h0: p.h };
  }
  function robotPoseNow() {
    if (state.mode === 'plan') return P().currentPose();
    const run = curRun(), s = run && A.sampleAt(run.samples, state.t);
    if (s) { const [x, y] = toField(s.x, s.y); return { x, y, h: toFieldHeading(s.th) }; }
    return startPose();
  }
  function hoverInfo() {
    const hv = state.hover;
    const f = codeFrameInfo();
    const [cx, cy] = f.toCode(hv.wx, hv.wy).map((v) => Math.round(v * 2) / 2 + 0); // nearest ½"
    const rp = robotPoseNow();
    const dist = Math.hypot(hv.wx - rp.x, hv.wy - rp.y);
    let face = (Math.atan2(hv.wx - rp.x, hv.wy - rp.y) * 180) / Math.PI - f.h0;
    face = Math.round((((face + 180) % 360 + 360) % 360 - 180) * 10) / 10;
    return { cx, cy, face, dist, field: f.field };
  }
  function drawHover() {
    const hv = state.hover;
    if (!hv || state.placing || drag) return;
    if (Math.abs(hv.wx) > 72 || Math.abs(hv.wy) > 72) return; // off the field
    const { cx, cy, face, dist, field } = hoverInfo();
    const { sx, sy } = hv;
    ctx.save();
    ctx.strokeStyle = 'rgba(255,255,255,0.85)'; ctx.lineWidth = 1;
    ctx.beginPath(); ctx.moveTo(sx - 9, sy); ctx.lineTo(sx - 3, sy); ctx.moveTo(sx + 3, sy); ctx.lineTo(sx + 9, sy);
    ctx.moveTo(sx, sy - 9); ctx.lineTo(sx, sy - 3); ctx.moveTo(sx, sy + 3); ctx.lineTo(sx, sy + 9); ctx.stroke();
    const lines = [
      [`x ${cx}   y ${cy}`, '#ffffff', '700 13px'],
      [`moveToPoint(${cx}, ${cy}, …)`, '#58a6ff', '12px'],
      [`face it: turnToHeading(${face}, …) · ${Math.round(dist)}" away`, '#8b949e', '11.5px'],
      [field ? 'field coordinates (your auton uses setPose)' : '(0, 0) = robot start · Ctrl+click copies', '#6e7681', '11px'],
    ];
    let w = 0;
    for (const [t, , font] of lines) { ctx.font = `${font} ui-monospace, Consolas, monospace`; w = Math.max(w, ctx.measureText(t).width); }
    const bw = w + 18, bh = lines.length * 17 + 10;
    let bx = sx + 16, by = sy + 16;
    if (bx + bw > W - 6) bx = sx - 16 - bw;
    if (by + bh > H - 6) by = sy - 16 - bh;
    ctx.fillStyle = 'rgba(11,14,19,0.92)'; roundRect(bx, by, bw, bh, 7); ctx.fill();
    ctx.strokeStyle = '#30363d'; roundRect(bx, by, bw, bh, 7); ctx.stroke();
    ctx.textBaseline = 'middle'; ctx.textAlign = 'left';
    lines.forEach(([t, col, font], i) => { ctx.font = `${font} ui-monospace, Consolas, monospace`; ctx.fillStyle = col; ctx.fillText(t, bx + 9, by + 14 + i * 17); });
    ctx.restore();
  }
  canvas.addEventListener('pointerleave', () => { state.hover = null; draw(); });

  function pathOf(samples) {
    ctx.beginPath();
    samples.forEach((s, i) => { const [x, y] = toField(s.x, s.y); i ? ctx.lineTo(x, y) : ctx.moveTo(x, y); });
  }

  function drawRun(run, overlay) {
    const px = 1 / scale;
    const hasSel = !overlay && state.sel >= 0;
    // path between motions
    ctx.lineJoin = ctx.lineCap = 'round';
    ctx.strokeStyle = GAP;
    ctx.globalAlpha = hasSel ? 0.25 : 0.6;
    ctx.lineWidth = 2 * px;
    ctx.setLineDash([4 * px, 4 * px]);
    pathOf(run.samples);
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.globalAlpha = 1;

    state.analyses.forEach((a, i) => {
      if (!a.samples.length) return;
      const sel = i === state.sel;
      const col = COLORS[a.verdict] || GAP;
      ctx.globalAlpha = hasSel && !sel ? 0.3 : 1;
      // target guide
      const s0 = a.samples[0];
      const [sx, sy] = toField(s0.x, s0.y);
      ctx.lineWidth = 1.2 * px;
      ctx.strokeStyle = '#ffffff';
      ctx.setLineDash([5 * px, 4 * px]);
      if (a.kind === 'lin' && Number.isFinite(a.motion.tx)) {
        const [tx, ty] = toField(a.motion.tx, a.motion.ty);
        ctx.beginPath(); ctx.moveTo(sx, sy); ctx.lineTo(tx, ty); ctx.stroke();
      } else if (a.kind === 'ang' && Number.isFinite(a.targetHeading)) {
        ray(sx, sy, toFieldHeading(a.targetHeading), 16);
      }
      ctx.setLineDash([]);
      // actual path
      ctx.strokeStyle = col;
      ctx.lineWidth = (sel ? 3.2 : 2.4) * px;
      pathOf(a.samples);
      ctx.stroke();
      // target marker
      if (a.kind === 'lin' && Number.isFinite(a.motion.tx)) {
        const [tx, ty] = toField(a.motion.tx, a.motion.ty);
        ctx.lineWidth = 1.5 * px;
        ctx.strokeStyle = '#ffffff';
        ctx.beginPath(); ctx.arc(tx, ty, Math.max(tol().lin, 5 * px), 0, Math.PI * 2); ctx.stroke();
        ctx.beginPath(); ctx.moveTo(tx - 7 * px, ty); ctx.lineTo(tx + 7 * px, ty); ctx.moveTo(tx, ty - 7 * px); ctx.lineTo(tx, ty + 7 * px); ctx.stroke();
      }
      if (a.kind === 'ang' && sel) {
        // final heading vs target heading
        const last = a.samples[a.samples.length - 1];
        const h = a.headingSource === 'imu' ? last.imu : last.th;
        ctx.strokeStyle = col; ctx.lineWidth = 2.5 * px;
        ray(sx, sy, toFieldHeading(h), 16);
        if (a.peakSample) {
          ctx.strokeStyle = COLORS.OVERSHOOT; ctx.lineWidth = 1.5 * px; ctx.setLineDash([2 * px, 3 * px]);
          ray(sx, sy, toFieldHeading(a.headingSource === 'imu' ? a.peakSample.imu : a.peakSample.th), 19);
          ctx.setLineDash([]);
        }
      }
      // overshoot peak
      if (a.kind === 'lin' && a.peakSample && a.overshoot > 0.05) {
        const [x, y] = toField(a.peakSample.x, a.peakSample.y);
        ctx.fillStyle = COLORS.OVERSHOOT;
        ctx.beginPath(); ctx.arc(x, y, 4 * px, 0, Math.PI * 2); ctx.fill();
      }
      ctx.globalAlpha = 1;
    });

    // robot at the playback time
    const s = overlay ? null : A.sampleAt(run.samples, state.t);
    if (s) {
      const [x, y] = toField(s.x, s.y);
      const h = (toFieldHeading(s.th) * Math.PI) / 180;
      const w = num('robotW', 14), l = num('robotL', 15);
      ctx.save();
      ctx.translate(x, y);
      ctx.rotate(-h);
      ctx.fillStyle = 'rgba(88,166,255,0.22)';
      ctx.strokeStyle = '#58a6ff';
      ctx.lineWidth = 2 * px;
      ctx.fillRect(-w / 2, -l / 2, w, l);
      ctx.strokeRect(-w / 2, -l / 2, w, l);
      ctx.fillStyle = '#58a6ff';
      ctx.beginPath(); ctx.moveTo(0, l / 2 + 3); ctx.lineTo(-3, l / 2 - 2); ctx.lineTo(3, l / 2 - 2); ctx.closePath(); ctx.fill();
      ctx.restore();
    }
  }

  function drawStartGhost() {
    const px = 1 / scale, p = startPose(), w = num('robotW', 14), l = num('robotL', 15);
    const touch = wallContacts(p), { ex, ey } = extents(p.h);
    ctx.save();
    ctx.strokeStyle = '#ffa600'; ctx.lineWidth = 5 * px; ctx.lineCap = 'round';
    const seg = (x1, y1, x2, y2) => { ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke(); };
    if (touch.left) seg(-WALL, p.y - ey, -WALL, p.y + ey);
    if (touch.right) seg(WALL, p.y - ey, WALL, p.y + ey);
    if (touch.bottom) seg(p.x - ex, -WALL, p.x + ex, -WALL);
    if (touch.top) seg(p.x - ex, WALL, p.x + ex, WALL);
    ctx.restore();
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate((-p.h * Math.PI) / 180);
    ctx.fillStyle = 'rgba(255,166,0,0.25)';
    ctx.strokeStyle = '#ffa600';
    ctx.lineWidth = 2.5 * px;
    ctx.setLineDash([6 * px, 4 * px]);
    ctx.fillRect(-w / 2, -l / 2, w, l);
    ctx.strokeRect(-w / 2, -l / 2, w, l);
    ctx.setLineDash([]);
    // front arrow + rotate handle
    ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0, l / 2 + 7); ctx.stroke();
    ctx.fillStyle = '#ffa600';
    ctx.beginPath(); ctx.moveTo(0, l / 2 + 1); ctx.lineTo(-3, l / 2 - 4); ctx.lineTo(3, l / 2 - 4); ctx.closePath(); ctx.fill();
    ctx.beginPath(); ctx.arc(0, l / 2 + 7, 9 * px, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#0b0e13';
    ctx.beginPath(); ctx.arc(0, l / 2 + 7, 4 * px, 0, Math.PI * 2); ctx.fill();
    // centre mark
    ctx.strokeStyle = '#ffa600'; ctx.lineWidth = 1.5 * px;
    ctx.beginPath(); ctx.moveTo(-4, 0); ctx.lineTo(4, 0); ctx.moveTo(0, -4); ctx.lineTo(0, 4); ctx.stroke();
    ctx.restore();
  }

  function ray(x, y, headingDeg, len) {
    const r = (headingDeg * Math.PI) / 180;
    ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(x + Math.sin(r) * len, y + Math.cos(r) * len); ctx.stroke();
  }

  // text labels are drawn in screen space so they stay readable at any zoom
  function drawLabels() {
    ctx.font = '600 12px system-ui, sans-serif';
    if (state.placing) return;
    ctx.textBaseline = 'middle';
    state.analyses.forEach((a, i) => {
      if (state.sel >= 0 && i !== state.sel) return;
      if (!a.samples.length || a.overshoot === undefined) return;
      let text = null, col = COLORS[a.verdict] || GAP, wx, wy;
      const u = a.unit;
      if (a.verdict === 'OVERSHOOT' || a.verdict === 'OSCILLATING') {
        text = `+${nice(a.overshoot)}${u} over`;
        if (a.verdict === 'OSCILLATING') text += ` · ${a.crossings}× across`;
        const s = a.kind === 'lin' ? a.peakSample : a.samples[0];
        [wx, wy] = toField(s.x, s.y);
      } else if (a.verdict === 'UNDERSHOOT') {
        text = `${nice(a.finalErr)}${u} short`;
        const s = a.kind === 'lin' ? a.samples[a.samples.length - 1] : a.samples[0];
        [wx, wy] = toField(s.x, s.y);
      } else if (state.sel === i) {
        text = a.verdict === 'GOOD' ? `on target (${nice(Math.abs(a.finalErr))}${u})` : a.verdict.toLowerCase();
        const s = a.samples[a.samples.length - 1];
        [wx, wy] = toField(s.x, s.y);
      }
      if (!text) return;
      const [sx, sy] = screenFromWorld(wx, wy);
      const label = `${i + 1}  ${text}`;
      const tw = ctx.measureText(label).width;
      const bx = sx + 10, by = sy - 22;
      ctx.fillStyle = 'rgba(11,14,19,0.88)';
      roundRect(bx, by - 10, tw + 14, 20, 5); ctx.fill();
      ctx.strokeStyle = col; ctx.lineWidth = 1; roundRect(bx, by - 10, tw + 14, 20, 5); ctx.stroke();
      ctx.fillStyle = col; ctx.fillText(label, bx + 7, by + 0.5);
    });
  }
  function roundRect(x, y, w, h, r) {
    ctx.beginPath(); ctx.moveTo(x + r, y); ctx.arcTo(x + w, y, x + w, y + h, r); ctx.arcTo(x + w, y + h, x, y + h, r);
    ctx.arcTo(x, y + h, x, y, r); ctx.arcTo(x, y, x + w, y, r); ctx.closePath();
  }

  // pan / zoom / click-to-select
  let drag = null;
  canvas.addEventListener('wheel', (e) => {
    e.preventDefault();
    const r = canvas.getBoundingClientRect();
    const [wx, wy] = worldFromScreen(e.clientX - r.left, e.clientY - r.top);
    const k = Math.exp(e.deltaY * 0.0015);
    const span = Math.min(220, Math.max(6, state.view.span * k));
    const f = span / state.view.span;
    state.view = { span, cx: wx - (wx - state.view.cx) * f, cy: wy - (wy - state.view.cy) * f };
    draw();
  }, { passive: false });
  // ---- start pose placement: drag the robot to move it, drag the round handle to rotate it
  function startHandle() {
    const p = startPose(), r = (p.h * Math.PI) / 180, d = num('robotL', 15) / 2 + 7;
    return [p.x + Math.sin(r) * d, p.y + Math.cos(r) * d];
  }
  // ---- walls: the robot can't go through them, and it snaps flush against them when dragged close
  const WALL = 72, WALL_SNAP = 3;
  /** half-size of the robot's footprint along x and y at heading h (degrees) */
  function extents(h) {
    const w = num('robotW', 14) / 2, l = num('robotL', 15) / 2, r = (h * Math.PI) / 180;
    const c = Math.abs(Math.cos(r)), s = Math.abs(Math.sin(r));
    return { ex: c * w + s * l, ey: s * w + c * l };
  }
  /** which walls the robot at pose p is touching */
  function wallContacts(p) {
    const { ex, ey } = extents(p.h), eps = 0.3;
    return { left: p.x - ex <= -WALL + eps, right: p.x + ex >= WALL - eps, bottom: p.y - ey <= -WALL + eps, top: p.y + ey >= WALL - eps };
  }
  /** keep the robot inside the field; within WALL_SNAP of a wall, push it flush against it */
  function wallFit(x, y, h, snap) {
    const { ex, ey } = extents(h);
    const fit = (v, e) => {
      const lo = -WALL + e, hi = WALL - e;
      if (lo > hi) return 0;
      v = Math.max(lo, Math.min(hi, v));
      if (snap) { if (v - lo < WALL_SNAP) v = lo; else if (hi - v < WALL_SNAP) v = hi; }
      return v;
    };
    return [fit(x, ex), fit(y, ey)];
  }
  function setStartPose(x, y, h) {
    // values flush against a wall are kept exact (e.g. 64.5), everything else rounds to 0.1"
    const keep = (v) => Math.round(v * 1000) / 1000;
    if (x !== undefined) { $('startX').value = keep(Math.max(-72, Math.min(72, x))); $('startY').value = keep(Math.max(-72, Math.min(72, y))); }
    if (h !== undefined) $('startH').value = ((Math.round(h) % 360) + 360) % 360;
    saveStart();
    if (state.mode === 'plan') P().render();
    draw();
  }
  function placeButtonText() {
    const p = startPose();
    $('btnPlace').textContent = state.placing ? `Done · x ${p.x}  y ${p.y}  ${p.h}°` : 'Set start';
    $('btnPlace').title = state.placing ? 'Drag the robot to move it (it snaps flush against walls), drag the round handle to turn it. Hold Shift = no snapping. Click to finish.' : 'Drag the robot to where it started on the field (S)';
  }
  function saveStart() {
    if (state.placing) placeButtonText();
    try { localStorage.setItem('pidtuner.start', JSON.stringify(startPose())); } catch { /* private mode */ }
  }
  function setPlacing(on) {
    state.placing = on;
    $('btnPlace').classList.toggle('primary', on);
    placeButtonText();
    canvas.classList.toggle('placing', on);
    if (on) {
      // make sure the start spot is on screen
      const p = startPose(), half = state.view.span / 2;
      if (Math.abs(p.x - state.view.cx) > half || Math.abs(p.y - state.view.cy) > half) { fitView(); }
    }
    draw();
  }

  canvas.addEventListener('pointerdown', (e) => {
    canvas.setPointerCapture(e.pointerId);
    if (state.placing) {
      const r = canvas.getBoundingClientRect();
      const mx = e.clientX - r.left, my = e.clientY - r.top;
      const [wx, wy] = worldFromScreen(mx, my);
      const [hx, hy] = screenFromWorld(...startHandle());
      const p = startPose();
      if (Math.hypot(hx - mx, hy - my) < 16) {
        drag = { place: 'rotate', moved: true };
      } else {
        // grab the robot where you clicked; clicking somewhere else jumps the robot there
        const inside = Math.hypot(wx - p.x, wy - p.y) < Math.max(num('robotW', 14), num('robotL', 15)) / 2 + 2;
        if (!inside) setStartPose(...wallFit(wx, wy, p.h, !e.shiftKey));
        const q = startPose();
        drag = { place: 'move', ox: wx - q.x, oy: wy - q.y, moved: true };
      }
      canvas.classList.add('drag');
      return;
    }
    if (state.mode === 'plan') {
      const r = canvas.getBoundingClientRect();
      const sx = e.clientX - r.left, sy = e.clientY - r.top;
      if (P().pointerDown(worldFromScreen(sx, sy), [sx, sy], e)) { drag = { plan: true, moved: true }; canvas.classList.add('drag'); return; }
    }
    drag = { x: e.clientX, y: e.clientY, cx: state.view.cx, cy: state.view.cy, moved: false };
  });
  canvas.addEventListener('pointermove', (e) => {
    {
      const r = canvas.getBoundingClientRect();
      const sx = e.clientX - r.left, sy = e.clientY - r.top;
      const [wx, wy] = worldFromScreen(sx, sy);
      state.hover = { sx, sy, wx, wy };
      if (!drag) draw();
    }
    if (state.placing && !drag) {
      const r = canvas.getBoundingClientRect();
      const [hx, hy] = screenFromWorld(...startHandle());
      canvas.style.cursor = Math.hypot(hx - (e.clientX - r.left), hy - (e.clientY - r.top)) < 16 ? 'alias' : '';
    }
    if (!drag) return;
    if (drag.plan) {
      const r = canvas.getBoundingClientRect();
      P().pointerMove(worldFromScreen(e.clientX - r.left, e.clientY - r.top), e);
      return;
    }
    if (drag.place) {
      const r = canvas.getBoundingClientRect();
      const [wx, wy] = worldFromScreen(e.clientX - r.left, e.clientY - r.top);
      if (drag.place === 'move') {
        // free position rounds to 0.1", then walls clamp / snap it (Shift = no snapping)
        const rx = Math.round((wx - drag.ox) * 10) / 10, ry = Math.round((wy - drag.oy) * 10) / 10;
        setStartPose(...wallFit(rx, ry, startPose().h, !e.shiftKey));
      }
      else {
        const p = startPose();
        let h = (Math.atan2(wx - p.x, wy - p.y) * 180) / Math.PI;
        if (!e.shiftKey) h = Math.round(h / 5) * 5; // snap to 5 degrees (hold Shift for free rotation)
        // turning keeps it against any wall it was touching (and never pushes it through one)
        const before = wallContacts(p);
        const { ex, ey } = extents(h);
        let nx = p.x, ny = p.y;
        if (before.left) nx = -WALL + ex; else if (before.right) nx = WALL - ex;
        if (before.bottom) ny = -WALL + ey; else if (before.top) ny = WALL - ey;
        [nx, ny] = wallFit(nx, ny, h, false);
        setStartPose(nx, ny, h);
      }
      return;
    }
    const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
    if (Math.abs(dx) + Math.abs(dy) > 3) { drag.moved = true; canvas.classList.add('drag'); }
    state.view.cx = drag.cx - dx / scale; state.view.cy = drag.cy + dy / scale;
    draw();
  });
  canvas.addEventListener('pointerup', (e) => {
    canvas.classList.remove('drag');
    if (drag && !drag.moved && !drag.place && (e.ctrlKey || e.metaKey) && state.hover) {
      const { cx, cy } = hoverInfo();
      navigator.clipboard?.writeText(`${cx}, ${cy}`);
      setStatus(`Copied "${cx}, ${cy}" to the clipboard`);
      drag = null;
      canvas.classList.remove('drag');
      return;
    }
    if (drag && drag.plan) P().pointerUp();
    else if (drag && !drag.moved && !drag.place) {
      if (state.mode === 'plan') {
        const r = canvas.getBoundingClientRect();
        P().click(worldFromScreen(e.clientX - r.left, e.clientY - r.top), e, [e.clientX - r.left, e.clientY - r.top]);
      } else pickAt(e);
    }
    drag = null;
  });
  function pickAt(e) {
    const r = canvas.getBoundingClientRect();
    const mx = e.clientX - r.left, my = e.clientY - r.top;
    let best = -1, bestD = 14;
    state.analyses.forEach((a, i) => {
      for (const s of a.samples) {
        const [sx, sy] = screenFromWorld(...toField(s.x, s.y));
        const d = Math.hypot(sx - mx, sy - my);
        if (d < bestD) { bestD = d; best = i; }
      }
    });
    select(best === state.sel ? -1 : best);
  }

  // ------------------------------------------------------------------ panels
  function chip(verdict) {
    return `<span class="chip v-${verdict.split(' ')[0]}">${verdict}</span>`;
  }
  function motionName(m) {
    const f = (v) => (Number.isFinite(v) ? nice(v) : '');
    switch (true) {
      case /^moveToPose/.test(m.type): return `moveToPose(${f(m.tx)}, ${f(m.ty)}, ${f(m.tth)}°)`;
      case /^moveToPoint/.test(m.type): return `moveToPoint(${f(m.tx)}, ${f(m.ty)})`;
      case /^turnToHeading/.test(m.type): return `turnToHeading(${f(m.tth)}°)`;
      case /^swingToHeading/.test(m.type): return `swingToHeading(${f(m.tth)}°, ${m.type.endsWith('L') ? 'LEFT' : 'RIGHT'})`;
      case /^turnToPoint/.test(m.type): return `turnToPoint(${f(m.tx)}, ${f(m.ty)})`;
      case /^swingToPoint/.test(m.type): return `swingToPoint(${f(m.tx)}, ${f(m.ty)})`;
      default: return m.type;
    }
  }

  function renderSummary() {
    const run = curRun();
    const el = $('summary');
    if (!run) { el.innerHTML = '<div class="empty">Load a log, connect live, or try the demo data.</div>'; return; }
    const counts = {};
    state.analyses.forEach((a) => { counts[a.verdict] = (counts[a.verdict] || 0) + 1; });
    const real = state.analyses.filter((a) => a.overshoot !== undefined && !a.chained);
    const over = real.filter((a) => a.verdict === 'OVERSHOOT' || a.verdict === 'OSCILLATING').length;
    const under = real.filter((a) => a.verdict === 'UNDERSHOOT').length;
    let verdict;
    if (!real.length) verdict = 'No complete motions to judge yet.';
    else if (over > under && over > 0) verdict = `<b style="color:var(--over)">Mostly OVERSHOOTING</b> — ${over} of ${real.length} motions went past the target.`;
    else if (under > over) verdict = `<b style="color:var(--under)">Mostly UNDERSHOOTING</b> — ${under} of ${real.length} motions stopped short.`;
    else if (over === 0 && under === 0) verdict = `<b style="color:var(--good)">On target</b> — all ${real.length} motions finished within your accuracy target.`;
    else verdict = `Mixed: ${over} overshoot, ${under} undershoot out of ${real.length} motions.`;
    const drift = A.headingDrift(run);
    const dur = run.samples.length ? (run.samples[run.samples.length - 1].t - run.samples[0].t) / 1000 : 0;
    const stat = (v, l) => `<div class="stat"><b>${v}</b><small>${l}</small></div>`;
    el.innerHTML = `
      <p style="margin:0 0 10px">${verdict}</p>
      <div class="summaryRow">
        ${stat(run.motions.length, 'motions')}
        ${stat(counts.GOOD || 0, 'on target')}
        ${stat(over, 'overshoot / oscillate')}
        ${stat(under, 'undershoot')}
        ${stat(dur.toFixed(1) + ' s', 'logged')}
      </div>
      ${drift > 3 ? `<p class="hint" style="margin-top:10px">Odometry heading and IMU heading drifted ${nice(drift)}° apart during this run — your turns use the IMU, odometry may be using something else.</p>` : ''}
      ${run.cfgFromRobot ? '' : '<p class="hint" style="margin-top:8px">No gains in this log, so the analysis uses the gains in Settings.</p>'}`;
  }

  function renderRecs() {
    const el = $('recs');
    const r = state.recs;
    if (!r) { el.innerHTML = '<div class="empty">Recommendations appear once there are drive or turn motions to analyse.</div>'; $('btnCopy').disabled = true; return; }
    const STATUS = { over: ['OVERSHOOT', 'Overshooting'], under: ['UNDERSHOOT', 'Undershooting'], slow: ['UNDERSHOOT', 'Slow to settle'],
      good: ['GOOD', 'Good'], nodata: ['CHAINED', 'Not enough data'] };
    let html = '';
    if (!curRun().cfgFromRobot) html += '<div class="note">These are based on the gains entered in Settings (the log has no @C lines). Make sure they match src/main.cpp.</div>';
    for (const kind of ['lin', 'ang']) {
      const rec = r[kind];
      const [v, label] = STATUS[rec.status];
      const rows = A.CFG_KEYS.map((k) => {
        const changed = rec.cfg[k] !== rec.old[k];
        return changed ? `<tr class="changed"><th>${LABELS[k]}</th><td>${rec.old[k]}</td><td>→ ${rec.cfg[k]}</td></tr>` : '';
      }).join('');
      html += `<div class="rec">
        <h3>${kind === 'lin' ? 'Linear (drive)' : 'Angular (turn)'} ${chip(v).replace(v + '<', label + '<')}
          <span style="color:var(--muted);font-weight:400;font-size:12px;margin-left:auto">${rec.count} motion${rec.count === 1 ? '' : 's'} used</span></h3>
        ${rows ? `<table class="gains">${rows}</table>` : ''}
        <ul>${rec.reasons.map((x) => `<li>${x}</li>`).join('')}</ul>
        ${rec.optional ? `<div class="opt">Optional: ${rec.optional}</div>` : ''}
      </div>`;
    }
    html += `<pre class="code" id="codeBlock">${codeHTML(r)}</pre>
      <p class="hint">Paste over the two controllers in src/main.cpp, rebuild, run the same auton again and compare. Change one thing at a time: if both drive and turn changed, it's fine — they are separate PIDs.</p>`;
    el.innerHTML = html;
    $('btnCopy').disabled = false;
  }


  const CODE_COMMENTS = ['proportional gain (kP)', 'integral gain (kI)', 'derivative gain (kD)', 'anti windup',
    'small error range, in %u', 'small error range timeout, in milliseconds', 'large error range, in %u',
    'large error range timeout, in milliseconds', 'maximum acceleration (slew)'];
  function codeText(r, html) {
    const esc = (s) => s.replace(/&/g, '&amp;').replace(/</g, '&lt;');
    const out = [];
    for (const kind of ['lin', 'ang']) {
      const rec = r[kind];
      const name = kind === 'lin' ? 'linearController' : 'angularController';
      const unit = kind === 'lin' ? 'inches' : 'degrees';
      out.push(html ? `<span class="cm">// ${kind === 'lin' ? 'lateral' : 'angular'} motion controller</span>` : `// ${kind === 'lin' ? 'lateral' : 'angular'} motion controller`);
      const pad = ' '.repeat(`lemlib::ControllerSettings ${name}(`.length);
      A.CFG_KEYS.forEach((k, i) => {
        const v = rec.cfg[k], changed = v !== rec.old[k];
        const comment = CODE_COMMENTS[i].replace('%u', unit) + (changed ? ` (was ${rec.old[k]})` : '');
        const head = i === 0 ? `lemlib::ControllerSettings ${name}(` : pad;
        const tail = i === A.CFG_KEYS.length - 1 ? '' : ',';
        let line = `${head}${v}${tail} // ${comment}`;
        if (html) line = esc(head) + (changed ? `<span class="chg">${v}</span>` : v) + tail + ` <span class="cm">// ${esc(comment)}</span>`;
        out.push(line);
      });
      out.push(');');
      if (kind === 'lin') out.push('');
    }
    return out.join('\n');
  }
  const codeHTML = (r) => codeText(r, true);

  function renderMotions() {
    const body = $('motionRows');
    if (!state.analyses.length) { body.innerHTML = `<tr><td colspan="6" class="empty">${curRun() ? 'No motions logged in this run.' : '—'}</td></tr>`; return; }
    body.innerHTML = state.analyses.map((a, i) => {
      const u = a.unit || '';
      const os = a.overshoot === undefined ? '—' : a.overshoot > 0.005 ? `${nice(a.overshoot)}${u}` : '0';
      const fe = offsetText(a);
      const tags = (a.tags || []).map((t) => `<span class="chip tag">${t}</span>`).join(' ');
      return `<tr data-i="${i}" class="${i === state.sel ? 'sel' : ''}">
        <td>${i + 1}</td><td>${motionName(a.motion)}</td><td>${chip(a.verdict)} ${tags}</td>
        <td class="num">${os}</td><td class="num" title="Where the robot came to rest, relative to this motion's target">${fe}</td>
        <td class="num">${a.duration !== undefined ? a.duration + ' ms' : '—'}</td></tr>`;
    }).join('');
    body.querySelectorAll('tr[data-i]').forEach((tr) => tr.addEventListener('click', () => select(+tr.dataset.i === state.sel ? -1 : +tr.dataset.i)));
  }

  const sgn = (v, d = 2) => `${v >= 0 ? '+' : '−'}${Math.abs(nice(v))}`;
  function offsetText(a) {
    const o = a.offset;
    if (!o) return '—';
    if (a.kind === 'lin') {
      const side = Math.abs(o.side) >= 0.1 ? ` · ${Math.abs(o.side).toFixed(1)} ${o.side >= 0 ? 'R' : 'L'}` : '';
      return `${Math.abs(o.along).toFixed(2)}in ${o.along < 0 ? 'short' : 'past'}${side}`;
    }
    return `${Math.abs(o.dh).toFixed(1)}° ${o.dh >= 0 ? 'CW' : 'CCW'}`;
  }

  function select(i) {
    state.sel = i;
    const a = state.analyses[i];
    if (a) state.following = false;
    renderMotions();
    renderDetail();
    if (a && state.autoZoom) zoomToMotion();
    setTime(a ? a.t0 : state.t);
    const row = document.querySelector(`#motionRows tr[data-i="${i}"]`);
    const wrap = document.querySelector('.tableWrap');
    if (row && (row.offsetTop < wrap.scrollTop + 30 || row.offsetTop > wrap.scrollTop + wrap.clientHeight - 30)) {
      wrap.scrollTop = row.offsetTop - wrap.clientHeight / 2;
    }
  }

  function renderDetail() {
    const el = $('detail');
    const a = state.analyses[state.sel];
    if (!a) { $('detailTitle').textContent = 'Motion detail'; el.innerHTML = '<div class="empty">Select a motion to see its error over time.</div>'; return; }
    $('detailTitle').innerHTML = `#${a.index + 1} ${motionName(a.motion)} ${chip(a.verdict)}`;
    if (a.overshoot === undefined) { el.innerHTML = `<div class="empty">${a.verdict === 'TOO SHORT' ? 'The robot was already at the target.' : 'Not enough samples in this motion.'}</div>`; return; }
    const u = a.unit, run = curRun(), cfg = run.cfg[a.kind];
    const m = (label, v) => `<div><small>${label}</small><b>${v}</b></div>`;
    const ms = (v) => (v === null || v === undefined ? '—' : `${v} ms`);
    el.innerHTML = `<canvas id="chart"></canvas><p class="hint" id="chartHint" style="margin:2px 0 0;text-align:center"></p>
      <div class="metrics">
        ${m('Commanded move', `${nice(a.D)}${u}`)}
        ${m('Overshoot', `${nice(a.overshoot)}${u}${a.D ? ` (${Math.round((a.overshoot / a.D) * 100)}%)` : ''}`)}
        ${m('Final error', a.finalErr > 0 ? `${nice(a.finalErr)}${u} short` : `${nice(-a.finalErr)}${u} past`)}
        ${m('Crossed target', `${a.crossings}×`)}
        ${m('Error when LemLib exited', `${nice(Math.abs(a.exitErr))}${u}`)}
        ${m('Coasted after exit', `${nice(a.coast)}${u}`)}
        ${m('Time to 90%', ms(a.riseTime))}
        ${m('Settled within target', a.settleTime === null ? 'never' : ms(a.settleTime))}
        ${m('Motion time / timeout', `${a.duration} / ${Number.isFinite(a.motion.timeout) ? a.motion.timeout : '?'} ms`)}
        ${m('Exit reason', a.exitReason)}
        ${m('Motors at full power', `${Math.round(a.saturation * 100)}%`)}
        ${a.kind === 'lin' ? m('Max sideways drift', `${nice(a.crossMax)}in`) : m('Heading from', a.headingSource === 'imu' ? 'IMU only' : 'odometry')}
        ${a.finalHeadingErr !== undefined ? m('Final heading error', `${nice(a.finalHeadingErr)}°`) : ''}
        ${a.motion.maxSpeed < 127 ? m('maxSpeed', a.motion.maxSpeed) : ''}
        ${a.chained ? m('minSpeed / early exit', `${a.motion.minSpeed} / ${a.motion.earlyExit}${u}`) : ''}
      </div>
      ${offsetHTML(a)}
      <p class="hint">Small error = ${cfg.smallError}${u} for ${cfg.smallTimeout} ms, large error = ${cfg.largeError}${u} for ${cfg.largeTimeout} ms (dashed lines on the chart).</p>`;
    drawChart();
  }

  function offsetHTML(a) {
    const o = a.offset;
    if (!o) return '';
    const m = (label, v) => `<div><small>${label}</small><b>${v}</b></div>`;
    const xy = (x, y) => `(${nice(x)}, ${nice(y)})`;
    let cells;
    if (a.kind === 'lin') {
      cells = [
        m('Target (x, y)', xy(a.motion.tx, a.motion.ty)),
        m('Ended at (x, y)', xy(o.endX, o.endY)),
        m('Offset X / Y', `${sgn(o.dx)} / ${sgn(o.dy)} in`),
        m('Distance from target', `${nice(o.dist)}in`),
        m('Along the path', `${nice(Math.abs(o.along))}in ${o.along < 0 ? 'short' : 'past'}`),
        m('Sideways', `${nice(Math.abs(o.side))}in ${o.side >= 0 ? 'right' : 'left'}`),
        o.dh !== undefined ? m('Heading offset', `${sgn(o.dh)}° (${o.dh >= 0 ? 'CW' : 'CCW'})`) : m('Ended facing', `${nice(o.endH)}°`),
      ];
    } else {
      cells = [
        m('Target heading', `${nice(a.targetHeading)}°`),
        m('Ended facing', `${nice(o.endH)}°`),
        m('Heading offset', `${sgn(o.dh)}° (${o.dh >= 0 ? 'CW' : 'CCW'})`),
        m('Position drift X / Y', `${sgn(o.driftX)} / ${sgn(o.driftY)} in`),
        m('Position drift', `${nice(o.drift)}in`),
      ];
    }
    return `<h4 class="subhead">Final offset from this motion's target <span>(your auton's coordinates)</span></h4>
      <div class="metrics">${cells.join('')}</div>`;
  }

  // per-motion offsets as a CSV file
  function exportCSV() {
    const head = ['#', 'motion', 'result', 'target_x', 'target_y', 'target_heading', 'end_x', 'end_y', 'end_heading',
      'offset_x', 'offset_y', 'offset_dist_in', 'along_in(+past/-short)', 'sideways_in(+right)', 'heading_offset_deg(+cw)',
      'overshoot', 'unit', 'crossed_target', 'exit_reason', 'time_ms', 'timeout_ms'];
    const rows = state.analyses.map((a, i) => {
      const m = a.motion, o = a.offset || {};
      const n = (v) => (Number.isFinite(v) ? nice(v) : '');
      return [i + 1, motionName(m), a.verdict, n(m.tx), n(m.ty), n(a.kind === 'ang' ? a.targetHeading : m.tth), n(o.endX), n(o.endY), n(o.endH),
        n(o.dx), n(o.dy), n(o.dist), n(o.along), n(o.side), n(o.dh), n(a.overshoot), a.unit || '', a.crossings ?? '', a.exitReason || '',
        a.duration ?? '', n(m.timeout)];
    });
    const csv = [head, ...rows].map((r) => r.map((c) => (/[",]/.test(String(c)) ? `"${String(c).replace(/"/g, '""')}"` : c)).join(',')).join('\n');
    const url = URL.createObjectURL(new Blob([csv + '\n'], { type: 'text/csv' }));
    const link = document.createElement('a');
    link.href = url;
    link.download = `motion-offsets-run${state.runIndex + 1}.csv`;
    link.click();
    setTimeout(() => URL.revokeObjectURL(url), 1000);
  }

  // error-over-time chart for the selected motion
  function drawChart() {
    const c = $('chart');
    const a = state.analyses[state.sel];
    if (!c || !a || a.overshoot === undefined) return;
    const r = c.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
    c.width = Math.round(r.width * dpr); c.height = Math.round(r.height * dpr);
    const g = c.getContext('2d');
    g.setTransform(dpr, 0, 0, dpr, 0, 0);
    const w = r.width, h = r.height, L = 46, R = 40, T = 12, B = 24;
    g.clearRect(0, 0, w, h);
    c.onclick = () => { state.chartFull = !state.chartFull; drawChart(); };
    c.style.cursor = 'pointer';
    const cfg = curRun().cfg[a.kind], acc = tol()[a.kind];
    const pts = a.samples.map((s) => [s.t - a.t0, a.err(s)]);
    const tMax = Math.max(pts[pts.length - 1][0], 1);
    const errs = pts.map((p) => p[1]);
    let lo = Math.min(...errs, -acc * 2), hi = Math.max(...errs, acc * 2);
    // default view zooms in around the target so small over/undershoots are visible; click for the full move
    if (!state.chartFull) hi = Math.min(hi, Math.max(cfg.largeError * 2, acc * 6, a.overshoot * 3, Math.abs(a.finalErr) * 3));
    g.save();
    g.beginPath(); g.rect(L, T - 2, w - L - R, h - T - B + 4); g.clip();
    // focus on the end of the move where over/undershoot happens, but keep the start visible
    const range = hi - lo; lo -= range * 0.06; hi += range * 0.06;
    const X = (t) => L + (t / tMax) * (w - L - R);
    const Y = (e) => T + ((hi - e) / (hi - lo)) * (h - T - B);
    g.font = '11px system-ui, sans-serif';
    // accuracy band
    g.fillStyle = 'rgba(63,185,80,0.12)';
    g.fillRect(L, Y(acc), w - L - R, Y(-acc) - Y(acc));
    // exit thresholds
    g.setLineDash([4, 4]); g.lineWidth = 1;
    for (const [v, col] of [[cfg.smallError, '#3fb95088'], [-cfg.smallError, '#3fb95088'], [cfg.largeError, '#d2992288'], [-cfg.largeError, '#d2992288']]) {
      if (v < lo || v > hi) continue;
      g.strokeStyle = col; g.beginPath(); g.moveTo(L, Y(v)); g.lineTo(w - R, Y(v)); g.stroke();
    }
    g.setLineDash([]);
    // zero line = target
    g.strokeStyle = '#e6edf3'; g.lineWidth = 1; g.beginPath(); g.moveTo(L, Y(0)); g.lineTo(w - R, Y(0)); g.stroke();
    // motor output (secondary axis, ±12 V)
    const volt = (s) => (a.kind === 'lin' ? (s.lv + s.rv) / 2 : (s.lv - s.rv) / 2) * (a.kind === 'ang' ? a.turnSign || 1 : 1);
    const VY = (v) => T + ((12000 - v) / 24000) * (h - T - B);
    g.strokeStyle = 'rgba(139,148,158,0.5)'; g.lineWidth = 1;
    g.beginPath(); a.samples.forEach((s, i) => { const x = X(s.t - a.t0), y = VY(volt(s)); i ? g.lineTo(x, y) : g.moveTo(x, y); }); g.stroke();
    // LemLib exit
    const xe = X(a.tEnd - a.t0);
    g.strokeStyle = '#58a6ff'; g.setLineDash([3, 3]); g.beginPath(); g.moveTo(xe, T); g.lineTo(xe, h - B); g.stroke(); g.setLineDash([]);
    g.fillStyle = '#58a6ff'; g.fillText('exit', xe + 3, T + 9);
    // error trace
    g.strokeStyle = COLORS[a.verdict] || GAP; g.lineWidth = 2;
    g.beginPath(); pts.forEach(([t, e], i) => (i ? g.lineTo(X(t), Y(e)) : g.moveTo(X(t), Y(e)))); g.stroke();
    // peak overshoot
    if (a.peakSample && a.overshoot > 0.01) {
      const t = a.peakSample.t - a.t0;
      g.fillStyle = COLORS.OVERSHOOT; g.beginPath(); g.arc(X(t), Y(-a.overshoot), 3.5, 0, Math.PI * 2); g.fill();
      g.fillText(`${nice(a.overshoot)}${a.unit} over`, X(t) + 6, Y(-a.overshoot) + 12);
    }
    // playback cursor
    if (state.t >= a.t0 && state.t <= a.tRest) {
      g.strokeStyle = '#58a6ff'; g.beginPath(); g.moveTo(X(state.t - a.t0), T); g.lineTo(X(state.t - a.t0), h - B); g.stroke();
    }
    g.restore();
    // axes text
    g.fillStyle = '#8b949e';
    const hint = $('chartHint');
    if (hint) hint.textContent = state.chartFull ? 'Showing the full move · click the chart to zoom in near the target' : 'Zoomed in near the target · click the chart to see the full move';
    g.textAlign = 'right';
    for (const v of niceTicks(lo, hi, 5)) { g.fillText(`${nice(v)}${a.unit}`, L - 5, Y(v) + 4); }
    g.textAlign = 'left';
    g.fillText('short ↑', 4, T - 2 + 8 * 0); g.fillText('past ↓', 4, h - 6);
    g.textAlign = 'center';
    for (const t of niceTicks(0, tMax, 6)) g.fillText(`${t} ms`, X(t), h - 6);
    g.textAlign = 'left'; g.fillText('±12V', w - R + 4, T + 8);
  }
  function niceTicks(lo, hi, n) {
    const step0 = (hi - lo) / n, mag = Math.pow(10, Math.floor(Math.log10(step0)));
    const step = [1, 2, 5, 10].map((k) => k * mag).find((s) => s >= step0) || step0;
    const out = [];
    for (let v = Math.ceil(lo / step) * step; v <= hi + 1e-9; v += step) out.push(+v.toFixed(6));
    return out;
  }

  // ------------------------------------------------------------------ playback
  function setTime(t) {
    state.t = t;
    const run = curRun();
    $('scrub').value = t;
    if (run && run.samples.length) {
      const s = A.sampleAt(run.samples, t);
      const [x, y] = toField(s.x, s.y);
      $('timeLbl').textContent = `${((t - run.samples[0].t) / 1000).toFixed(2)} s · x ${x.toFixed(1)} y ${y.toFixed(1)} · ${toFieldHeading(s.imu).toFixed(1)}°`;
    }
    draw();
    drawChart();
  }
  $('scrub').addEventListener('input', (e) => { state.following = +e.target.value >= +e.target.max; setTime(+e.target.value); });
  let last = 0;
  function tick(ts) {
    if (!state.playing) return;
    const run = curRun();
    const dt = last ? ts - last : 0; last = ts;
    let t = state.t + dt;
    if (!run || t >= +$('scrub').max) { t = +$('scrub').max; togglePlay(false); }
    setTime(t);
    if (state.playing) requestAnimationFrame(tick);
  }
  function togglePlay(on) {
    state.playing = on ?? !state.playing;
    $('btnPlay').textContent = state.playing ? '❚❚ Pause' : '▶ Play';
    if (state.playing) {
      if (state.t >= +$('scrub').max) state.t = +$('scrub').min;
      state.following = false; last = 0; requestAnimationFrame(tick);
    }
  }
  $('btnPlay').addEventListener('click', () => togglePlay());

  // ------------------------------------------------------------------ sources
  const served = location.protocol.startsWith('http');
  if (!served) {
    $('btnLive').disabled = true; $('sessions').disabled = true;
    $('btnLive').title = 'Start the page with: python tools/pid-tuner/server.py';
  }

  let reparseTimer = null;
  function scheduleReparse() {
    if (reparseTimer) return;
    reparseTimer = setTimeout(() => {
      reparseTimer = null;
      const prevRuns = state.runs.length, sel = state.sel;
      state.runs = A.parseLog(state.text);
      if (state.runs.length !== prevRuns || state.runIndex < 0) { state.runIndex = state.runs.length - 1; state.sel = -1; refreshRunSelect(); }
      else state.sel = sel;
      reanalyse(prevRuns === 0);
      const run = curRun();
      if (run) setStatus(`Live: ${run.samples.length} samples, ${run.motions.length} motions in run #${state.runIndex + 1}`, true);
    }, 300);
  }

  $('btnLive').addEventListener('click', async () => {
    if (state.liveSource) return;
    state.text = ''; state.runs = []; state.runIndex = -1; state.following = true; state.manualCfg = null;
    refreshRunSelect(); reanalyse(true);
    setStatus('Connecting… (starting pros terminal)', true);
    const es = new EventSource('/live');
    state.liveSource = es;
    es.addEventListener('line', (e) => { state.text += e.data + '\n'; scheduleReparse(); });
    es.addEventListener('status', (e) => setStatus(e.data, !/stopped|Could not/.test(e.data)));
    es.onerror = () => setStatus('Lost connection to the tuner server.', false);
    await fetch('/live/start', { method: 'POST' }).catch(() => setStatus('Could not reach the tuner server.'));
    $('btnLive').disabled = true; $('btnStop').disabled = false;
  });
  $('btnStop').addEventListener('click', async () => {
    if (state.liveSource) { state.liveSource.close(); state.liveSource = null; }
    await fetch('/live/stop', { method: 'POST' }).catch(() => {});
    $('btnLive').disabled = !served; $('btnStop').disabled = true;
    setStatus(`Stopped. ${curRun() ? curRun().samples.length + ' samples kept (saved in tools/pid-tuner/logs/).' : ''}`);
    loadSessions();
  });

  $('btnOpen').addEventListener('click', () => $('fileInput').click());
  $('fileInput').addEventListener('change', async (e) => {
    const f = e.target.files[0];
    if (f) loadText(await f.text(), f.name);
    e.target.value = '';
  });
  async function loadSessions() {
    if (!served) return;
    try {
      const files = await (await fetch('/logs')).json();
      const sel = $('sessions');
      sel.innerHTML = '<option value="">Saved sessions…</option>' + files.map((f) => `<option>${f}</option>`).join('');
    } catch { /* server not running */ }
  }
  $('sessions').addEventListener('change', async (e) => {
    const name = e.target.value;
    if (!name) return;
    const text = await (await fetch('/logs/' + encodeURIComponent(name))).text();
    loadText(text, name);
  });
  $('btnDemo').addEventListener('click', () => {
    loadText(window.PIDDemo.simulateLog(state.manualCfg || A.DEFAULT_CFG), 'Demo (simulated robot)');
  });
  $('runSel').addEventListener('change', (e) => { state.runIndex = +e.target.value; state.sel = -1; state.manualCfg = null; reanalyse(true); });

  // drag & drop a log file anywhere
  document.addEventListener('dragover', (e) => e.preventDefault());
  document.addEventListener('drop', async (e) => {
    e.preventDefault();
    const f = e.dataTransfer.files[0];
    if (f) loadText(await f.text(), f.name);
  });

  $('btnCopy').addEventListener('click', async () => {
    if (!state.recs) return;
    await navigator.clipboard.writeText(codeText(state.recs, false));
    $('btnCopy').textContent = 'Copied ✓';
    setTimeout(() => ($('btnCopy').textContent = 'Copy code'), 1500);
  });
  $('btnZoomMotion').addEventListener('click', () => { state.autoZoom = true; zoomToMotion(); });
  $('btnZoomField').addEventListener('click', () => { state.autoZoom = false; fitView(); draw(); });
  $('bgSel').addEventListener('change', () => { if ($('bgSel').value === 'diagram') F.loadDiagram(draw); draw(); });
  for (const id of ['startX', 'startY', 'startH', 'robotW', 'robotL']) $(id).addEventListener('input', () => { saveStart(); if (state.mode === 'plan') P().render(); draw(); });
  $('btnPlace').addEventListener('click', () => setPlacing(!state.placing));
  $('btnResetStart').addEventListener('click', () => { setStartPose(0, 0, 0); });
  $('btnCSV').addEventListener('click', exportCSV);
  try {
    const saved = JSON.parse(localStorage.getItem('pidtuner.start') || 'null');
    if (saved) { $('startX').value = saved.x; $('startY').value = saved.y; $('startH').value = saved.h; }
  } catch { /* ignore */ }
  for (const id of ['tolLin', 'tolAng']) $(id).addEventListener('change', () => reanalyse(false));
  document.addEventListener('keydown', (e) => {
    if (e.target.tagName === 'INPUT' || e.target.tagName === 'SELECT' || e.target.tagName === 'TEXTAREA') return;
    if (e.key === 'Escape' && state.placing) { setPlacing(false); return; }
    if (state.mode === 'plan' && P().keydown(e)) return;
    if (e.key === 'p') setMode(state.mode === 'plan' ? 'analyze' : 'plan');
    else if (e.key === 'Escape' && state.placing) setPlacing(false);
    else if (e.key === 's') setPlacing(!state.placing);
    else if (e.key === 'z') { state.autoZoom = true; zoomToMotion(); }
    else if (e.key === 'f') { state.autoZoom = false; fitView(); draw(); }
    else if (e.key === ' ' && state.mode === 'analyze') { e.preventDefault(); togglePlay(); }
    else if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
      e.preventDefault();
      const n = state.analyses.length;
      if (n) select(Math.max(0, Math.min(n - 1, state.sel + (e.key === 'ArrowDown' ? 1 : -1))));
    }
  });

  // ---- Analyze / Plan modes
  function setMode(mode) {
    state.mode = mode;
    document.body.classList.toggle('mode-plan', mode === 'plan');
    document.querySelectorAll('.tabs button').forEach((b) => b.classList.toggle('on', b.dataset.mode === mode));
    if (mode === 'plan') P().render();
    try { localStorage.setItem('pidtuner.mode', mode); } catch { /* ignore */ }
    draw();
  }
  document.querySelectorAll('.tabs button').forEach((b) => b.addEventListener('click', () => setMode(b.dataset.mode)));
  $('planOverlay').addEventListener('change', draw);
  $('trackW').addEventListener('input', () => { if (state.mode === 'plan') P().render(); draw(); });
  window.PIDApp = {
    draw, num, curRun, toField, startPose, screenFromWorld, worldFromScreen,
    setStartPose: (x, y, h) => setStartPose(x, y, h),
  };
  P().init(window.PIDApp);

  // ---- resizable layout: column splitter + a grip under every right-hand box
  const store = (k, v) => { try { localStorage.setItem(k, v); } catch { /* ignore */ } };
  const load = (k) => { try { return localStorage.getItem(k); } catch { return null; } };
  (function layout() {
    const main = document.querySelector('main'), sp = $('splitter');
    const setW = (w) => { w = Math.max(320, Math.min(window.innerWidth * 0.7, w)); main.style.setProperty('--rightW', w + 'px'); return w; };
    if (load('pidtuner.rightW')) setW(+load('pidtuner.rightW'));
    sp.addEventListener('pointerdown', (e) => {
      sp.setPointerCapture(e.pointerId); sp.classList.add('drag'); document.body.classList.add('resizing');
      const move = (ev) => store('pidtuner.rightW', setW(window.innerWidth - ev.clientX - 10));
      const up = () => { sp.classList.remove('drag'); document.body.classList.remove('resizing'); sp.removeEventListener('pointermove', move); sp.removeEventListener('pointerup', up); };
      sp.addEventListener('pointermove', move); sp.addEventListener('pointerup', up);
    });
    sp.addEventListener('dblclick', () => { main.style.removeProperty('--rightW'); store('pidtuner.rightW', ''); });
    document.querySelectorAll('.right .card').forEach((card, i) => {
      const key = 'pidtuner.h.' + (card.querySelector('h2')?.textContent.trim().split(/\s/)[0] || i) + i;
      const scroll = document.createElement('div');
      scroll.className = 'cardScroll';
      [...card.children].filter((c) => c.tagName !== 'H2').forEach((c) => scroll.appendChild(c));
      card.appendChild(scroll);
      const grip = document.createElement('div');
      grip.className = 'grip';
      grip.title = 'Drag to resize · double-click to fit the content';
      card.appendChild(grip);
      const setH = (h) => { card.style.height = Math.max(70, h) + 'px'; card.classList.add('sized'); };
      if (load(key)) setH(+load(key));
      grip.addEventListener('pointerdown', (e) => {
        grip.setPointerCapture(e.pointerId); grip.classList.add('drag'); document.body.classList.add('resizing');
        const top = card.getBoundingClientRect().top;
        const move = (ev) => { setH(ev.clientY - top); store(key, card.style.height.replace('px', '')); if (card.querySelector('#chart')) drawChart(); };
        const up = () => { grip.classList.remove('drag'); document.body.classList.remove('resizing'); grip.removeEventListener('pointermove', move); grip.removeEventListener('pointerup', up); };
        grip.addEventListener('pointermove', move); grip.addEventListener('pointerup', up);
      });
      grip.addEventListener('dblclick', () => { card.style.height = ''; card.classList.remove('sized'); store(key, ''); });
    });
  })();

  new ResizeObserver(resize).observe($('fieldWrap'));
  window.addEventListener('resize', drawChart);
  buildGainInputs();
  loadSessions();
  resize();
  // ?demo loads the simulated run straight away (&sel=N selects motion N, &bg=diagram picks the background)
  const q = new URLSearchParams(location.search);
  if (q.has('bg')) { $('bgSel').value = q.get('bg'); if (q.get('bg') === 'diagram') F.loadDiagram(draw); }
  let savedMode = null;
  try { savedMode = localStorage.getItem('pidtuner.mode'); } catch { /* ignore */ }
  if (q.has('mode')) savedMode = q.get('mode');
  if (savedMode === 'plan') setMode('plan');
  if (q.has('place')) setPlacing(true);
  if (q.has('demo')) {
    $('btnDemo').click();
    if (q.has('sel')) select(+q.get('sel'));
    if (q.has('zoom')) zoomToMotion();
  }
})();
