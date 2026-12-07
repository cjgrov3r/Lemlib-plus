// Auton viewer: reads autonomous() from src/main.cpp (read-only) and animates it on the field.
// Nothing here edits your code: change main.cpp in VS Code and the view reloads by itself.
(function () {
  'use strict';
  const $ = (id) => document.getElementById(id);
  const wrap180 = (a) => { a = ((a + 180) % 360 + 360) % 360 - 180; return a === -180 ? 180 : a; };
  const rad = (d) => (d * Math.PI) / 180;
  const deg = (r) => (r * 180) / Math.PI;
  const headingTo = (x0, y0, x1, y1) => deg(Math.atan2(x1 - x0, y1 - y0));
  const r2 = (v) => Math.round(v * 100) / 100;
  const fmt = (v) => String(r2(v));
  const esc = (t) => String(t).replace(/&/g, '&amp;').replace(/</g, '&lt;').replace(/"/g, '&quot;');
  const smooth = (u) => u * u * (3 - 2 * u); // ease in / out

  const TYPES = {
    move:         { label: 'moveToPoint',    motion: true, point: true,  color: '#58a6ff' },
    pose:         { label: 'moveToPose',     motion: true, point: true,  heading: true, color: '#bc8cff' },
    turnHeading:  { label: 'turnToHeading',  motion: true, heading: true, color: '#3fb950' },
    turnPoint:    { label: 'turnToPoint',    motion: true, point: true,  aim: true, color: '#3fb950' },
    swingHeading: { label: 'swingToHeading', motion: true, heading: true, color: '#2ea0a0' },
    swingPoint:   { label: 'swingToPoint',   motion: true, point: true,  aim: true, color: '#2ea0a0' },
    lift:         { label: 'lift.moveTo',    color: '#f2cc60' },
    wait:         { label: 'wait',           color: '#8b949e' },
    waitUntil:    { label: 'waitUntil',      color: '#8b949e' },
    code:         { label: 'code',           color: '#8b949e' },
  };

  // steps are kept in YOUR code's coordinates, exactly as written in main.cpp
  const plan = { steps: [], setPose: null, source: '', sel: -1 };
  const anim = { t: 0, playing: false, last: 0, speed: 1, timeline: null };
  let app = null;

  function newStep(type, extra = {}) {
    const s = { type, comment: '' };
    if (TYPES[type].motion) Object.assign(s, { timeout: 0, forwards: true, maxSpeed: 127, minSpeed: 0, earlyExit: 0, waitDone: false });
    if (type === 'pose') s.lead = 0.6;
    if (/^turn|^swing/.test(type)) s.direction = 'AUTO';
    if (/^swing/.test(type)) s.side = 'LEFT';
    return Object.assign(s, extra);
  }

  // ------------------------------------------------------------------ coordinates
  // Without chassis.setPose() in the auton, (0,0) is where the robot starts (the start pose set on the map).
  // With setPose(), the code uses field coordinates and the start pose comes from that call.
  const toField = (x, y) => (plan.setPose ? [x, y] : app.toField(x, y));
  const headingToField = (h) => (plan.setPose ? h : h + app.startPose().h);

  // ------------------------------------------------------------------ parse autonomous()
  /** Split a C++ function body into statements and comments (keeps strings / nested blocks intact). */
  function splitStatements(body) {
    const items = [];
    let i = 0;
    const n = body.length;
    let lastStmtLine = -1;
    const lineAt = (k) => body.slice(0, k).split('\n').length;
    while (i < n) {
      const c = body[i];
      if (/\s/.test(c)) { i++; continue; }
      if (body.startsWith('//', i)) {
        let j = body.indexOf('\n', i); if (j < 0) j = n;
        const text = body.slice(i, j).trimEnd();
        if (lineAt(i) === lastStmtLine && items.length && items[items.length - 1].kind === 'stmt') items[items.length - 1].trailing = text.replace(/^\/\/\s?/, '');
        else items.push({ kind: 'comment', text });
        i = j; continue;
      }
      if (body.startsWith('/*', i)) {
        let j = body.indexOf('*/', i + 2); j = j < 0 ? n : j + 2;
        items.push({ kind: 'comment', text: body.slice(i, j) }); i = j; continue;
      }
      let j = i, depth = 0, sawBlock = false;
      while (j < n) {
        const d = body[j];
        if (body.startsWith('//', j)) { const k = body.indexOf('\n', j); j = k < 0 ? n : k; continue; }
        if (body.startsWith('/*', j)) { const k = body.indexOf('*/', j + 2); j = k < 0 ? n : k + 2; continue; }
        if (d === '"' || d === "'") { j++; while (j < n && body[j] !== d) j += body[j] === '\\' ? 2 : 1; j++; continue; }
        if ('([{'.includes(d)) { depth++; if (d === '{' && depth === 1) sawBlock = true; }
        else if (')]}'.includes(d)) {
          depth--;
          if (d === '}' && depth === 0 && sawBlock) {
            const m = body.slice(j + 1).match(/^\s*(else\b|;)/);
            if (!m) { j++; break; }
            if (m[1] === ';') { j += 1 + m[0].length; break; }
          }
        } else if (d === ';' && depth === 0) { j++; break; }
        j++;
      }
      items.push({ kind: 'stmt', text: body.slice(i, j).trim() });
      lastStmtLine = lineAt(j - 1);
      i = j;
    }
    return items;
  }
  function splitArgs(s) {
    const out = []; let depth = 0, cur = '', q = null;
    for (let k = 0; k < s.length; k++) {
      const c = s[k];
      if (q) { cur += c; if (c === '\\') { cur += s[++k] || ''; } else if (c === q) q = null; continue; }
      if (c === '"' || c === "'") { q = c; cur += c; continue; }
      if ('([{'.includes(c)) depth++;
      if (')]}'.includes(c)) depth--;
      if (c === ',' && depth === 0) { out.push(cur.trim()); cur = ''; continue; }
      cur += c;
    }
    if (cur.trim()) out.push(cur.trim());
    return out;
  }
  const numLit = (t) => (/^[+-]?(\d+\.?\d*|\.\d+)(e[+-]?\d+)?f?$/i.test(String(t).trim()) ? parseFloat(t) : null);
  function parseParams(t, s) {
    t = t.trim();
    if (!t.startsWith('{') || !t.endsWith('}')) return false;
    for (const part of splitArgs(t.slice(1, -1))) {
      const m = part.match(/^\.(\w+)\s*=\s*(.+)$/s);
      if (!m) return false;
      const [, k, v] = m;
      if (k === 'forwards') { if (!/^(true|false)$/.test(v.trim())) return false; s.forwards = v.trim() === 'true'; continue; }
      if (k === 'direction') {
        const d = v.match(/AngularDirection::(CW_CLOCKWISE|CCW_COUNTERCLOCKWISE|AUTO)\s*$/);
        if (!d || s.direction === undefined) return false;
        s.direction = d[1] === 'CW_CLOCKWISE' ? 'CW' : d[1] === 'AUTO' ? 'AUTO' : 'CCW'; continue;
      }
      if (k === 'horizontalDrift' && numLit(v) !== null) continue;
      const key = { maxSpeed: 'maxSpeed', minSpeed: 'minSpeed', earlyExitRange: 'earlyExit', lead: 'lead' }[k];
      const val = numLit(v);
      if (!key || val === null || (key === 'lead' && s.lead === undefined)) return false;
      s[key] = val;
    }
    return true;
  }
  function parseMotion(text) {
    const m = text.match(/^chassis\s*\.\s*(moveToPoint|moveToPose|turnToHeading|turnToPoint|swingToHeading|swingToPoint)\s*\(([\s\S]*)\)\s*;$/);
    if (!m) return null;
    const type = { moveToPoint: 'move', moveToPose: 'pose', turnToHeading: 'turnHeading', turnToPoint: 'turnPoint', swingToHeading: 'swingHeading', swingToPoint: 'swingPoint' }[m[1]];
    const a = splitArgs(m[2]);
    const s = newStep(type);
    let k = 0;
    const num = () => numLit(a[k++] || '');
    if (TYPES[type].point) { s.x = num(); s.y = num(); if (s.x === null || s.y === null) return null; }
    if (TYPES[type].heading) { s.h = num(); if (s.h === null) return null; }
    if (s.side !== undefined) {
      const sd = (a[k++] || '').match(/DriveSide::(LEFT|RIGHT)\s*$/);
      if (!sd) return null;
      s.side = sd[1];
    }
    s.timeout = num(); if (s.timeout === null) return null;
    if (k < a.length) { if (!parseParams(a[k++], s)) return null; }
    if (k < a.length) { const v = a[k++].trim(); if (v === 'false') s.async = false; else if (v !== 'true') return null; }
    if (k < a.length) return null;
    return s;
  }
  function parseAuton(code) {
    const open = code.indexOf('{'), close = code.lastIndexOf('}');
    const items = splitStatements(code.slice(open + 1, close));
    const steps = [];
    let setPose = null, note = [];
    for (const it of items) {
      if (it.kind === 'comment') { note.push(it.text); continue; }
      const t = it.text;
      let m, s = null;
      if ((m = t.match(/^chassis\s*\.\s*setPose\s*\(([^;]*)\)\s*;$/))) {
        const a = splitArgs(m[1]).map(numLit);
        if (a.length >= 3 && a.slice(0, 3).every((v) => v !== null)) setPose = { x: a[0], y: a[1], h: a[2] };
      }
      if (/^chassis\s*\.\s*waitUntilDone\s*\(\s*\)\s*;$/.test(t)) {
        const prev = [...steps].reverse().find((x) => TYPES[x.type].motion);
        if (prev) prev.waitDone = true;
      }
      s = parseMotion(t);
      if (!s && (m = t.match(/^lift\s*\.\s*moveTo\s*\(([\s\S]*)\)\s*;$/))) {
        const a = splitArgs(m[1]);
        const h = numLit(a[0] || ''), sp = numLit(a[1] || '');
        if (h !== null && sp !== null) s = newStep('lift', { height: h, speed: sp, liftWait: a[2] === undefined || a[2].trim() !== 'false' });
      }
      if (!s && (m = t.match(/^pros\s*::\s*delay\s*\(\s*([^)]*)\)\s*;$/)) && numLit(m[1]) !== null) s = newStep('wait', { ms: numLit(m[1]) });
      if (!s && (m = t.match(/^chassis\s*\.\s*waitUntil\s*\(\s*([^)]*)\)\s*;$/)) && numLit(m[1]) !== null) s = newStep('waitUntil', { dist: numLit(m[1]) });
      if (!s) s = newStep('code', { text: t });
      if (note.length) { s.note = note; note = []; }
      if (it.trailing) s.comment = it.trailing;
      steps.push(s);
    }
    return { steps, setPose };
  }

  // ------------------------------------------------------------------ path + timing (field coordinates)
  function turnDelta(from, to, direction) {
    let d = wrap180(to - from);
    if (direction === 'CW' && d < 0) d += 360;
    if (direction === 'CCW' && d > 0) d -= 360;
    return d;
  }
  /** Walk the auton from the start pose. Every step gets a path, a rough duration and a poseAt(u) for the animation. */
  function simulate() {
    const sp = plan.setPose ? { x: plan.setPose.x, y: plan.setPose.y, h: plan.setPose.h } : app.startPose();
    let pose = { x: sp.x, y: sp.y, h: sp.h };
    const tw = app.num('trackW', 10);
    let t = 0, lift = null;
    const out = [];
    for (const s of plan.steps) {
      const from = { ...pose };
      const g = { step: s, from, path: null, t0: t, dur: 0 };
      const speed = (s.maxSpeed ?? 127) / 127;
      const settle = s.minSpeed > 0 ? 0 : 0.25;
      g.poseAt = () => from;
      switch (s.type) {
        case 'move': {
          const [x, y] = toField(s.x, s.y);
          const d = Math.hypot(x - pose.x, y - pose.y);
          let h = pose.h;
          if (d > 0.1) { h = headingTo(pose.x, pose.y, x, y) + (s.forwards ? 0 : 180); h = pose.h + wrap180(h - pose.h); }
          g.path = [[pose.x, pose.y], [x, y]];
          g.dur = d / (48 * Math.max(speed, 0.1)) + 0.15 + settle;
          const to = { x, y, h };
          g.poseAt = (u) => {
            const p = smooth(u);
            return { x: from.x + (to.x - from.x) * p, y: from.y + (to.y - from.y) * p, h: from.h + (to.h - from.h) * smooth(Math.min(1, u * 4)) };
          };
          pose = to;
          break;
        }
        case 'pose': {
          // LemLib's boomerang aims at a "carrot" point behind the target along the target heading
          const [x, y] = toField(s.x, s.y);
          const th = headingToField(s.h);
          const d = Math.hypot(x - pose.x, y - pose.y);
          const tr = rad(s.forwards ? th : th + 180);
          const cx = x - Math.sin(tr) * s.lead * d, cy = y - Math.cos(tr) * s.lead * d;
          const pts = [];
          for (let i = 0; i <= 30; i++) {
            const k = i / 30, v = 1 - k;
            pts.push([v * v * pose.x + 2 * v * k * cx + k * k * x, v * v * pose.y + 2 * v * k * cy + k * k * y]);
          }
          const lens = [0];
          for (let i = 1; i < pts.length; i++) lens.push(lens[i - 1] + Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]));
          const L = lens[lens.length - 1];
          g.path = pts; g.carrot = [cx, cy];
          g.dur = L / (45 * Math.max(speed, 0.1)) + 0.2 + settle;
          const endH = pose.h + wrap180(th - pose.h);
          g.poseAt = (u) => {
            const want = smooth(u) * L;
            let i = 1;
            while (i < lens.length - 1 && lens[i] < want) i++;
            const f = lens[i] === lens[i - 1] ? 0 : (want - lens[i - 1]) / (lens[i] - lens[i - 1]);
            const px = pts[i - 1][0] + (pts[i][0] - pts[i - 1][0]) * f, py = pts[i - 1][1] + (pts[i][1] - pts[i - 1][1]) * f;
            let tan = headingTo(pts[i - 1][0], pts[i - 1][1], pts[i][0], pts[i][1]) + (s.forwards ? 0 : 180);
            tan = from.h + wrap180(tan - from.h);
            const h = u < 0.85 ? from.h + wrap180(tan - from.h) * smooth(Math.min(1, u * 5)) : tan + wrap180(endH - tan) * smooth((u - 0.85) / 0.15);
            return { x: px, y: py, h };
          };
          pose = { x, y, h: endH };
          break;
        }
        case 'turnHeading':
        case 'turnPoint': {
          let target;
          if (s.type === 'turnHeading') target = headingToField(s.h);
          else { const [x, y] = toField(s.x, s.y); target = headingTo(pose.x, pose.y, x, y) + (s.forwards ? 0 : 180); }
          const delta = turnDelta(pose.h, target, s.direction);
          g.turn = { from: pose.h, delta };
          g.dur = Math.abs(delta) / (360 * Math.max(speed, 0.1)) + 0.1 + settle;
          g.poseAt = (u) => ({ x: from.x, y: from.y, h: from.h + delta * smooth(u) });
          pose = { ...pose, h: pose.h + delta };
          break;
        }
        case 'swingHeading':
        case 'swingPoint': {
          let target;
          if (s.type === 'swingHeading') target = headingToField(s.h);
          else { const [x, y] = toField(s.x, s.y); target = headingTo(pose.x, pose.y, x, y) + (s.forwards ? 0 : 180); }
          const delta = turnDelta(pose.h, target, s.direction);
          // the robot pivots around the locked side's wheels
          const hr = rad(pose.h), rx = Math.cos(hr), ry = -Math.sin(hr);
          const side = s.side === 'LEFT' ? -1 : 1;
          const px = pose.x + rx * side * tw / 2, py = pose.y + ry * side * tw / 2;
          const at = (k) => {
            const a = rad(delta * k), dx = from.x - px, dy = from.y - py;
            return [px + dx * Math.cos(a) + dy * Math.sin(a), py - dx * Math.sin(a) + dy * Math.cos(a)];
          };
          g.path = Array.from({ length: 21 }, (_, i) => at(i / 20));
          g.turn = { from: pose.h, delta };
          g.dur = Math.abs(delta) / (220 * Math.max(speed, 0.1)) + 0.1 + settle;
          g.poseAt = (u) => { const k = smooth(u); const [x, y] = at(k); return { x, y, h: from.h + delta * k }; };
          const end = at(1);
          pose = { x: end[0], y: end[1], h: pose.h + delta };
          break;
        }
        case 'wait':
          g.dur = Math.max(0, s.ms) / 1000;
          break;
        case 'lift':
          lift = s.height;
          break;
        default:
          break;
      }
      g.lift = lift;
      g.to = { ...pose };
      t += g.dur;
      out.push(g);
    }
    return { segs: out, total: t };
  }

  // ------------------------------------------------------------------ drawing (called by app.js)
  function current() {
    const tl = anim.timeline || (anim.timeline = simulate());
    const t = Math.min(anim.t, tl.total);
    // a step picked in the list / on the map: show the robot where that step finishes
    if (plan.sel >= 0 && plan.sel < tl.segs.length && !anim.playing) {
      const g = tl.segs[plan.sel];
      return { idx: plan.sel, pose: g.to, tl, lift: g.lift };
    }
    let idx = -1;
    for (let i = 0; i < tl.segs.length; i++) {
      const g = tl.segs[i];
      if (TYPES[g.step.type].motion || g.step.type === 'wait') { if (t >= g.t0) idx = i; }
    }
    if (idx < 0) return { idx: -1, pose: tl.segs.length ? tl.segs[0].from : app.startPose(), tl };
    const g = tl.segs[idx];
    const u = g.dur > 0 ? Math.min(1, (t - g.t0) / g.dur) : 1;
    return { idx, pose: g.poseAt(u), tl, lift: g.lift };
  }

  function drawWorld(ctx, scale) {
    anim.timeline = simulate();
    const px = 1 / scale;
    const { segs } = anim.timeline;
    const cur = current();
    const W = app.num('robotW', 14), L = app.num('robotL', 15);
    const hi = plan.sel >= 0 ? plan.sel : cur.idx;
    ctx.lineJoin = ctx.lineCap = 'round';
    // start position
    robot(ctx, segs.length ? segs[0].from : app.startPose(), W, L, 'rgba(255,166,0,0.15)', '#ffa600', px, 1.2);
    // full path
    segs.forEach((g, i) => {
      const t = TYPES[g.step.type];
      const on = i === hi;
      ctx.strokeStyle = t.color;
      ctx.globalAlpha = hi >= 0 && !on ? 0.55 : 1;
      ctx.lineWidth = (on ? 4 : 2.6) * px;
      if (g.path) {
        ctx.setLineDash(g.step.forwards === false ? [7 * px, 5 * px] : []);
        ctx.beginPath();
        g.path.forEach(([x, y], k) => (k ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
        ctx.stroke();
        ctx.setLineDash([]);
        const k = Math.floor((g.path.length - 1) / 2);
        const [ax, ay] = g.path[k], [bx, by] = g.path[Math.min(k + 1, g.path.length - 1)];
        const mid = g.path.length === 2 ? [(ax + bx) / 2, (ay + by) / 2] : [ax, ay];
        if (Math.hypot(bx - ax, by - ay) > 0.01) arrow(ctx, mid[0], mid[1], Math.atan2(bx - ax, by - ay), 7 * px, t.color);
      }
      if (g.turn && Math.abs(g.turn.delta) > 0.5) {
        const c = g.step.type.startsWith('swing') ? g.to : g.from;
        const r = Math.max(W, L) * 0.75;
        ctx.lineWidth = (on ? 3 : 2) * px;
        const a0 = Math.PI / 2 - rad(g.turn.from), a1 = Math.PI / 2 - rad(g.turn.from + g.turn.delta);
        ctx.beginPath(); ctx.arc(c.x, c.y, r, a0, a1, g.turn.delta > 0); ctx.stroke();
        arrow(ctx, c.x + Math.cos(a1) * r, c.y + Math.sin(a1) * r, -a1 + (g.turn.delta > 0 ? Math.PI : 0), 6 * px, t.color);
      }
      if (t.aim) {
        const [x, y] = toField(g.step.x, g.step.y);
        ctx.lineWidth = 1.2 * px; ctx.setLineDash([3 * px, 4 * px]);
        ctx.beginPath(); ctx.moveTo(g.from.x, g.from.y); ctx.lineTo(x, y); ctx.stroke(); ctx.setLineDash([]);
      }
      ctx.globalAlpha = 1;
    });
    // waypoint markers
    segs.forEach((g, i) => {
      const s = g.step, t = TYPES[s.type];
      if (!t.point) return;
      const [x, y] = toField(s.x, s.y);
      ctx.fillStyle = i === hi ? '#ffffff' : '#0b0e13';
      ctx.strokeStyle = t.color;
      ctx.lineWidth = 2.5 * px;
      ctx.beginPath();
      if (t.aim) { const r = 9 * px; ctx.moveTo(x, y + r); ctx.lineTo(x + r, y); ctx.lineTo(x, y - r); ctx.lineTo(x - r, y); ctx.closePath(); }
      else ctx.arc(x, y, 9 * px, 0, Math.PI * 2);
      ctx.fill(); ctx.stroke();
    });
    // the animated robot
    robot(ctx, cur.pose, W, L, 'rgba(88,166,255,0.30)', '#58a6ff', px, 2.2);
  }

  function drawScreen(ctx) {
    const { segs } = anim.timeline || simulate();
    ctx.font = '700 11px system-ui, sans-serif';
    ctx.textAlign = 'center'; ctx.textBaseline = 'middle';
    const hi = plan.sel >= 0 ? plan.sel : current().idx;
    segs.forEach((g, i) => {
      const s = g.step, t = TYPES[s.type];
      if (!t.motion) return;
      let wx, wy;
      if (t.point) [wx, wy] = toField(s.x, s.y); else { wx = g.to.x; wy = g.to.y; }
      const [sx, sy] = app.screenFromWorld(wx, wy);
      if (t.point) { ctx.fillStyle = i === hi ? '#0b0e13' : '#ffffff'; ctx.fillText(String(i + 1), sx, sy + 0.5); }
      else {
        ctx.fillStyle = 'rgba(11,14,19,0.85)'; ctx.beginPath(); ctx.arc(sx + 14, sy - 14, 8, 0, Math.PI * 2); ctx.fill();
        ctx.fillStyle = t.color; ctx.fillText(String(i + 1), sx + 14, sy - 13.5);
      }
    });
    if (!segs.some((g) => TYPES[g.step.type].motion)) {
      ctx.font = '13px system-ui, sans-serif';
      const msg = sync.found ? 'No chassis motions in autonomous() yet' : 'Waiting for src/main.cpp…';
      const [sx, sy] = app.screenFromWorld(0, 0);
      const w = ctx.measureText(msg).width + 18;
      ctx.fillStyle = 'rgba(11,14,19,0.85)'; ctx.fillRect(sx - w / 2, sy - 12, w, 24);
      ctx.fillStyle = '#e6edf3'; ctx.fillText(msg, sx, sy + 0.5);
    }
    ctx.textAlign = 'left';
  }

  function robot(ctx, p, w, l, fill, stroke, px, lw) {
    ctx.save();
    ctx.translate(p.x, p.y);
    ctx.rotate(-rad(p.h));
    ctx.fillStyle = fill; ctx.strokeStyle = stroke; ctx.lineWidth = lw * px;
    ctx.fillRect(-w / 2, -l / 2, w, l); ctx.strokeRect(-w / 2, -l / 2, w, l);
    ctx.fillStyle = stroke;
    ctx.beginPath(); ctx.moveTo(0, l / 2 + 2.5); ctx.lineTo(-3, l / 2 - 2); ctx.lineTo(3, l / 2 - 2); ctx.closePath(); ctx.fill();
    ctx.restore();
  }
  function arrow(ctx, x, y, ang, size, color) {
    ctx.save(); ctx.translate(x, y); ctx.rotate(-ang);
    ctx.fillStyle = color;
    ctx.beginPath(); ctx.moveTo(0, size); ctx.lineTo(-size * 0.7, -size * 0.6); ctx.lineTo(size * 0.7, -size * 0.6); ctx.closePath(); ctx.fill();
    ctx.restore();
  }

  // ------------------------------------------------------------------ playback
  function setTime(t, fromScrub) {
    const tl = anim.timeline || (anim.timeline = simulate());
    anim.t = Math.max(0, Math.min(t, tl.total));
    if (!fromScrub) $('planScrub').value = Math.round(anim.t * 1000);
    const cur = current();
    const s = cur.idx >= 0 ? tl.segs[cur.idx].step : null;
    $('planTime').textContent = `${anim.t.toFixed(1)} / ${tl.total.toFixed(1)} s` + (s ? ` · ${cur.idx + 1} ${TYPES[s.type].label}` : '') + (cur.lift !== null && cur.lift !== undefined ? ` · lift ${fmt(cur.lift)}in` : '');
    if (anim.playing && plan.sel !== -1) plan.sel = -1;
    highlightRow(plan.sel >= 0 ? plan.sel : cur.idx);
    app.draw();
  }
  function tick(ts) {
    if (!anim.playing) return;
    const dt = anim.last ? (ts - anim.last) / 1000 : 0;
    anim.last = ts;
    const tl = anim.timeline;
    if (anim.t + dt * anim.speed >= tl.total) { setTime(tl.total); play(false); return; }
    setTime(anim.t + dt * anim.speed);
    requestAnimationFrame(tick);
  }
  function play(on) {
    anim.playing = on ?? !anim.playing;
    $('btnPlanPlay').textContent = anim.playing ? '❚❚ Pause' : '▶ Play';
    if (anim.playing) {
      plan.sel = -1;
      const tl = anim.timeline || simulate();
      if (anim.t >= tl.total - 1e-3) anim.t = 0;
      anim.last = 0;
      requestAnimationFrame(tick);
    }
  }

  // ------------------------------------------------------------------ mouse / keys (called by app.js): view only
  function pointerDown() { return false; } // never grabs anything: dragging always pans the map
  function pointerMove() {}
  function pointerUp() {}
  function click(world, e, screen) {
    // clicking a waypoint jumps the animation to that step
    const { segs } = anim.timeline || simulate();
    let best = -1, bestD = 14;
    segs.forEach((g, i) => {
      if (!TYPES[g.step.type].motion) return;
      const p = TYPES[g.step.type].point ? toField(g.step.x, g.step.y) : [g.to.x, g.to.y];
      const [sx, sy] = app.screenFromWorld(p[0], p[1]);
      const d = Math.hypot(sx - screen[0], sy - screen[1]);
      if (d < bestD) { bestD = d; best = i; }
    });
    if (best >= 0) jumpTo(best);
  }
  function jumpTo(i) {
    play(false);
    const g = (anim.timeline || simulate()).segs[i];
    plan.sel = i;
    setTime(g.t0 + g.dur); // show the robot where that step ends
    const row = document.querySelector(`.pstep[data-i="${i}"]`);
    if (row) row.scrollIntoView({ block: 'nearest' });
  }
  function keydown(e) {
    if (e.key === ' ') { e.preventDefault(); play(); return true; }
    if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
      e.preventDefault();
      const n = plan.steps.length;
      if (n) jumpTo(Math.max(0, Math.min(n - 1, (plan.sel >= 0 ? plan.sel : current().idx) + (e.key === 'ArrowDown' ? 1 : -1))));
      return true;
    }
    if (e.key === 'Escape' && plan.sel >= 0) { plan.sel = -1; render(); app.draw(); return true; }
    return false;
  }

  // ------------------------------------------------------------------ panel
  function summary(s) {
    const p = () => `(${fmt(s.x)}, ${fmt(s.y)})`;
    const extras = [];
    if (TYPES[s.type].motion) {
      extras.push(`${s.timeout} ms`);
      if (!s.forwards && TYPES[s.type].point) extras.push('backwards');
      if (s.maxSpeed !== 127) extras.push(`max ${s.maxSpeed}`);
      if (s.minSpeed > 0) extras.push(`min ${s.minSpeed}`);
      if (s.earlyExit > 0) extras.push(`exit ${s.earlyExit}`);
      if (s.direction && s.direction !== 'AUTO') extras.push(s.direction);
      if (s.async === false) extras.push('blocking');
    }
    const ex = extras.length ? ` <span class="muted">· ${extras.join(' · ')}</span>` : '';
    switch (s.type) {
      case 'move': return `moveToPoint ${p()}${ex}`;
      case 'pose': return `moveToPose ${p()} ${fmt(s.h)}°${ex}`;
      case 'turnHeading': return `turnToHeading ${fmt(s.h)}°${ex}`;
      case 'turnPoint': return `turnToPoint ${p()}${ex}`;
      case 'swingHeading': return `swingToHeading ${fmt(s.h)}° ${s.side}${ex}`;
      case 'swingPoint': return `swingToPoint ${p()} ${s.side}${ex}`;
      case 'lift': return `lift → ${fmt(s.height)}in @ ${s.speed}${s.liftWait ? ' (waits)' : ''}`;
      case 'wait': return `wait ${s.ms} ms`;
      case 'waitUntil': return `wait until ${fmt(s.dist)} traveled`;
      case 'code': return `<span class="mono">${esc(s.text.split('\n')[0])}</span>`;
      default: return s.type;
    }
  }
  function highlightRow(i) {
    document.querySelectorAll('.pstep').forEach((el) => el.classList.toggle('sel', +el.dataset.i === i));
  }
  function render() {
    if (!app) return;
    anim.timeline = simulate();
    const list = $('planSteps');
    if (!plan.steps.length) {
      list.innerHTML = `<div class="empty">${sync.found ? 'autonomous() is empty.' : 'Reading src/main.cpp…'}</div>`;
    } else {
      list.innerHTML = plan.steps.map((s, i) => `
        <div class="pstep" data-i="${i}" title="${esc([...(s.note || []), s.type === 'code' ? s.text : ''].filter(Boolean).join('\n'))}">
          <div class="prow">
            <span class="pnum" style="--c:${TYPES[s.type].color}">${i + 1}</span>
            <span class="ptext">${summary(s)}${s.comment ? ` <span class="muted">// ${esc(s.comment)}</span>` : ''}</span>
            ${s.waitDone ? '<span class="muted" style="font-size:11.5px">waits</span>' : ''}
          </div>
        </div>`).join('');
      list.querySelectorAll('.pstep').forEach((el) => el.addEventListener('click', () => jumpTo(+el.dataset.i)));
    }
    $('planCode').textContent = plan.source || '';
    renderStats();
    setSyncStatus();
    $('planScrub').max = Math.max(1, Math.round(anim.timeline.total * 1000));
    setTime(Math.min(anim.t, anim.timeline.total));
  }
  function renderStats() {
    const { segs, total } = anim.timeline;
    let dist = 0, turn = 0, motions = 0;
    for (const g of segs) {
      if (!TYPES[g.step.type].motion) continue;
      motions++;
      if (g.path) for (let k = 1; k < g.path.length; k++) dist += Math.hypot(g.path[k][0] - g.path[k - 1][0], g.path[k][1] - g.path[k - 1][1]);
      if (g.turn) turn += Math.abs(g.turn.delta);
    }
    const startTxt = plan.setPose ? `starts at setPose(${fmt(plan.setPose.x)}, ${fmt(plan.setPose.y)}, ${fmt(plan.setPose.h)})` : '(0, 0) = the start spot you set on the map';
    $('planStats').innerHTML = `<span><b>${motions}</b> motions</span><span><b>${Math.round(dist)}</b> in driven</span><span><b>${Math.round(turn)}°</b> turned</span>`
      + `<span title="Rough: ~48 in/s driving, 360°/s turning, 0.25 s to settle per motion — scaled by maxSpeed"><b>~${total.toFixed(1)} s</b> est.</span><span class="muted">${startTxt}</span>`;
  }

  // ------------------------------------------------------------------ read main.cpp (and follow changes)
  const served = location.protocol.startsWith('http');
  const sync = { mtime: null, path: 'src/main.cpp', found: false };
  function setSyncStatus() {
    const el = $('planSync');
    if (!served) { el.innerHTML = '<span class="sync-bad">Start the page with server.py to read src/main.cpp.</span>'; return; }
    if (!sync.found) { el.innerHTML = `<span class="sync-bad">No <code>void autonomous()</code> found in ${sync.path}</span>`; return; }
    el.innerHTML = `<span class="sync-ok">● Showing autonomous() from ${sync.path}</span> <span class="muted">— updates when you save the file</span>`;
  }
  async function loadFromMain() {
    if (!served) { setSyncStatus(); return; }
    let d;
    try { d = await (await fetch('/auton')).json(); } catch { return; }
    sync.found = d.found; sync.path = d.path; sync.mtime = d.mtime;
    const parsed = d.found ? parseAuton(d.code) : { steps: [], setPose: null };
    plan.steps = parsed.steps;
    plan.setPose = parsed.setPose;
    plan.source = d.code || '';
    plan.sel = -1;
    render();
  }
  async function poll() {
    if (!served || document.hidden) return;
    try {
      const { mtime } = await (await fetch('/auton/mtime')).json();
      if (mtime !== sync.mtime) await loadFromMain();
    } catch { /* server stopped */ }
  }

  function init(api) {
    app = api;
    $('btnPlanPlay').addEventListener('click', () => play());
    $('btnPlanRestart').addEventListener('click', () => { plan.sel = -1; setTime(0); });
    $('planScrub').addEventListener('input', (e) => { play(false); plan.sel = -1; setTime(+e.target.value / 1000, true); });
    $('planSpeed').addEventListener('change', (e) => { anim.speed = +e.target.value; });
    $('btnPlanReload').addEventListener('click', loadFromMain);
    loadFromMain();
    if (served) setInterval(poll, 1500);
  }

  window.PIDPlanner = {
    currentPose: () => current().pose, // robot pose in field coordinates at the playback time
    usesFieldCoords: () => !!plan.setPose, // auton calls setPose(): its coordinates are field coordinates
    init, drawWorld, drawScreen, pointerDown, pointerMove, pointerUp, click, keydown, render, plan, simulate, parseAuton };
})();
