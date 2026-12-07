// PID tuner: log parsing, per-motion analysis and gain recommendations. No DOM code here.
(function (g) {
  'use strict';

  const DEFAULT_CFG = {
    // the values in src/main.cpp when the tuner was written (overwritten by @C lines from the robot)
    lin: { kP: 10, kI: 0, kD: 3, windup: 3, smallError: 1, smallTimeout: 100, largeError: 3, largeTimeout: 500, slew: 20 },
    ang: { kP: 2, kI: 0, kD: 10, windup: 3, smallError: 1, smallTimeout: 100, largeError: 3, largeTimeout: 500, slew: 0 },
  };
  const CFG_KEYS = ['kP', 'kI', 'kD', 'windup', 'smallError', 'smallTimeout', 'largeError', 'largeTimeout', 'slew'];

  // ---------------------------------------------------------------- parsing
  function newRun(t) {
    return { start: t, cfg: null, samples: [], motions: [] };
  }

  /** Parse robot log text into runs. Unknown / damaged lines are skipped. */
  function parseLog(text) {
    const runs = [];
    let run = null;
    const ensure = (t) => { if (!run) { run = newRun(t); runs.push(run); } return run; };
    for (let raw of text.split(/\r?\n/)) {
      const at = raw.indexOf('@');
      if (at < 0) continue;
      const p = raw.slice(at).trim().split(',');
      const num = (i) => parseFloat(p[i]);
      switch (p[0]) {
        case '@R':
          run = newRun(num(1)); runs.push(run); break;
        case '@C': {
          if (p.length < 11 || (p[1] !== 'lin' && p[1] !== 'ang')) break;
          const r = ensure(0);
          r.cfg = r.cfg || JSON.parse(JSON.stringify(DEFAULT_CFG));
          const c = {};
          CFG_KEYS.forEach((k, i) => { c[k] = num(i + 2); });
          if (CFG_KEYS.every((k) => Number.isFinite(c[k]))) { r.cfg[p[1]] = c; r.cfgFromRobot = true; }
          break;
        }
        case '@T': {
          if (p.length < 8) break;
          const s = { t: num(1), x: num(2), y: num(3), th: num(4), imu: num(5), lv: num(6), rv: num(7) };
          if (![s.t, s.x, s.y, s.th, s.imu].every(Number.isFinite)) break;
          const r = ensure(s.t);
          const last = r.samples[r.samples.length - 1];
          if (last && s.t < last.t) break; // out-of-order / damaged
          r.samples.push(s);
          break;
        }
        case '@M': {
          if (p.length < 11) break;
          const m = {
            t: num(1), type: p[2], tx: num(3), ty: num(4), tth: num(5), timeout: num(6),
            forwards: p[7] !== '0', maxSpeed: num(8), minSpeed: num(9), earlyExit: num(10), end: null,
          };
          if (!Number.isFinite(m.t)) break;
          ensure(m.t).motions.push(m);
          break;
        }
        case '@E': {
          const t = num(1);
          if (!run || !Number.isFinite(t)) break;
          // the most recent motion that has not ended yet (ignore idle blips right at its start)
          for (let i = run.motions.length - 1; i >= 0; i--) {
            const m = run.motions[i];
            if (m.end === null && t > m.t + 30) { m.end = t; break; }
            if (m.end !== null) break;
          }
          break;
        }
      }
    }
    for (const r of runs) if (!r.cfg) r.cfg = JSON.parse(JSON.stringify(DEFAULT_CFG));
    return runs.filter((r) => r.samples.length > 1 || r.motions.length > 0);
  }

  // ---------------------------------------------------------------- helpers
  const wrap180 = (a) => { a = ((a + 180) % 360 + 360) % 360 - 180; return a === -180 ? 180 : a; };
  const median = (a) => {
    if (!a.length) return NaN;
    const s = [...a].sort((x, y) => x - y);
    const m = s.length >> 1;
    return s.length % 2 ? s[m] : (s[m - 1] + s[m]) / 2;
  };
  const mean = (a) => (a.length ? a.reduce((x, y) => x + y, 0) / a.length : NaN);
  const nice = (v) => {
    if (!Number.isFinite(v)) return v;
    if (v === 0) return 0;
    const digits = Math.abs(v) >= 100 ? 0 : Math.abs(v) >= 10 ? 1 : Math.abs(v) >= 1 ? 2 : 3;
    return parseFloat(v.toFixed(digits));
  };

  function isAngular(type) { return /^(turn|swing)/.test(type); }

  function sampleAt(samples, t) {
    let lo = 0, hi = samples.length - 1;
    if (hi < 0) return null;
    if (t <= samples[0].t) return samples[0];
    if (t >= samples[hi].t) return samples[hi];
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (samples[mid].t <= t) lo = mid; else hi = mid; }
    return t - samples[lo].t <= samples[hi].t - t ? samples[lo] : samples[hi];
  }

  // ---------------------------------------------------------------- per-motion analysis
  /**
   * @param tol {lin, ang} accuracy target: how close counts as "on target" (inches / degrees)
   */
  function analyzeRun(run, tol) {
    const S = run.samples;
    const out = [];
    run.motions.forEach((m, i) => {
      const next = run.motions[i + 1];
      const lastT = S.length ? S[S.length - 1].t : m.t;
      let tEnd = m.end ?? (next ? next.t : lastT);
      if (next && tEnd > next.t) tEnd = next.t;
      // keep watching after the motion ends: a coasting robot still over/undershoots
      const tRest = next ? Math.min(next.t, tEnd + 500) : Math.min(lastT, tEnd + 500);
      const win = S.filter((s) => s.t >= m.t - 1 && s.t <= tRest);
      const a = { index: i, motion: m, kind: isAngular(m.type) ? 'ang' : 'lin', t0: m.t, tEnd, tRest, samples: win };
      out.push(a);
      if (win.length < 3) { a.verdict = 'NO DATA'; return; }
      const cfg = run.cfg[a.kind];
      const acc = tol[a.kind];
      const s0 = win[0];

      // progress along the commanded motion, normalised so the target is at +D
      let D, prog, extra = {};
      if (a.kind === 'lin') {
        const dx = m.tx - s0.x, dy = m.ty - s0.y;
        D = Math.hypot(dx, dy);
        if (D < 0.01) { a.verdict = 'TOO SHORT'; a.D = D; return; }
        const ux = dx / D, uy = dy / D;
        prog = (s) => (s.x - s0.x) * ux + (s.y - s0.y) * uy;
        a.cross = (s) => (s.x - s0.x) * uy - (s.y - s0.y) * ux;
        a.dist = (s) => Math.hypot(m.tx - s.x, m.ty - s.y);
        a.unit = 'in';
        if (m.type === 'moveToPose' && Number.isFinite(m.tth)) {
          extra.headingErr = (s) => wrap180(m.tth - s.th);
        }
      } else {
        // heading source: the IMU for turnToHeading/swingToHeading (ImuChassis), odometry for the point turns
        const src = /Heading/.test(m.type) ? 'imu' : 'th';
        a.headingSource = src;
        let target = m.tth;
        if (!Number.isFinite(target)) {
          target = (Math.atan2(m.tx - s0.x, m.ty - s0.y) * 180) / Math.PI + (m.forwards ? 0 : 180);
        }
        a.targetHeading = target;
        let delta = wrap180(target - s0[src]);
        // a forced CW/CCW turn can go the long way: pick the target copy closest to where the robot went
        const moved = win[win.length - 1][src] - s0[src];
        for (const c of [delta - 360, delta + 360]) if (Math.abs(c - moved) < Math.abs(delta - moved)) delta = c;
        D = Math.abs(delta);
        if (D < 0.01) { a.verdict = 'TOO SHORT'; a.D = D; return; }
        const sign = delta >= 0 ? 1 : -1;
        prog = (s) => (s[src] - s0[src]) * sign;
        a.dist = (s) => Math.abs(D - prog(s));
        a.unit = '°';
        a.turnSign = sign;
      }
      a.D = D;
      a.err = (s) => D - prog(s); // + = short of target, - = past target
      const inMotion = win.filter((s) => s.t <= tEnd);
      const rest = win[win.length - 1];

      // overshoot = furthest past the target at any point (including coasting after exit)
      let peak = -Infinity, peakS = null;
      for (const s of win) { const p = prog(s); if (p > peak) { peak = p; peakS = s; } }
      a.overshoot = Math.max(0, peak - D);
      a.peakSample = a.overshoot > 0 ? peakS : null;

      a.exitErr = a.err(sampleAt(win, tEnd));
      a.finalErr = a.err(rest);
      a.coast = Math.abs(a.finalErr - a.exitErr);

      // how many times the robot crossed the target line (with a little hysteresis for sensor noise)
      const h = Math.max(acc * 0.4, a.kind === 'lin' ? 0.15 : 0.4);
      let state = 1, crossings = 0;
      for (const s of win) {
        const e = a.err(s);
        if (state > 0 && e < -h) { state = -1; crossings++; }
        else if (state < 0 && e > h) { state = 1; crossings++; }
      }
      a.crossings = crossings;

      // timing
      const t90 = win.find((s) => prog(s) >= 0.9 * D);
      a.riseTime = t90 ? t90.t - m.t : null;
      let lastOut = null;
      for (const s of inMotion) if (Math.abs(a.err(s)) > acc) lastOut = s;
      a.settleTime = Math.abs(a.exitErr) <= acc ? (lastOut ? lastOut.t - m.t : 0) : null;
      a.duration = tEnd - m.t;
      a.timedOut = Number.isFinite(m.timeout) && a.duration >= m.timeout - 40;
      a.chained = m.minSpeed > 0;

      // motor saturation: fraction of the motion with the drive at (nearly) full voltage
      const sat = inMotion.filter((s) => Math.max(Math.abs(s.lv), Math.abs(s.rv)) > 10500).length;
      a.saturation = inMotion.length ? sat / inMotion.length : 0;

      if (a.cross) a.crossMax = Math.max(...win.map((s) => Math.abs(a.cross(s))));
      if (extra.headingErr) a.finalHeadingErr = extra.headingErr(rest);

      // where this motion ended up relative to its own target, in the coordinates your auton uses
      if (a.kind === 'lin') {
        a.offset = {
          endX: rest.x, endY: rest.y, endH: ((rest.imu % 360) + 360) % 360,
          dx: rest.x - m.tx, dy: rest.y - m.ty, dist: Math.hypot(rest.x - m.tx, rest.y - m.ty),
          along: -a.finalErr, // + = past the target, - = short of it
          side: a.cross(rest), // + = right of the straight line from start to target
          dh: a.finalHeadingErr !== undefined ? -a.finalHeadingErr : undefined, // + = clockwise of the target heading
        };
      } else {
        const src = a.headingSource;
        a.offset = {
          endX: rest.x, endY: rest.y, endH: ((rest[src] % 360) + 360) % 360,
          dh: wrap180(rest[src] - a.targetHeading), // + = clockwise of the target heading
          driftX: rest.x - s0.x, driftY: rest.y - s0.y, drift: Math.hypot(rest.x - s0.x, rest.y - s0.y),
        };
      }

      // why did LemLib stop the motion?
      const exitDist = Math.abs(a.exitErr);
      if (m.end === null && !next) a.exitReason = 'still running / log ended';
      else if (a.timedOut) a.exitReason = 'timeout';
      else if (a.chained) a.exitReason = 'early exit (motion chaining)';
      else if (exitDist <= cfg.smallError * 1.15) a.exitReason = 'small error exit';
      else if (exitDist <= cfg.largeError * 1.15) a.exitReason = 'large error exit';
      else a.exitReason = 'cancelled / interrupted';

      // verdict
      const tags = [];
      if (a.timedOut) tags.push('TIMEOUT');
      if (a.saturation > 0.5) tags.push('MAXED OUT');
      a.tags = tags;
      if (a.chained) a.verdict = 'CHAINED';
      else if (a.crossings >= 3) a.verdict = 'OSCILLATING';
      else if (a.overshoot > acc) a.verdict = 'OVERSHOOT';
      else if (a.finalErr > acc) a.verdict = 'UNDERSHOOT';
      else a.verdict = 'GOOD';
    });
    return out;
  }

  // ---------------------------------------------------------------- recommendations
  function recommend(run, analyses, tol) {
    const result = {};
    for (const kind of ['lin', 'ang']) {
      const g0 = run.cfg[kind];
      const acc = tol[kind];
      const unit = kind === 'lin' ? 'in' : '°';
      const minD = kind === 'lin' ? 6 : 20;
      const all = analyses.filter((a) => a.kind === kind && a.overshoot !== undefined);
      const segs = all.filter((a) => !a.chained && a.D >= minD && a.exitReason !== 'cancelled / interrupted');
      const rec = { old: { ...g0 }, cfg: { ...g0 }, reasons: [], status: 'ok', count: segs.length, total: all.length };
      result[kind] = rec;
      if (!segs.length) {
        rec.status = 'nodata';
        rec.reasons.push(all.length
          ? `No usable ${kind === 'lin' ? 'drive' : 'turn'} motions (need ${minD}${unit}+ and no minSpeed/motion chaining). Keep the current values.`
          : `No ${kind === 'lin' ? 'drive (moveToPoint / moveToPose)' : 'turn / swing'} motions in this run.`);
        continue;
      }
      const c = rec.cfg;
      const os = median(segs.map((a) => a.overshoot));
      const osPct = median(segs.map((a) => a.overshoot / a.D));
      const cross = median(segs.map((a) => a.crossings));
      const short = median(segs.map((a) => Math.max(0, a.finalErr)));
      const sat = mean(segs.map((a) => a.saturation));
      const timeouts = segs.filter((a) => a.timedOut).length / segs.length;
      const largeExits = segs.filter((a) => a.exitReason === 'large error exit').length / segs.length;
      const smallExits = segs.filter((a) => a.exitReason === 'small error exit').length / segs.length;
      const coast = median(segs.map((a) => a.coast));
      const settleTail = median(segs.filter((a) => a.settleTime !== null && a.riseTime !== null)
        .map((a) => a.settleTime - a.riseTime));
      rec.stats = { os, osPct, cross, short, sat, timeouts, largeExits, coast, settleTail };
      const f = (v) => `${nice(v)}${unit}`;
      const kdSeed = kind === 'lin' ? g0.kP * 0.3 : g0.kP * 5; // LemLib's example ratios (10/3 and 2/10)

      const underdamped = os > acc || cross >= 2;
      if (underdamped) {
        const strong = osPct > 0.15 || cross >= 3;
        rec.status = 'over';
        if (g0.kD <= 0) {
          c.kD = kdSeed;
          rec.reasons.push(`Overshooting by ${f(os)} (median) with kD = 0. Added kD = ${nice(c.kD)} to brake the robot as it approaches the target.`);
        } else {
          c.kD = g0.kD * (strong ? 1.5 : 1.25);
          rec.reasons.push(`Overshooting by ${f(os)} (${Math.round(osPct * 100)}% of the move, median) and crossing the target ${cross} time(s). Raised kD ${nice(g0.kD)} → ${nice(c.kD)} so it brakes harder near the target.`);
        }
        if (strong && (cross >= 3 || osPct > 0.25)) {
          c.kP = g0.kP * 0.85;
          rec.reasons.push(`The overshoot is large/oscillating, so kP also drops 15% (${nice(g0.kP)} → ${nice(c.kP)}).`);
        }
        if (g0.kI > 0) {
          c.kI = g0.kI * 0.6;
          c.windup = Math.max(acc, g0.windup * 0.5);
          rec.reasons.push(`kI is on: integral windup adds overshoot. Lowered kI to ${nice(c.kI)} and the windup range to ${nice(c.windup)}${unit}.`);
        }
        if (coast > acc && coast > os * 0.4) {
          rec.reasons.push(`About ${f(coast)} of the movement happens AFTER LemLib ends the motion (the robot coasts). Set the drivetrain brake mode to brake/hold, e.g. chassis.setBrakeMode(pros::E_MOTOR_BRAKE_HOLD) — PID gains can't fix coasting.`);
        }
        if (sat > 0.5) {
          rec.reasons.push(`The drive is at full power ${Math.round(sat * 100)}% of the time, so the overshoot is mostly momentum. If more kD isn't enough, lower maxSpeed for these motions${kind === 'lin' ? ' or use a slew rate' : ''}.`);
        }
      } else if (short > acc) {
        rec.status = 'under';
        if (sat < 0.4) {
          c.kP = g0.kP * (short > 3 * acc ? 1.3 : 1.15);
          rec.reasons.push(`Stopping ${f(short)} short of the target (median) without overshooting. Raised kP ${nice(g0.kP)} → ${nice(c.kP)} so it pushes harder near the target.`);
        } else {
          rec.reasons.push(`Stopping ${f(short)} short even though the motors are maxed ${Math.round(sat * 100)}% of the time: check that maxSpeed isn't limiting it and that the timeout is long enough.`);
        }
        if (largeExits >= 0.5) {
          rec.reasons.push(`Most of these motions ended on the LARGE error exit (within ${g0.largeError}${unit} for ${g0.largeTimeout} ms), i.e. LemLib gave up while still short. The higher kP should fix it; otherwise lower largeError.`);
        } else if (smallExits >= 0.5 && g0.smallError > acc) {
          c.smallError = acc;
          rec.reasons.push(`They ended on the small error exit, but your small error range (${g0.smallError}${unit}) is looser than your accuracy target (${acc}${unit}), so LemLib calls it "done" too early. Tightened it to ${acc}${unit}.`);
        }
        if (short > 2 * acc && g0.kI === 0) {
          const kI = 0.2 / Math.max(short, 0.1);
          const win = Math.min(Math.max(2 * short, g0.smallError), Math.max(g0.largeError, 2 * short));
          rec.optional = `If it is still short after this change, add a small integral: kI = ${nice(kI)} with anti windup = ${nice(win)} (the integral only builds within ${nice(win)}${unit} of the target).`;
        }
        if (timeouts >= 0.5) rec.reasons.push(`${Math.round(timeouts * 100)}% of these motions hit their timeout before finishing.`);
      } else if (Number.isFinite(settleTail) && settleTail > 400) {
        rec.status = 'slow';
        c.kP = g0.kP * 1.15;
        rec.reasons.push(`Accurate, but it creeps for ~${Math.round(settleTail)} ms between reaching 90% of the move and settling. Raised kP ${nice(g0.kP)} → ${nice(c.kP)} for a quicker finish.`);
      } else {
        rec.status = 'good';
        const miss = median(segs.map((x) => Math.abs(x.finalErr)));
        rec.reasons.push(`Accurate (median overshoot ${f(os)}, median final error ${f(miss)}) and settling quickly. Keep these values.`);
      }
      if (timeouts >= 0.5 && underdamped) {
        rec.reasons.push(`${Math.round(timeouts * 100)}% of these motions ran into their timeout — the oscillation keeps the exit conditions from triggering.`);
      }
      for (const k of CFG_KEYS) c[k] = nice(c[k]);
    }
    return result;
  }

  /** IMU vs odometry heading disagreement over the run (degrees). */
  function headingDrift(run) {
    let max = 0;
    const s0 = run.samples[0];
    if (!s0) return 0;
    const off = s0.th - s0.imu;
    for (const s of run.samples) max = Math.max(max, Math.abs(wrap180(s.th - s.imu - off)));
    return max;
  }

  g.PIDAnalysis = { DEFAULT_CFG, CFG_KEYS, parseLog, analyzeRun, recommend, headingDrift, nice, wrap180, sampleAt, isAngular };
})(typeof window !== 'undefined' ? window : globalThis);
