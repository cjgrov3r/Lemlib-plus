// Generates a SIMULATED robot log in the same format as ImuChassis::startPidLog, so the tuner
// can be tried without a robot. The physics is a rough model, not your real robot.
(function (g) {
  'use strict';

  function simulateLog(cfg) {
    const lines = [];
    const DT = 10, LOG = 20;
    const VMAX = 70; // in/s at full power
    const WMAX = 480; // deg/s at full power (turning in place)
    let t = 1000, x = 0, y = 0, th = 0, v = 0, w = 0, lv = 0, rv = 0;
    let rand = 12345;
    const noise = (a) => { rand = (rand * 16807) % 2147483647; return ((rand / 2147483647) - 0.5) * a; };
    const log = () => lines.push(`@T,${t},${x.toFixed(2)},${y.toFixed(2)},${th.toFixed(2)},${(th + noise(0.2)).toFixed(2)},${Math.round(lv)},${Math.round(rv)}`);
    lines.push(`@R,${t}`);
    for (const k of ['lin', 'ang']) {
      const c = cfg[k];
      lines.push(`@C,${k},${c.kP},${c.kI},${c.kD},${c.windup},${c.smallError},${c.smallTimeout},${c.largeError},${c.largeTimeout},${c.slew}`);
    }
    const step = (driveCmd, turnCmd, coast) => {
      // first-order motor response; coasting (motors off) decays more slowly
      const tauV = coast ? 0.35 : 0.13, tauW = coast ? 0.18 : 0.09;
      v += ((driveCmd / 127) * VMAX - v) * Math.min(1, DT / 1000 / tauV);
      w += ((turnCmd / 127) * WMAX - w) * Math.min(1, DT / 1000 / tauW);
      if (coast) { v *= 0.985; w *= 0.97; }
      th += (w * DT) / 1000;
      const r = (th * Math.PI) / 180;
      x += (Math.sin(r) * v * DT) / 1000;
      y += (Math.cos(r) * v * DT) / 1000;
      lv = coast ? 0 : ((driveCmd + turnCmd) / 127) * 12000;
      rv = coast ? 0 : ((driveCmd - turnCmd) / 127) * 12000;
      t += DT;
      if (t % LOG === 0) log();
    };
    const idle = (ms) => { for (let i = 0; i < ms / DT; i++) step(0, 0, true); };

    // LemLib-style PID: derivative is the change in error per 10 ms loop
    function pidLoop(c, errFn, apply, timeout, maxSpeed) {
      let prev = errFn(), integral = 0, out = 0, prevOut = 0;
      let smallStart = -1, largeStart = -1;
      const t0 = t;
      while (t - t0 < timeout) {
        const e = errFn();
        integral += e;
        if (c.windup !== 0 && Math.abs(e) > c.windup) integral = 0;
        if (Math.sign(e) !== Math.sign(prev)) integral = 0;
        out = c.kP * e + c.kI * integral + c.kD * (e - prev);
        prev = e;
        out = Math.max(-maxSpeed, Math.min(maxSpeed, out));
        if (c.slew > 0 && Math.abs(out) > Math.abs(prevOut) && Math.abs(out - prevOut) > c.slew) {
          out = prevOut + Math.sign(out - prevOut) * c.slew;
        }
        prevOut = out;
        // exit conditions
        if (Math.abs(e) < c.smallError) { if (smallStart < 0) smallStart = t; if (t - smallStart > c.smallTimeout) break; } else smallStart = -1;
        if (Math.abs(e) < c.largeError) { if (largeStart < 0) largeStart = t; if (t - largeStart > c.largeTimeout) break; } else largeStart = -1;
        apply(out);
      }
      lines.push(`@E,${t}`);
    }

    function moveToPoint(tx, ty, timeout = 3000, maxSpeed = 127) {
      lines.push(`@M,${t},moveToPoint,${tx},${ty},nan,${timeout},1,${maxSpeed},0,0.00`);
      const dirX = tx - x, dirY = ty - y, L = Math.hypot(dirX, dirY);
      th = (Math.atan2(dirX, dirY) * 180) / Math.PI; // assume we're already facing it
      const ux = dirX / L, uy = dirY / L;
      pidLoop(cfg.lin, () => (tx - x) * ux + (ty - y) * uy, (out) => step(out, 0, false), timeout, maxSpeed);
      idle(400);
    }
    function turnToHeading(target, timeout = 1500, maxSpeed = 127) {
      lines.push(`@M,${t},turnToHeading,nan,nan,${target},${timeout},1,${maxSpeed},0,0.00`);
      const err = () => { let e = ((target - th + 180) % 360 + 360) % 360 - 180; return e; };
      pidLoop(cfg.ang, err, (out) => step(0, out, false), timeout, maxSpeed);
      idle(400);
    }

    for (let i = 0; i < 15; i++) { t += LOG; log(); }
    moveToPoint(0, 36);
    turnToHeading(90);
    moveToPoint(30, 36);
    turnToHeading(225);
    moveToPoint(12, 18, 3000, 90);
    turnToHeading(0);
    moveToPoint(12, 44);
    return lines.join('\n') + '\n';
  }

  g.PIDDemo = { simulateLog };
})(typeof window !== 'undefined' ? window : globalThis);
