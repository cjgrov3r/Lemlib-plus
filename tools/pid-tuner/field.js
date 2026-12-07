// Top-down V5RC "Override" (2026-27) field, drawn from the element positions VEX publishes for the
// VEXcode VR Override playground (GPS coordinates in mm, field centre = 0,0, +y = top of VEX's diagram,
// red alliance on the left). Units here: inches, origin at the field centre, +y up.
(function (g) {
  'use strict';
  const MM = 1 / 25.4;
  const HALF = 72; // 12 ft field -> +-72 in

  const GOALS = [
    { x: 0, y: 0, c: 'neutral' }, { x: -600, y: 1200, c: 'neutral' }, { x: -1200, y: 600, c: 'neutral' },
    { x: 1200, y: -600, c: 'neutral' }, { x: 600, y: -1200, c: 'neutral' },
    { x: -1200, y: -600, c: 'red' }, { x: -600, y: -1200, c: 'red' },
    { x: 600, y: 1200, c: 'blue' }, { x: 1200, y: 600, c: 'blue' },
  ];
  const TOGGLES = [{ x: 0, y: 1780, v: false }, { x: 0, y: -1780, v: false }, { x: 1780, y: 0, v: true }, { x: -1780, y: 0, v: true }];
  const LOADERS = [{ x: -1740, y: 1490 }, { x: -1740, y: -1490 }, { x: 1740, y: 1490 }, { x: 1740, y: -1490 }];

  // The official VEX diagram (field/vex-override-diagram.png, from api.vex.com) for the "VEX diagram" background.
  // Calibrated from its labelled goals: field centre at pixel (497.5, 498), 0.2705 px per mm.
  const DIAGRAM = { src: 'field/vex-override-diagram.png', cx: 497.5, cy: 498, pxPerIn: 0.2705 * 25.4, img: null };

  function loadDiagram(onload) {
    if (DIAGRAM.img) return DIAGRAM.img;
    const img = new Image();
    img.onload = onload;
    img.src = DIAGRAM.src;
    DIAGRAM.img = img;
    return img;
  }

  /**
   * @param ctx canvas context already transformed so that 1 unit = 1 inch, +y up, origin = field centre
   * @param mode 'drawn' | 'diagram' | 'grid'
   */
  function drawField(ctx, mode, px) {
    ctx.save();
    if (mode === 'diagram' && DIAGRAM.img && DIAGRAM.img.complete && DIAGRAM.img.naturalWidth) {
      const k = 1 / DIAGRAM.pxPerIn;
      ctx.scale(1, -1); // images are y-down
      ctx.drawImage(DIAGRAM.img, -DIAGRAM.cx * k, -DIAGRAM.cy * k, DIAGRAM.img.naturalWidth * k, DIAGRAM.img.naturalHeight * k);
      ctx.restore();
      return;
    }
    // foam tiles
    for (let i = 0; i < 6; i++) {
      for (let j = 0; j < 6; j++) {
        ctx.fillStyle = mode === 'grid' ? ((i + j) % 2 ? '#1d2229' : '#20262e') : ((i + j) % 2 ? '#8e9297' : '#999da2');
        ctx.fillRect(-HALF + i * 24, -HALF + j * 24, 24, 24);
      }
    }
    ctx.lineWidth = 1 / px;
    ctx.strokeStyle = mode === 'grid' ? '#2e3640' : 'rgba(255,255,255,0.18)';
    for (let i = 1; i < 6; i++) {
      line(ctx, -HALF + i * 24, -HALF, -HALF + i * 24, HALF);
      line(ctx, -HALF, -HALF + i * 24, HALF, -HALF + i * 24);
    }
    if (mode !== 'grid') {
      // white tape
      ctx.strokeStyle = '#f4f4f4';
      ctx.lineWidth = 1.6;
      ctx.lineCap = 'butt';
      poly(ctx, [[0, 600], [600, 0], [0, -600], [-600, 0]].map(mm), true);
      line(ctx, ...mm2(1510, 1510), ...mm2(304, 304));
      line(ctx, ...mm2(-1510, -1510), ...mm2(-304, -304));
      for (const off of [-1.3, 1.3]) {
        const o = off / Math.SQRT2;
        line(ctx, -1530 * MM + o, 1530 * MM + o, -304 * MM + o, 304 * MM + o);
        line(ctx, 304 * MM + o, -304 * MM + o, 1530 * MM + o, -1530 * MM + o);
      }
      // alliance starting corners
      ctx.lineWidth = 1.4;
      for (const sy of [1, -1]) {
        ctx.strokeStyle = '#e5484d';
        poly(ctx, [[-1504, 1829 * sy], [-1504, 1174 * sy], [-1829, 1174 * sy]].map(mm), false);
        ctx.strokeStyle = '#3a8ee6';
        poly(ctx, [[1504, 1829 * sy], [1504, 1174 * sy], [1829, 1174 * sy]].map(mm), false);
      }
      // toggles on the walls
      ctx.fillStyle = '#f2d33c';
      for (const t of TOGGLES) {
        const [x, y] = mm([t.x, t.y]);
        if (t.v) ctx.fillRect(x - 1.25, y - 13, 2.5, 26); else ctx.fillRect(x - 13, y - 1.25, 26, 2.5);
      }
      // loaders
      ctx.strokeStyle = '#555b63';
      ctx.lineWidth = 0.8;
      for (const l of LOADERS) {
        const [x, y] = mm([l.x, l.y]);
        ctx.strokeRect(x - 2.5, y - 3, 5, 6);
      }
      // goals
      for (const gl of GOALS) {
        const [x, y] = mm([gl.x, gl.y]);
        octagon(ctx, x, y, 4.3);
        ctx.fillStyle = gl.c === 'red' ? '#c9383d' : gl.c === 'blue' ? '#2f7fd1' : '#3a3e44';
        ctx.fill();
        ctx.lineWidth = 0.7;
        ctx.strokeStyle = '#1b1d20';
        ctx.stroke();
        ctx.beginPath();
        ctx.arc(x, y, 1.3, 0, Math.PI * 2);
        ctx.fillStyle = '#16181b';
        ctx.fill();
      }
    }
    // perimeter
    ctx.lineWidth = 2;
    ctx.strokeStyle = mode === 'grid' ? '#4a5563' : '#e8e8e8';
    ctx.strokeRect(-HALF, -HALF, 2 * HALF, 2 * HALF);
    ctx.restore();
  }

  const mm = ([x, y]) => [x * MM, y * MM];
  const mm2 = (x, y) => [x * MM, y * MM];
  function line(ctx, x1, y1, x2, y2) { ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke(); }
  function poly(ctx, pts, close) {
    ctx.beginPath();
    pts.forEach(([x, y], i) => (i ? ctx.lineTo(x, y) : ctx.moveTo(x, y)));
    if (close) ctx.closePath();
    ctx.stroke();
  }
  function octagon(ctx, x, y, r) {
    ctx.beginPath();
    for (let i = 0; i < 8; i++) {
      const a = Math.PI / 8 + (i * Math.PI) / 4;
      const px = x + r * Math.cos(a), py = y + r * Math.sin(a);
      i ? ctx.lineTo(px, py) : ctx.moveTo(px, py);
    }
    ctx.closePath();
  }

  g.PIDField = { drawField, loadDiagram, HALF };
})(window);
