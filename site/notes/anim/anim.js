/* Shared parts of the animated figures: canvas + play / scrub controls, colours, and the model data. */
'use strict';
const A = (() => {
  const C = {};
  const readColors = () => {
    const s = getComputedStyle(document.documentElement);
    for (const k of ['bg', 'panel', 'ink', 'muted', 'line', 'soft', 'a', 'a-soft', 'b', 'b-soft', 'c', 'c-soft', 'd', 'd-soft'])
      C[k.replace('-s', 'S')] = s.getPropertyValue('--' + k).trim();
  };
  readColors();
  const figs = [];
  matchMedia('(prefers-color-scheme: dark)').addEventListener('change', () => { readColors(); figs.forEach(f => f.dirty = true); });
  const calm = matchMedia('(prefers-reduced-motion: reduce)').matches;

  /* fig(id, {h, period, draw(g, p, fig), drag(dx, dy), point(x, y, down), buttons, noTime})
     The canvas is 640 x h logical units; p runs 0..1 over `period` seconds.
     On narrow screens (phones) it is 360 units wide instead and f.narrow is true. A figure then either lays
     itself out for that width (narrow: {h}) or is drawn as usual and cut into pieces that are stacked
     vertically (narrow: {panels: [[x, y, w, h], ...]}); {h, panels} does both. grabs(x, y) tells whether a
     touch there drags something (otherwise it scrolls the page). */
  function fig(id, o) {
    const root = document.getElementById(id);
    const sc = document.createElement('div'); sc.className = 'scroll';
    const cv = document.createElement('canvas'); sc.appendChild(cv); root.appendChild(sc);
    cv.setAttribute('role', 'img'); cv.setAttribute('aria-label', root.dataset.label || '');
    const dpr = Math.min(2, devicePixelRatio || 1);
    const out = cv.getContext('2d'), off = document.createElement('canvas');
    let g = out, places = null, W = 640, H = o.h;
    const f = { p: calm ? 0.5 : 0, playing: !calm && !o.noTime, visible: false, dirty: true, cv, narrow: false };
    const layout = () => {
      f.narrow = !!o.narrow && root.clientWidth > 0 && root.clientWidth < 560;
      places = null; W = 640; H = o.h;
      if (f.narrow && o.narrow.panels) {
        let y = 0;
        places = o.narrow.panels.map(([sx, sy, sw, sh]) => {
          const k = Math.min(360 / sw, 1.25), q = {sx, sy, sw, sh, k, x: (360 - sw * k) / 2, y};
          y += sh * k + 8; return q;
        });
        W = 360; H = y;
        off.width = 640 * dpr * 1.25; off.height = (o.narrow.h || o.h) * dpr * 1.25;
        g = off.getContext('2d');
      } else {
        if (f.narrow) { W = 360; H = o.narrow.h; }
        g = out;
      }
      cv.width = Math.round(W * dpr); cv.height = Math.round(H * dpr);
      f.dirty = true;
    };
    const bar = document.createElement('div'); bar.className = 'ctrl'; root.appendChild(bar);
    let play, range;
    if (!o.noTime) {
      play = document.createElement('button'); play.type = 'button';
      const label = () => play.textContent = f.playing ? '一時停止' : '再生';
      play.onclick = () => { f.playing = !f.playing; label(); };
      label();
      range = document.createElement('input'); range.type = 'range'; range.min = 0; range.max = 1000; range.value = f.p * 1000;
      range.setAttribute('aria-label', '時間');
      range.oninput = () => { f.p = range.value / 1000; f.playing = false; label(); f.dirty = true; };
      bar.append(play, range);
    }
    for (const group of o.buttons || []) {
      const btns = group.items.map(([text, value]) => {
        const b = document.createElement('button'); b.type = 'button'; b.textContent = text;
        b.setAttribute('aria-pressed', String(value === group.value));
        b.onclick = () => { group.value = value; btns.forEach(x => x.setAttribute('aria-pressed', String(x === b))); group.set(value); f.dirty = true; };
        bar.appendChild(b); return b;
      });
      group.set(group.value);
    }
    /* pointer -> the coordinates the figure draws in */
    const pos = e => {
      const r = cv.getBoundingClientRect(), x = (e.clientX - r.left) * W / r.width, y = (e.clientY - r.top) * H / r.height;
      if (!places) return [x, y];
      const q = places.find(q => y < q.y + q.sh * q.k + 4) || places[places.length - 1];
      return [q.sx + (x - q.x) / q.k, q.sy + (y - q.y) / q.k];
    };
    if (o.drag || o.point) {
      cv.classList.add('drag');
      if (o.grabs) cv.addEventListener('touchstart', e => { if (o.grabs(...pos(e.touches[0]), f)) e.preventDefault(); }, {passive: false});
      let last = null;
      cv.addEventListener('pointerdown', e => { last = pos(e); cv.setPointerCapture(e.pointerId); o.point?.(...last, true, f); f.dirty = true; });
      cv.addEventListener('pointermove', e => {
        if (!last) return;
        const q = pos(e); o.drag?.(q[0] - last[0], q[1] - last[1]); o.point?.(...q, false, f); last = q; f.dirty = true;
      });
      const up = () => { last = null; o.up?.(); };
      cv.addEventListener('pointerup', up); cv.addEventListener('pointercancel', up);
    }
    f.render = dt => {
      if (f.playing) {
        f.p = (f.p + dt / o.period) % 1; range.value = f.p * 1000; f.dirty = true;
      }
      if (!f.dirty) return;
      f.dirty = false;
      const k = places ? dpr * 1.25 : dpr;
      g.setTransform(k, 0, 0, k, 0, 0);
      g.clearRect(0, 0, 640, 2000);
      g.font = '13px ' + 'IBM Plex Sans JP, Hiragino Sans, system-ui, sans-serif';
      g.lineWidth = 1; g.textAlign = 'left'; g.textBaseline = 'alphabetic';
      o.draw(g, f.p, f);
      if (places) {
        out.setTransform(dpr, 0, 0, dpr, 0, 0);
        out.clearRect(0, 0, W, H);
        for (const q of places) out.drawImage(off, q.sx * k, q.sy * k, q.sw * k, q.sh * k, q.x, q.y, q.sw * q.k, q.sh * q.k);
      }
    };
    layout();
    new ResizeObserver(() => { if (!!o.narrow && (root.clientWidth < 560) !== f.narrow) layout(); }).observe(root);
    new IntersectionObserver(es => { f.visible = es[0].isIntersecting; f.dirty = true; }, { rootMargin: '100px' }).observe(cv);
    figs.push(f);
    return f;
  }
  let prev = 0;
  const tick = t => {
    const dt = Math.min(0.05, (t - prev) / 1000 || 0); prev = t;
    for (const f of figs) if (f.visible) f.render(dt);
    requestAnimationFrame(tick);
  };
  requestAnimationFrame(tick);

  /* drawing helpers */
  const text = (g, s, x, y, color, align = 'left', font) => {
    g.save(); g.fillStyle = color || C.ink; g.textAlign = align; if (font) g.font = font; g.fillText(s, x, y); g.restore();
  };
  const mono = '12px IBM Plex Mono, ui-monospace, Menlo, monospace';
  const line = (g, x1, y1, x2, y2, color, w = 1, dash) => {
    g.save(); g.strokeStyle = color; g.lineWidth = w; if (dash) g.setLineDash(dash);
    g.beginPath(); g.moveTo(x1, y1); g.lineTo(x2, y2); g.stroke(); g.restore();
  };
  const dot = (g, x, y, r, color) => { g.fillStyle = color; g.beginPath(); g.arc(x, y, r, 0, 7); g.fill(); };
  const poly = (g, pts, fill, stroke, w = 1) => {
    g.beginPath(); pts.forEach((p, i) => i ? g.lineTo(p[0], p[1]) : g.moveTo(p[0], p[1])); g.closePath();
    if (fill) { g.fillStyle = fill; g.fill(); }
    if (stroke) { g.strokeStyle = stroke; g.lineWidth = w; g.stroke(); g.lineWidth = 1; }
  };
  const arrow = (g, x1, y1, x2, y2, color, w = 1.5) => {
    line(g, x1, y1, x2, y2, color, w);
    const a = Math.atan2(y2 - y1, x2 - x1);
    poly(g, [[x2, y2], [x2 - 8 * Math.cos(a - 0.45), y2 - 8 * Math.sin(a - 0.45)], [x2 - 8 * Math.cos(a + 0.45), y2 - 8 * Math.sin(a + 0.45)]], color);
  };
  const clamp = (x, a, b) => x < a ? a : x > b ? b : x;
  const ease = x => { x = clamp(x, 0, 1); return x * x * (3 - 2 * x); };

  /* model data (data.js), decoded on first use */
  let model;
  function data() {
    if (model) return model;
    const M = window.MMD;
    const bytes = s => Uint8Array.from(atob(s), c => c.charCodeAt(0));
    const i16 = s => new Int16Array(bytes(s).buffer), u16 = s => new Uint16Array(bytes(s).buffer);
    const f = s => Float32Array.from(i16(s), v => v / 100);
    model = Object.assign({}, M, {
      parent: i16(M.parent), flags: bytes(M.flags), rest: f(M.rest), clip: f(M.clip), pose: f(M.pose),
      vrest: f(M.vrest), vbone: u16(M.vbone), vweight: bytes(M.vweight), faces: u16(M.faces), fcol: u16(M.fcol),
      fuv: Float32Array.from(i16(M.fuv), v => v / 32), ftex: bytes(M.ftex), tex0: u16(M.tex0)
    });
    return model;
  }
  const rgb = (c, k = 1) => `rgb(${((c >> 11) * 255 / 31) * k | 0},${(((c >> 5) & 63) * 255 / 63) * k | 0},${((c & 31) * 255 / 31) * k | 0})`;

  /* orthographic view of model-space points (y up), turned by yaw about the vertical axis; returns
     [screen x, screen y, depth] with larger depth = farther */
  const turn = (x, y, z, yaw, cx, cy, s, ymid) => {
    const c = Math.cos(yaw), n = Math.sin(yaw), rx = x * c + z * n, rz = -x * n + z * c;
    return [cx + rx * s, cy - (y - ymid) * s, rz];
  };

  /* painter's-algorithm drawing of mesh faces: pts[v] = [x, y, depth]; color(i) -> css colour */
  function paint(g, faces, list, pts, color) {
    const order = list.filter(i => window.MMD && data().fcol[i] !== 0xF81F).map(i => [i, pts[faces[3 * i]][2] + pts[faces[3 * i + 1]][2] + pts[faces[3 * i + 2]][2]]).sort((a, b) => b[1] - a[1]);
    for (const [i] of order) {
      const a = pts[faces[3 * i]], b = pts[faces[3 * i + 1]], c = pts[faces[3 * i + 2]], col = color(i);
      g.fillStyle = col; g.strokeStyle = col; g.lineWidth = 0.6;
      g.beginPath(); g.moveTo(a[0], a[1]); g.lineTo(b[0], b[1]); g.lineTo(c[0], c[1]); g.closePath(); g.fill(); g.stroke();
    }
    g.lineWidth = 1;
  }

  /* the walk of RasterTri::setup + draw: rows [y, left, right) of a snapped triangle (screen clip left to the caller).
     Points may carry u, v as [x, y, u, v]; they are walked down the left edge */
  function walk(pts) {
    const s = pts.map(p => [Math.trunc(p[0] + 0.5), Math.trunc(p[1] + 0.5), p[2] || 0, p[3] || 0]).sort((a, b) => a[1] - b[1]);
    const [a, b, c] = s;
    const slope = (p, q, k = 0) => q[1] !== p[1] ? (q[k] - p[k]) / (q[1] - p[1]) : 0;
    const edge = (p, q) => [slope(p, q, 0), slope(p, q, 2), slope(p, q, 3)];
    const dab = edge(a, b), dbc = edge(b, c), dac = edge(a, c);
    const split = c[1] !== a[1] ? a[0] + dac[0] * (b[1] - a[1]) : c[0];
    const midRight = b[0] >= split, flatTop = a[1] === b[1];
    const long = [a[0], a[2], a[3]];
    let short = flatTop ? [b[0], b[2], b[3]] : [a[0], a[2], a[3]], ds = flatTop ? dbc : dab;
    const rows = [];
    for (let y = a[1]; y <= c[1]; y++) {
      const L = midRight ? long : short, R = midRight ? short : long;
      const xl = L[0], xr = R[0], dL = midRight ? dac : ds, dR = midRight ? ds : dac;
      rows.push({y, xl, xr, u: L[1], v: L[2], sx: Math.trunc(xl - 0.01), ex: Math.trunc(xr + 0.01),
                 dl: dL[0], dr: dR[0], dul: dL[1], dvl: dL[2], lower: y >= b[1]});
      if (y === b[1] && !flatTop) ds = dbc;
      for (let k = 0; k < 3; k++) { long[k] += dac[k]; short[k] += ds[k]; }
    }
    /* u, v step of one pixel to the right: constant over the triangle */
    const ax = b[0] - a[0], ay = b[1] - a[1], bx = c[0] - a[0], by = c[1] - a[1], den = ax * by - bx * ay;
    const gu = den ? ((b[2] - a[2]) * by - (c[2] - a[2]) * ay) / den : 0;
    const gv = den ? ((b[3] - a[3]) * by - (c[3] - a[3]) * ay) / den : 0;
    return {s, rows, midRight, dab, dbc, dac, ax, ay, bx, by, den, gu, gv};
  }

  return { C, fig, text, mono, line, dot, poly, arrow, clamp, ease, data, rgb, turn, paint, walk };
})();
