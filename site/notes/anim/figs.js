/* Figures used both by their chapter page and by the long animation on the overview page.
   Each is the options object of A.fig(): FIGS.name = {h, period, draw(g, p, F), ...}. Needs data.js and anim.js. */
'use strict';
const FIGS = {};
(() => {
const {C, text, mono, line, arrow, poly, dot, clamp, ease} = A;
const M = A.data();
const walk = A.walk;

/* texture 0 as a canvas, and its texel (u, v) (texture 1 is the same picture with a transparent colour key) */
const texCanvas = (() => {
  const c = document.createElement('canvas'); c.width = c.height = 256;
  const g = c.getContext('2d'), img = g.createImageData(256, 256), px = new Uint32Array(img.data.buffer);
  for (let i = 0; i < 65536; i++) {
    const t = M.tex0[i];
    px[i] = 0xff000000 | (((t & 31) * 255 / 31) << 16) | ((((t >> 5) & 63) * 255 / 63) << 8) | ((t >> 11) * 255 / 31);
  }
  g.putImageData(img, 0, 0);
  return c;
})();
const texel = (u, v) => A.rgb(M.tex0[(u & 255) + ((v & 255) << 8)]);
FIGS.texCanvas = texCanvas; FIGS.texel = texel;

/* ---- the whole frame ---- (a function of the posed vertices: the long animation also draws other poses) */
const frameBlock = posed => {
  const W = 240, H = 320, N = 40, scr = [], V = M.view, P = M.proj;
  const mul = (m, x, y, z, w) => [0, 1, 2, 3].map(r => m[r] * x + m[4 + r] * y + m[8 + r] * z + m[12 + r] * w);
  for (let v = 0; v < M.nv; v++) {
    const c = mul(P, ...mul(V, posed[3 * v], posed[3 * v + 1], posed[3 * v + 2], 1));
    scr.push([c[0] / c[3] * W + W / 2, c[1] / c[3] * H + H / 2, c[2] / c[3], c[3]]);
  }
  const bins = Array.from({length: H / N}, () => []);
  let culled = 0;
  for (let i = 0; i < M.nf; i++) {
    const [a, b, c] = [0, 1, 2].map(j => scr[M.faces[3 * i + j]]);
    const off = (a[0] < 0 && b[0] < 0 && c[0] < 0) || (a[0] >= W && b[0] >= W && c[0] >= W);
    if (off || (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) < 0) { culled++; continue; }
    const top = Math.min(a[1], b[1], c[1]);
    if (M.fcol[i] === 0xF81F) continue;   /* fully transparent */
    if (top > H || Math.min(a[3], b[3], c[3]) < 0.1) continue;
    bins[clamp(Math.ceil(top / N) - 1, 0, bins.length - 1)].push(i);
  }
  const order = bins.flatMap((l, b) => l.map(i => [i, b]));
  /* what the panel has received, and the buffers of the one band being drawn: raster() can only write there */
  const color = new Uint32Array(W * H), z = new Float32Array(W * H), over = new Uint8Array(W * H);
  const bc = new Uint32Array(W * N), bz = new Float32Array(W * N), bo = new Uint8Array(W * N), bt = new Uint8Array(W * N);
  const pool = new Map();   /* face -> the saved state of a triangle that ran past its band */
  let done = 0, band = 0, zmin = 1, zmax = 0;
  for (const q of scr) if (q[3] > 0.1) { zmin = Math.min(zmin, q[2]); zmax = Math.max(zmax, q[2]); }
  const clearBand = () => { bc.fill(0); bz.fill(2); bo.fill(0); bt.fill(0); };
  const reset = () => { color.fill(0); z.fill(2); over.fill(0); clearBand(); pool.clear(); done = 0; band = 0; };
  reset();
  const send = () => {      /* the finished band goes to the panel; its buffers are reused for the next */
    color.set(bc, band * N * W); z.set(bz, band * N * W); over.set(bo, band * N * W);
    clearBand(); band++;
  };
  /* RasterTri::setup: snap, sort by row, edge slopes. null: no area */
  function setup(i) {
    const [a, b, c] = [0, 1, 2].map(j => scr[M.faces[3 * i + j]]).map(q => [Math.trunc(q[0] + 0.5), Math.trunc(q[1] + 0.5), q[2]]);
    const den = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
    if (!den) return null;
    const gx = ((b[2] - a[2]) * (c[1] - a[1]) - (c[2] - a[2]) * (b[1] - a[1])) / den;
    const gy = ((c[2] - a[2]) * (b[0] - a[0]) - (b[2] - a[2]) * (c[0] - a[0])) / den;
    const [p, q, r] = [a, b, c].sort((m, n) => m[1] - n[1]);
    const slope = (m, n) => n[1] !== m[1] ? (n[0] - m[0]) / (n[1] - m[1]) : 0;
    const dac = slope(p, r), dab = slope(p, q), dbc = slope(q, r), flat = p[1] === q[1];
    const split = r[1] !== p[1] ? p[0] + dac * (q[1] - p[1]) : r[0];
    const col = M.fcol[i];
    return {y: p[1], end: r[1], mid: q[1], flat, midRight: q[0] >= split, long: p[0], short: flat ? q[0] : p[0],
            ds: flat ? dbc : dab, dac, dbc, a, gx, gy,
            rgba: (0xff000000 | ((col & 31) * 255 / 31 << 16) | (((col >> 5) & 63) * 255 / 63 << 8) | ((col >> 11) * 255 / 31)) >>> 0};
  }
  /* the span of the row the state stands on */
  const span = t => {
    const xl = t.midRight ? t.long : t.short, xr = t.midRight ? t.short : t.long;
    return [Math.max(0, Math.trunc(xl - 0.01)), Math.min(W, Math.trunc(xr + 0.01))];
  };
  /* RasterTri::draw: walk the rows up to the end of this band, leaving the state at the first row not drawn.
     true when the triangle has no rows left */
  function draw(t, resumed) {
    const top = band * N, limit = top + N;
    while (t.y <= t.end && t.y < limit) {
      if (t.y >= top) {   /* rows above the screen are only stepped over */
        const [sx, ex] = span(t);
        for (let x = sx; x < ex; x++) {
          const d = t.a[2] + t.gx * (x + 0.5 - t.a[0]) + t.gy * (t.y - t.a[1]), k = (t.y - top) * W + x;
          if (d < bz[k]) { bz[k] = d; bc[k] = t.rgba; bt[k] = resumed ? 1 : 0; if (bo[k] < 255) bo[k]++; }
        }
      }
      if (t.y === t.mid && !t.flat) t.ds = t.dbc;
      t.long += t.dac; t.short += t.ds; t.y++;
    }
    return t.y > t.end;
  }
  function raster(e) {
    while (band < e.b) send();
    const t = e.cont ? pool.get(e.i) : setup(e.i);
    if (!t) return;
    if (draw(t, e.cont)) pool.delete(e.i); else pool.set(e.i, t);
  }
  /* events in device order: per band, the continuing triangles first, then the band's list */
  const bottom = i => Math.max(...[0, 1, 2].map(j => Math.trunc(scr[M.faces[3 * i + j]][1] + 0.5)));
  const ev = [];
  let carried = [];
  bins.forEach((list, b) => {
    for (const i of carried) ev.push({i, b, cont: true});
    const next = carried.filter(i => bottom(i) >= (b + 1) * N);
    for (const i of list) { if (bottom(i) >= (b + 1) * N) next.push(i); ev.push({i, b, cont: false}); }
    carried = next;
  });
  let total = 0;
  for (const e of ev) { e.t = total; total += e.cont ? 3 : 1; }
  /* the wireframe shown before anything is painted, hidden lines removed: first the depth of the finished
     picture (3 x finer than the screen), then every edge only where nothing lies in front of it */
  const wire = (() => {
    const K = 3, w = W * K, h = H * K, depth = new Float32Array(w * h).fill(2);
    const faces = bins.flat().map(i => [0, 1, 2].map(j => {
      const q = scr[M.faces[3 * i + j]];   /* where raster() puts this vertex: it samples at (x + 1, y) */
      return [(Math.trunc(q[0] + 0.5) - 0.5) * K, (Math.trunc(q[1] + 0.5) + 0.5) * K, q[2]];
    }));
    for (const [a, b, c] of faces) {
      const den = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
      if (!den) continue;
      for (let y = Math.max(0, Math.floor(Math.min(a[1], b[1], c[1]))); y <= Math.min(h - 1, Math.max(a[1], b[1], c[1])); y++)
        for (let x = Math.max(0, Math.floor(Math.min(a[0], b[0], c[0]))); x <= Math.min(w - 1, Math.max(a[0], b[0], c[0])); x++) {
          const s = ((x - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (y - a[1])) / den;
          const t = ((b[0] - a[0]) * (y - a[1]) - (x - a[0]) * (b[1] - a[1])) / den;
          if (s < 0 || t < 0 || s + t > 1) continue;
          const d = a[2] + s * (b[2] - a[2]) + t * (c[2] - a[2]), k = y * w + x;
          if (d < depth[k]) depth[k] = d;
        }
    }
    const cv = document.createElement('canvas'); cv.width = w; cv.height = h;
    const cg = cv.getContext('2d'), im = cg.createImageData(w, h), out = new Uint32Array(im.data.buffer);
    const eps = (zmax - zmin) * 0.004;
    /* the farthest depth next to (x, y): an edge sample belongs to its own face even if it falls just outside */
    const behind = (x, y) => {
      let m = 0;
      for (let j = -1; j <= 1; j++) for (let i = -1; i <= 1; i++) {
        const xx = x + i, yy = y + j;
        m = Math.max(m, xx < 0 || yy < 0 || xx >= w || yy >= h ? 2 : depth[yy * w + xx]);
      }
      return m;
    };
    for (const f of faces) for (let e = 0; e < 3; e++) {
      const a = f[e], b = f[(e + 1) % 3], n = Math.ceil(Math.max(Math.abs(b[0] - a[0]), Math.abs(b[1] - a[1]))) || 1;
      for (let i = 0; i <= n; i++) {
        const t = i / n, x = Math.round(a[0] + (b[0] - a[0]) * t), y = Math.round(a[1] + (b[1] - a[1]) * t);
        if (x < 0 || y < 0 || x >= w - 1 || y >= h - 1 || a[2] + (b[2] - a[2]) * t > behind(x, y) + eps) continue;
        const k = y * w + x;
        out[k] = out[k + 1] = out[k + w] = out[k + w + 1] = 0xff8a7660;   /* ABGR */
      }
    }
    cg.putImageData(im, 0, 0);
    return cv;
  })();
  const off = document.createElement('canvas'); off.width = W; off.height = H;
  const og = off.getContext('2d'), img = og.createImageData(W, H), px = new Uint32Array(img.data.buffer);
  let view = 'color';
  const heat = [0, 0xffb07040, 0xff60a040, 0xff30c0e0, 0xff3080f0, 0xff3030d0];
  const opts = {h: 480, period: 40, narrow: {h: 650},
    buttons: [{value: 'color', set: v => view = v, items: [['色', 'color'], ['奥行き (Z)', 'z'], ['重ね塗り', 'over']]},
              {value: 40, set: v => opts.period = v, items: [['速い', 40], ['ゆっくり', 200], ['1枚ずつ', 1500]]}],
    draw(g, p, F) {
      const nw = F.narrow;
      const T = p * (total + 60);
      /* flight time in events: about 0.6 s of screen time */
      const D = clamp(total / opts.period * 0.6, 0.9, 40);
      if (done > 0 && ev[done - 1].t + (ev[done - 1].cont ? 0 : D) > T) reset();
      while (done < ev.length && ev[done].t + (ev[done].cont ? 0 : D) <= T) {
        raster(ev[done++]);
      }
      if (done >= ev.length) while (band < H / N) send();
      /* the panel, plus the band buffer where it will go; while the continuations are being drawn, the pixels
         they write are tinted yellow */
      const resuming = done < ev.length && ev[done].cont;
      for (let k = 0; k < W * H; k++) {
        const m = k - band * N * W, here = m >= 0 && m < W * N;
        const d = here ? bz[m] : z[k];
        if (d > 1.5) px[k] = 0;
        else if (view === 'color') {
          let c = here ? bc[m] : color[k];
          if (resuming && here && bt[m]) c = (0xff000000 | ((c >> 16 & 255) * 0.35 + 48) << 16 | ((c >> 8 & 255) * 0.35 + 137) << 8 | ((c & 255) * 0.35 + 166)) >>> 0;
          px[k] = c;
        }
        else if (view === 'z') { const s = 255 - clamp((d - zmin) / (zmax - zmin), 0, 1) * 200 | 0; px[k] = 0xff000000 | s << 16 | s << 8 | s; }
        else px[k] = heat[Math.min(5, here ? bo[m] : over[k])];
      }
      og.putImageData(img, 0, 0);
      const ox = nw ? 7 : 40, oy = nw ? 46 : 10, S = nw ? 346 / W : 460 / H;
      g.fillStyle = '#10141a'; g.fillRect(ox, oy, W * S, H * S);
      /* the wireframe lies underneath: painted pixels fill it in */
      g.drawImage(wire, ox, oy, W * S, H * S);
      g.imageSmoothingEnabled = false; g.drawImage(off, ox, oy, W * S, H * S); g.imageSmoothingEnabled = true;
      const finished = done >= ev.length, cur = finished ? null : ev[done];
      const now = cur ? cur.b : -1;
      for (let b = 0; b <= H / N; b++) line(g, ox, oy + b * N * S, ox + W * S, oy + b * N * S, '#ffffff30');
      if (now >= 0) {
        g.strokeStyle = C.a; g.lineWidth = 2; g.strokeRect(ox, oy + now * N * S, W * S, N * S); g.lineWidth = 1;
      }
      /* every saved state, drawn where it will go on: the span of its next row */
      for (const t of pool.values()) {
        const [sx, ex] = span(t);
        if (t.y < H && ex > sx) { g.fillStyle = '#ffd24a'; g.fillRect(ox + sx * S, oy + t.y * S - 1, (ex - sx) * S, 2.5); }
      }
      const src = nw ? [180, oy + H * S + 30] : [405, 10 + (Math.max(0, now) + 0.5) * N * S];
      const outline = (pts, e) => {   /* solid inside the band, dashed below it */
        const yb = oy + (e.b + 1) * N * S, color = e.cont ? '#ffd24a' : '#fff';
        g.save(); g.beginPath(); g.rect(0, 0, 640, yb); g.clip(); poly(g, pts, null, color); g.restore();
        g.save(); g.beginPath(); g.rect(0, yb, 640, 800); g.clip(); g.setLineDash([3, 3]); poly(g, pts, null, color); g.restore();
      };
      const corners = i => [0, 1, 2].map(j => { const q = scr[M.faces[3 * i + j]]; return [ox + q[0] * S, oy + q[1] * S]; });
      if (cur && cur.cont) {
        for (let k = done; k < Math.min(ev.length, done + 6) && ev[k].cont && ev[k].t <= T; k++) outline(corners(ev[k].i), ev[k]);
      }
      let flying = 0;
      for (let k = done; k < ev.length && ev[k].t <= T; k++) {
        const e = ev[k];
        if (e.cont || ++flying > 40) continue;
        const f = ease((T - e.t) / D), pts = corners(e.i).map(q => [src[0] + (q[0] - src[0]) * f, src[1] + (q[1] - src[1]) * f]);
        /* outline only: the pixels on the screen are what raster() wrote, and it writes the band's rows alone */
        if (f > 0.97 || D < 3) outline(pts, e); else poly(g, pts, null, '#fff');
      }
      if (now >= 0) dot(g, src[0], src[1], 7, C.a);
      if (nw) {
        text(g, cur ? (cur.cont ? '前の帯からの続き' : '帯' + (now + 1) + ' の名簿から拾う') : '完成', 8, 18, cur && cur.cont ? C.d : C.a);
        text(g, '続きとして保持 ' + pool.size, 8, 38, C.ink, 'left', mono);
        text(g, '捨てた面 ' + culled, 352, 38, C.muted, 'right', mono);
        const y = oy + H * S + 66;
        bins.forEach((l, b) => {
          const x = 8 + b * 43.5;
          g.fillStyle = b === now ? C.aSoft : C.soft; g.fillRect(x, y, 40, 40);
          text(g, '帯' + (b + 1), x + 20, y + 16, b === now ? C.a : C.muted, 'center');
          text(g, l.length, x + 20, y + 33, C.ink, 'center', mono);
        });
        text(g, '各帯の名簿の枚数', 8, y + 58, C.muted);
        return;
      }
      bins.forEach((l, b) => {
        const y = oy + b * N * S;
        text(g, '帯' + (b + 1) + ' の名簿', 420, y + 24, b === now ? C.a : C.muted);
        g.fillStyle = b === now ? C.a : C.line; g.fillRect(420, y + 33, l.length / 7, 10);
        text(g, l.length, 426 + l.length / 7, y + 43, C.muted, 'left', mono);
      });
      text(g, cur ? (cur.cont ? '前の帯からの続き' : '名簿から拾う') : '完成', 630, 24, cur && cur.cont ? C.d : C.a, 'right');
      text(g, '続きとして保持 ' + pool.size, 630, 46, C.ink, 'right', mono);
      text(g, '捨てた面 ' + culled, 630, 472, C.muted, 'right', mono);
    }};
  /* opts is the chapter page's figure */
  /* the finished picture of the frame, for the long animation */
  const final = () => {
    reset();
    for (const e of ev) raster(e);
    while (band < H / N) send();
    const cv = document.createElement('canvas'); cv.width = W; cv.height = H;
    const cg = cv.getContext('2d'), im = cg.createImageData(W, H);
    new Uint32Array(im.data.buffer).set(color);
    cg.putImageData(im, 0, 0);
    reset();
    return cv;
  };
  /* the picture part way: element b * per + s is band b with s / per of its triangles drawn, unpainted
     pixels left clear. The same rasterizer, stopped at those points */
  let kept = null;
  const steps = (per = 8) => {
    if (kept) return kept;
    const snap = () => {
      const cv = document.createElement('canvas'); cv.width = W; cv.height = H;
      const cg = cv.getContext('2d'), im = cg.createImageData(W, H), out = new Uint32Array(im.data.buffer);
      out.set(color);
      if (band < H / N) for (let k = 0; k < W * N; k++) if (bc[k]) out[band * N * W + k] = bc[k];
      cg.putImageData(im, 0, 0);
      return cv;
    };
    reset();
    kept = [snap()];
    for (let b = 0; b < H / N; b++) {
      while (band < b) send();
      const list = ev.filter(e => e.b === b);
      for (let s = 1, i = 0; s <= per; s++) {
        while (i < Math.round(list.length * s / per)) raster(list[i++]);
        kept.push(snap());
      }
    }
    reset();
    return kept;
  };
  return {opts, data: {W, H, scr, bins, order, final, wire, steps}};
};
{
  const main = frameBlock(M.pose);
  FIGS.frame = main.opts; FIGS.frameData = main.data;
  FIGS.frameFor = posed => frameBlock(posed).data;
}

/* ---- back-face culling on the turning model ---- */
{
  let drag = 0, fixed = true, red = false;
  const list = Array.from({length: M.nf}, (_, i) => i).filter(i => M.fcol[i] !== 0xF81F);
  let mx = 0, mz = 0; for (let v = 0; v < M.nv; v++) { mx += M.pose[3 * v] / M.nv; mz += M.pose[3 * v + 2] / M.nv; }
  const project = yaw => Array.from({length: M.nv}, (_, v) => A.turn(M.pose[3 * v] - mx, M.pose[3 * v + 1], M.pose[3 * v + 2] - mz, yaw, 210, 225, 20, 10));
  const cross = (pts, i) => {
    const a = pts[M.faces[3 * i]], b = pts[M.faces[3 * i + 1]], c = pts[M.faces[3 * i + 2]];
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
  };
  const YAW0 = Math.PI;   /* the camera side of this pose */
  const at0 = project(YAW0), back0 = new Uint8Array(M.nf);
  for (const i of list) back0[i] = cross(at0, i) < 0 ? 1 : 0;
  /* the face shown enlarged: a large one on the front of the body */
  const sample = list.filter(i => !back0[i]).sort((a, b) => cross(at0, b) - cross(at0, a))[12];
  /* where the enlarged face is on a 640 wide canvas at the front view */
  const box = [0, 1, 2].map(j => at0[M.faces[3 * sample + j]]);
  const sampleBox = [Math.min(...box.map(q => q[0])), Math.min(...box.map(q => q[1])),
                     Math.max(...box.map(q => q[0])) - Math.min(...box.map(q => q[0])), Math.max(...box.map(q => q[1])) - Math.min(...box.map(q => q[1]))];
  FIGS.cull = {sampleBox, h: 460, period: 12, drag: dx => drag += dx * 0.01, narrow: {h: 600},
    buttons: [{value: true, set: v => fixed = v, items: [['判定を固定', true], ['毎回判定', false]]},
              {value: false, set: v => red = v, items: [['裏は捨てる', false], ['裏を赤で表示', true]]}],
    draw(g, p, F) {
      const nw = F.narrow, ix = nw ? 100 : 520, iy = nw ? 490 : 180, tx = nw ? 265 : 520, ty = nw ? 455 : 300;
      const yaw = YAW0 + p * Math.PI * 2 + drag;
      /* phone: the same picture, scaled to 360 wide */
      /* the long animation draws it a little smaller, so that the twin tails stay on the canvas */
      const pts = project(yaw).map(q => nw ? [180 + (q[0] - 210) * 0.66, 215 + (q[1] - 225) * 0.66, q[2]]
                                           : F.ov ? [235 + (q[0] - 210) * 0.85, 232 + (q[1] - 225) * 0.85, q[2]] : q);
      const isBack = i => fixed ? back0[i] === 1 : cross(pts, i) < 0;
      const shown = red ? list : list.filter(i => !isBack(i));
      /* a kept face that has turned away shows its inside: drawn dark (only possible with a fixed judgement) */
      A.paint(g, M.faces, shown, pts, i => red && isBack(i) ? '#d9442f' : A.rgb(M.fcol[i], cross(pts, i) < 0 && !isBack(i) ? 0.35 : 1));
      const tri = [0, 1, 2].map(j => pts[M.faces[3 * sample + j]]);
      poly(g, tri, null, C.b, 2.5);
      /* enlarged: the sample face and its cross product */
      const cx = (tri[0][0] + tri[1][0] + tri[2][0]) / 3, cy = (tri[0][1] + tri[1][1] + tri[2][1]) / 3;
      const cx0 = [0, 1, 2].map(j => at0[M.faces[3 * sample + j]]);
      const size = Math.max(...cx0.map(q => Math.hypot(q[0] - cx0[0][0], q[1] - cx0[0][1])), 1);
      const k = 80 / size / (nw ? 0.66 : 1);
      const big = tri.map(q => [ix + (q[0] - cx) * k, iy + (q[1] - cy) * k]);
      const cr = cross(pts, sample) / (nw ? 0.66 * 0.66 : 1);
      line(g, cx, cy, nw ? ix : 440, nw ? iy - 70 : 180, C.b, 1, [4, 4]);
      poly(g, big, cr >= 0 ? C.aSoft : C.soft, cr >= 0 ? C.a : C.muted, 1.5);
      arrow(g, big[0][0], big[0][1], big[1][0], big[1][1], C.b, 2.5); arrow(g, big[0][0], big[0][1], big[2][0], big[2][1], C.c, 2.5);
      ['a', 'b', 'c'].forEach((s, j) => text(g, s, big[j][0] + 6, big[j][1] - 4));
      text(g, 'オレンジ枠の面を拡大', nw ? tx : 520, nw ? 420 : 60, C.muted, 'center');
      text(g, '外積 = ' + cr.toFixed(0), tx, ty, C.ink, 'center', mono);
      text(g, cr >= 0 ? 'いまは表向き' : 'いまは裏向き', tx, ty + 26, cr >= 0 ? C.a : C.muted, 'center');
      const nback = list.reduce((n, i) => n + (isBack(i) ? 1 : 0), 0);
      text(g, '捨てる面 ' + nback + ' / ' + list.length, tx, ty + 70, C.ink, 'center', mono);
      text(g, fixed ? '正面で判定した結果のまま回転' : '向きが変わるたびに判定', 12, 22);
      const turned = Math.round(((p * 360 + drag * 57.3) % 360 + 360) % 360);
      text(g, '回転 ' + turned + '°', 12, nw ? 590 : 446, C.muted, 'left', mono);
    }};
}

/* ---- scanline with a real face and its UVs ---- */
{
  const oy = 24, COLS = 24, ROWS = 17;
  let G = 15, ox = 8, TX = 376, TY = 24;
  const place = nw => { G = nw ? 14 : 15; ox = 8; TX = nw ? 52 : 376; TY = nw ? 310 : 24; };   /* phone: texture under the grid */
  const onTexture = (x, y) => x >= TX - 8 && x <= TX + 264 && y >= TY - 8 && y <= TY + 264;
  /* three places on the real texture; both the screen corners and these UVs can be dragged */
  const PRESETS = [[[32, 14], [64, 92], [4, 112]], [[214, 48], [248, 112], [178, 118]], [[96, 76], [136, 236], [40, 232]]];
  const start = [[10.3, 0.8], [22.6, 6.7], [2.4, 15.2]];
  let verts = start.map(v => v.slice()), uv = PRESETS[0].map(v => v.slice()), grab = -1, onTex = false;
  /* a real face of the frame (textures 0 and 1: the same picture; large and well shaped, fitting the grid), and the faces around it, drawn faint */
  let realFace = null, around = null;
  const pickReal = () => {
    if (realFace) return realFace;
    const D = FIGS.frameData;
    let best = -1, bestArea = 0;
    for (const [i] of D.order) {
      if (M.ftex[i] > 1) continue;
      const q = [0, 1, 2].map(j => D.scr[M.faces[3 * i + j]]), xs = q.map(v => v[0]), ys = q.map(v => v[1]);
      if (Math.max(...xs) - Math.min(...xs) > COLS - 3 || Math.max(...ys) - Math.min(...ys) > ROWS - 2) continue;
      const area = Math.abs((q[1][0] - q[0][0]) * (q[2][1] - q[0][1]) - (q[2][0] - q[0][0]) * (q[1][1] - q[0][1])) / 2;
      const e2 = [0, 1, 2].reduce((n, j) => n + (q[j][0] - q[(j + 1) % 3][0]) ** 2 + (q[j][1] - q[(j + 1) % 3][1]) ** 2, 0);
      const shape = 4 * Math.sqrt(3) * area / e2;      /* 1 for an equilateral triangle, near 0 for a sliver */
      const score = area * shape * shape;
      if (score > bestArea) { bestArea = score; best = i; }
    }
    const q = [0, 1, 2].map(j => D.scr[M.faces[3 * best + j]]);
    const xs = q.map(v => v[0]), ys = q.map(v => v[1]);   /* centred on the grid */
    const x0 = (Math.min(...xs) + Math.max(...xs) - COLS) / 2, y0 = (Math.min(...ys) + Math.max(...ys) - ROWS) / 2;
    const to = v => [v[0] - x0, v[1] - y0];
    around = [];
    for (const [i] of D.order) if (i !== best) {
      const r = [0, 1, 2].map(j => to(D.scr[M.faces[3 * i + j]]));
      if (r.some(v => v[0] > -3 && v[0] < COLS + 3 && v[1] > -3 && v[1] < ROWS + 3)) around.push([r, A.rgb(M.fcol[i])]);
    }
    return realFace = {x0, y0, verts: q.map(to), uv: [0, 1, 2].map(j => [M.fuv[best * 6 + j * 2], M.fuv[best * 6 + j * 2 + 1]])};
  };
  let faint = false;
  /* the texture panel shows texels u0..u0+S, v0..v0+S (the whole texture, or a close-up around the real face's UVs) */
  let U0 = 0, V0 = 0, S = 256, crop = null;   /* crop: [U0, V0, S] of the close-up */
  const tu = u => TX + (u - U0) * 256 / S, tv = v => TY + (v - V0) * 256 / S;
  const zoomTo = q => {
    const us = q.map(v => v[0]), vs = q.map(v => v[1]);
    S = Math.max(24, Math.ceil(Math.max(Math.max(...us) - Math.min(...us), Math.max(...vs) - Math.min(...vs)) * 1.8));
    U0 = clamp(Math.round((Math.min(...us) + Math.max(...us) - S) / 2), 0, 256 - S);
    V0 = clamp(Math.round((Math.min(...vs) + Math.max(...vs) - S) / 2), 0, 256 - S);
    crop = [U0, V0, S];
  };
  /* zoom 0..1 between the whole texture and the close-up: the size changes geometrically, the corner with it */
  const zoomTex = z => {
    if (!crop) return;
    S = 256 * Math.pow(crop[2] / 256, z);
    const k = (256 - S) / (256 - crop[2]);
    U0 = crop[0] * k; V0 = crop[1] * k;
  };
  /* zoom 0..1 from the whole frame to the pixels of the real face. A screen pixel (x, y) is the grid cell centred
     on (x + 1, y), the point the renderer tests; so the picture is put half a pixel right and half a pixel up */
  let frameCv = null;
  const zoomFrame = (g, zoom, alpha) => {
    const hx = G / 2, hy = -G / 2, bw = (COLS - 1) * G, bh = ROWS * G, bx = ox + hx, by = oy + hy;
    const s0 = Math.min(bw / 240, bh / 320) * 0.96, s = s0 * Math.pow(G / s0, zoom), k = (s - s0) / (G - s0);
    const c1x = realFace.x0 + (bx + bw / 2 - ox) / G, c1y = realFace.y0 + (by + bh / 2 - oy) / G;   /* the grid's centre, in screen pixels */
    const cx = 120 + (c1x - 120) * k, cy = 160 + (c1y - 160) * k;
    const at = (x, y) => [bx + bw / 2 + (x - cx) * s, by + bh / 2 + (y - cy) * s];
    frameCv ||= FIGS.frameData.final();
    const a0 = g.globalAlpha;
    g.save(); g.beginPath(); g.rect(bx, by, bw, bh); g.clip();
    g.globalAlpha = a0 * alpha;
    g.fillStyle = '#000'; g.fillRect(bx, by, bw, bh);
    g.imageSmoothingEnabled = s < 3;
    g.drawImage(frameCv, ...at(0.5, -0.5), 240 * s, 320 * s); g.imageSmoothingEnabled = true;
    /* the face, and where the grid will be */
    const V = realFace.verts.map(v => at(v[0] + realFace.x0, v[1] + realFace.y0));
    g.globalAlpha = a0 * alpha * clamp(zoom * 4, 0, 1);
    poly(g, V, null, '#fff', 3); poly(g, V, null, '#c2361f', 1.6);
    const [qx, qy] = at(realFace.x0 + 0.5, realFace.y0 - 0.5);
    g.strokeStyle = '#ffffffa0'; g.lineWidth = 1; g.strokeRect(qx, qy, (COLS - 1) * s, ROWS * s);
    g.restore();
  };
  FIGS.scan = {h: 520, period: 20, narrow: {h: 1012},
    /* the whole frame at the start of the zoom, as a rectangle on the figure */
    frameBox: nw => {
      place(nw);
      const bw = (COLS - 1) * G, bh = ROWS * G, s0 = Math.min(bw / 240, bh / 320) * 0.96;
      return [ox + G / 2 + bw / 2 - 120 * s0, oy - G / 2 + bh / 2 - 160 * s0, 240 * s0, 320 * s0];
    },
    real: () => { const r = pickReal(); verts = r.verts.map(v => v.slice()); uv = r.uv.map(v => v.slice()); faint = true; zoomTo(uv); },
    grabs: (x, y, F) => {
      place(F.narrow);
      return verts.some(v => Math.hypot(ox + v[0] * G - x, oy + v[1] * G - y) < 30) || uv.some(v => Math.hypot(tu(v[0]) - x, tv(v[1]) - y) < 30);
    },
    buttons: [{value: 0, set: v => { U0 = V0 = 0; S = 256; crop = null; uv = PRESETS[v].map(q => q.slice()); verts = start.map(q => q.slice()); },
               items: [['ヘッドセット', 0], ['顔', 1], ['髪', 2]]}],
    point: (x, y, down, F) => {
      place(F.narrow);
      if (down) {
        onTex = onTexture(x, y);
        const list = onTex ? uv.map(v => [tu(v[0]), tv(v[1])]) : verts.map(v => [ox + v[0] * G, oy + v[1] * G]);
        grab = -1;
        if (!onTex && (x > ox + COLS * G + 6 || y > oy + ROWS * G + 6)) return;
        list.forEach((v, i) => { if (grab < 0 || Math.hypot(v[0] - x, v[1] - y) < Math.hypot(list[grab][0] - x, list[grab][1] - y)) grab = i; });
      }
      if (grab < 0) return;
      if (onTex) uv[grab] = [Math.round(clamp(U0 + (x - TX) * S / 256, 0, 255)), Math.round(clamp(V0 + (y - TY) * S / 256, 0, 255))];
      else verts[grab] = [clamp((x - ox) / G, 0, COLS - 1), clamp((y - oy) / G, 0, ROWS - 1)];
    },
    draw(g, p, F) {
      const nw = F.narrow, zoom = F.zoom ?? 1;
      place(nw);
      if (crop) zoomTex(zoom);
      const near = ease((zoom - 0.8) / 0.2);   /* the grid, the cells and the arithmetic come in at the end of the zoom */
      const alpha0 = g.globalAlpha;
      if (zoom < 1 && realFace) zoomFrame(g, zoom, 1 - ease((zoom - 0.75) / 0.25));
      g.globalAlpha = alpha0 * near;
      const w = walk(verts.map((v, i) => [v[0], v[1], uv[i][0], uv[i][1]]));
      const {s, rows} = w, [a, b, c] = s;
      /* first third: the set-up arithmetic, step by step; then the rows */
      const step = p < 0.32 ? Math.floor(p / 0.08) : 4;
      const q = clamp((p - 0.34) / 0.62, 0, 1);
      const total = rows.reduce((n, r) => n + Math.max(0, r.ex - r.sx) + 3, 0);
      let budget = q * total, cur = null;
      /* the renderer tests pixel x of row y at the point (x + 1, y): the cell is centred there */
      const hx = G / 2, hy = -G / 2;
      for (let y = 0; y <= ROWS; y++) line(g, ox + hx, oy + hy + y * G, ox + hx + (COLS - 1) * G, oy + hy + y * G, C.line);
      for (let x = 0; x < COLS; x++) line(g, ox + hx + x * G, oy + hy, ox + hx + x * G, oy + hy + ROWS * G, C.line);
      if (faint && around) {
        g.save(); g.beginPath(); g.rect(ox + hx, oy + hy, (COLS - 1) * G, ROWS * G); g.clip(); g.globalAlpha *= 0.15;
        for (const [r, col] of around) poly(g, r.map(v => [ox + v[0] * G, oy + v[1] * G]), col, C.ink, 0.6);
        g.restore();
      }
      for (const r of rows) {
        const n = Math.max(0, r.ex - r.sx), fill = clamp(Math.floor(budget), 0, n);
        for (let i = 0; i < fill; i++) {
          g.fillStyle = texel(Math.floor(r.u + w.gu * (i + 0.5)), Math.floor(r.v + w.gv * (i + 0.5)));
          g.fillRect(ox + hx + (r.sx + i) * G, oy + hy + r.y * G, G, G);
          dot(g, ox + (r.sx + i + 1) * G, oy + r.y * G, 1.2, '#ffffffb0');
        }
        if (q > 0 && budget > 0 && budget < n + 3) cur = {r, fill};
        budget -= n + 3;
      }
      const V = s.map(v => [ox + v[0] * G, oy + v[1] * G]);
      poly(g, V, null, C.ink, 1.5);
      /* the edge whose slope is being computed */
      const edges = [[0, 2], [0, 1], [1, 2]];
      if (step < 3) line(g, V[edges[step][0]][0], V[edges[step][0]][1], V[edges[step][1]][0], V[edges[step][1]][1], C.b, 4);
      if (step === 3) arrow(g, ox + 2 * G, V[1][1], ox + 6 * G, V[1][1], C.b, 3);
      V.forEach((v, i) => { dot(g, v[0], v[1], 5, C.b); text(g, 'ABC'[i], v[0] + 7, v[1] - 6, C.b, 'left', 'bold 14px sans-serif'); });
      text(g, '画面の画素', ox, 14, C.muted);
      /* the texture with the face's UV triangle */
      g.globalAlpha = alpha0;
      if (S > 200) {
        text(g, 'テクスチャ 256×256（点が UV）', TX, TY - 10, C.muted);
        g.imageSmoothingEnabled = true; g.drawImage(texCanvas, U0, V0, S, S, TX, TY, 256, 256);
      } else {   /* a close-up: each square is one texel */
        text(g, 'テクスチャを拡大（1マス=1テクセル）', TX, TY - 10, C.muted);
        g.save(); g.beginPath(); g.rect(TX, TY, 256, 256); g.clip();
        g.imageSmoothingEnabled = false;
        const u0 = Math.floor(U0), v0 = Math.floor(V0), n = Math.ceil(S) + 1;
        g.drawImage(texCanvas, u0, v0, n, n, tu(u0), tv(v0), n * 256 / S, n * 256 / S); g.imageSmoothingEnabled = true;
        g.strokeStyle = `rgba(0,0,0,${0.12 * clamp((96 - S) / 48, 0, 1)})`; g.lineWidth = 1; g.beginPath();
        for (let k = 0; k <= n; k++) { const x = tu(u0 + k), y = tv(v0 + k); g.moveTo(x, TY); g.lineTo(x, TY + 256); g.moveTo(TX, y); g.lineTo(TX + 256, y); }
        g.stroke(); g.restore();
      }
      const T = s.map(v => [tu(v[2]), tv(v[3])]);
      poly(g, T, null, '#fff', 3); poly(g, T, null, '#000', 1);
      T.forEach((v, i) => dot(g, v[0], v[1], 4.5, '#c2361f'));
      T.forEach((v, i) => text(g, 'ABC'[i], v[0] + 6, v[1] - 5, '#c2361f', 'left', 'bold 13px sans-serif'));
      if (cur) {
        const {r, fill} = cur, y = oy + r.y * G, n = Math.max(0, r.ex - r.sx);
        g.strokeStyle = C.d; g.lineWidth = 2; g.strokeRect(ox + hx, y + hy, (COLS - 1) * G, G); g.lineWidth = 1;
        dot(g, ox + r.xl * G, y, 3.5, C.d); dot(g, ox + r.xr * G, y, 3.5, C.d);
        const at = k => [tu(clamp(r.u + w.gu * k, 0, 255)), tv(clamp(r.v + w.gv * k, 0, 255))];
        const p0 = at(0.5), p1 = at(Math.max(0.5, n - 0.5)), now = at(Math.max(0, fill - 1) + 0.5);
        line(g, p0[0], p0[1], p1[0], p1[1], '#c2361f', 2);
        dot(g, now[0], now[1], 4, '#c2361f');
      }
      g.globalAlpha = alpha0 * near;
      if (F.ov && nw) { g.globalAlpha = alpha0; return; }   /* the long animation on a phone: the grid and the texture only */
      /* the arithmetic */
      const f = (v, d = 2) => v.toFixed(d);
      const put = (k, y, label, expr) => {
        const on = step === k;
        if (k > step) return;
        if (nw) {   /* label and formula on two lines */
          if (on) { g.fillStyle = C.bSoft; g.fillRect(0, y - 15, 360, 40); }
          text(g, label, 6, y, on ? C.b : C.muted);
          text(g, expr, 6, y + 19, C.ink, 'left', mono);
          return;
        }
        if (on) { g.fillStyle = C.bSoft; g.fillRect(4, y - 15, 632, 21); }
        text(g, label, 10, y, on ? C.b : C.muted);
        text(g, expr, 170, y, C.ink, 'left', mono);
      };
      const slopeText = (P, Q, n) => `(${Q[0]} − ${P[0]}) / (${Q[1]} − ${P[1]}) = ${Q[1] !== P[1] ? f(n) : '—'}`;
      if (nw) {
        let y = 598;
        [a, b, c].forEach((v, i) => text(g, `${'ABC'[i]}(${v[0]}, ${v[1]})  uv(${f(v[2], 0)}, ${f(v[3], 0)})`, 6, y + i * 18, C.ink, 'left', mono));
        y += 66;
        put(0, y, '① 辺ACの dx/行', slopeText(a, c, w.dac[0]));
        put(1, y += 44, '② 辺ABの dx/行', slopeText(a, b, w.dab[0]));
        put(2, y += 44, '③ 辺BCの dx/行', slopeText(b, c, w.dbc[0]));
        put(3, y += 44, '④ 右へ1画素の du', `(${f(b[2] - a[2], 0)}×${w.by} − ${f(c[2] - a[2], 0)}×${w.ay}) / ${w.den} = ${f(w.gu)}`);
        put(3, y += 44, '　右へ1画素の dv', `(${f(b[3] - a[3], 0)}×${w.by} − ${f(c[3] - a[3], 0)}×${w.ay}) / ${w.den} = ${f(w.gv)}`);
        put(4, y += 44, '⑤ 左辺の1行ごと', cur ? `x+=${f(cur.r.dl)}  u+=${f(cur.r.dul)}  v+=${f(cur.r.dvl)}` : `左辺は ${w.midRight ? 'AC（B は右側）' : 'AB → BC（B は左側）'}`);
        if (cur) {
          const {r, fill} = cur, k = Math.max(0, fill - 1) + 0.5;
          put(4, y += 44, `行 y=${r.y}: 画素 ${r.sx} 〜 ${r.ex - 1}`, `xl=${f(r.xl)} xr=${f(r.xr)} uv(${f(r.u, 1)}, ${f(r.v, 1)})`);
          if (r.ex > r.sx) put(4, y += 44, `画素 x=${r.sx + Math.max(0, fill - 1)}: 左端 + (du,dv)×${k}`, `uv = (${f(r.u + w.gu * k, 1)}, ${f(r.v + w.gv * k, 1)})`);
        }
        return;
      }
      let y = 306;
      text(g, `A(${a[0]}, ${a[1]}) uv(${f(a[2], 0)}, ${f(a[3], 0)})   B(${b[0]}, ${b[1]}) uv(${f(b[2], 0)}, ${f(b[3], 0)})   C(${c[0]}, ${c[1]}) uv(${f(c[2], 0)}, ${f(c[3], 0)})`, 10, y, C.ink, 'left', mono);
      put(0, y += 26, '① 辺ACの dx/行', slopeText(a, c, w.dac[0]));
      put(1, y += 23, '② 辺ABの dx/行', slopeText(a, b, w.dab[0]));
      put(2, y += 23, '③ 辺BCの dx/行', slopeText(b, c, w.dbc[0]));
      put(3, y += 26, '④ 右へ1画素の du', `((${f(b[2] - a[2], 0)})×${w.by} − (${f(c[2] - a[2], 0)})×${w.ay}) / (${w.ax}×${w.by} − ${w.bx}×${w.ay}) = ${f(w.gu)}`);
      put(3, y += 23, '　右へ1画素の dv', `((${f(b[3] - a[3], 0)})×${w.by} − (${f(c[3] - a[3], 0)})×${w.ay}) / ${w.den} = ${f(w.gv)}`);
      put(4, y += 26, '⑤ 左辺の1行ごと', cur ? `x += ${f(cur.r.dl)}   u += ${f(cur.r.dul)}   v += ${f(cur.r.dvl)}` : `左辺は ${w.midRight ? 'AC（B は右側）' : 'AB → BC（B は左側）'}`);
      if (cur) {
        const {r, fill} = cur, k = Math.max(0, fill - 1) + 0.5;
        put(4, y += 23, `行 y=${r.y}`, `xl=${f(r.xl)}  xr=${f(r.xr)}  → 画素 ${r.sx} 〜 ${r.ex - 1}   左端 uv(${f(r.u, 1)}, ${f(r.v, 1)})`);
        if (r.ex > r.sx) put(4, y += 23, `画素 x=${r.sx + Math.max(0, fill - 1)}`, `uv = 左端 + (du, dv) × ${k} = (${f(r.u + w.gu * k, 1)}, ${f(r.v + w.gv * k, 1)})`);
      }
    }};
}

{ const d = FIGS.scan.draw; FIGS.scan.draw = (g, p, F) => { g.save(); d.call(FIGS.scan, g, p, F); g.restore(); }; }
/* ---- per pixel: z test and texture, on a piece of the real frame ---- */
{
  const W = 36, H = 24, S = 8;
  const X0 = 134, Y0 = 86;     /* the piece of the 240 x 320 frame: strands of hair over the face, faces on top of faces */
  /* every fragment of the piece in the device's order (the faces as listed, each row by row), z test replayed */
  let Z = null;
  const build = () => {
    if (Z) return Z;
    const D = FIGS.frameData, frags = [], faces = [];
    for (const [i] of D.order) {
      const [a, b, c] = [0, 1, 2].map(j => D.scr[M.faces[3 * i + j]]).map(q => [Math.trunc(q[0] + 0.5), Math.trunc(q[1] + 0.5), q[2]]);
      const xs = [a[0], b[0], c[0]], ys = [a[1], b[1], c[1]];
      if (Math.max(...xs) < X0 - 1 || Math.min(...xs) > X0 + W + 1 || Math.max(...ys) < Y0 || Math.min(...ys) >= Y0 + H) continue;
      const den = (b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1]);
      if (!den) continue;
      const uv = [0, 1, 2].map(j => [M.fuv[i * 6 + j * 2], M.fuv[i * 6 + j * 2 + 1]]);
      const grad = (pa, pb, pc) => [((pb - pa) * (c[1] - a[1]) - (pc - pa) * (b[1] - a[1])) / den, ((pc - pa) * (b[0] - a[0]) - (pb - pa) * (c[0] - a[0])) / den];
      const gz = grad(a[2], b[2], c[2]), gu = grad(uv[0][0], uv[1][0], uv[2][0]), gv = grad(uv[0][1], uv[1][1], uv[2][1]);
      const tex = M.ftex[i] <= 1, flatCol = A.rgb(M.fcol[i]).match(/\d+/g).map(Number);
      const [p, q, r] = [a, b, c].sort((m, n) => m[1] - n[1]);
      const sl = (m, n) => n[1] !== m[1] ? (n[0] - m[0]) / (n[1] - m[1]) : 0;
      const dac = sl(p, r), dab = sl(p, q), dbc = sl(q, r), flat = p[1] === q[1];
      const midRight = q[0] >= (r[1] !== p[1] ? p[0] + dac * (q[1] - p[1]) : r[0]);
      let long = p[0], short = flat ? q[0] : p[0], ds = flat ? dbc : dab;
      const n0 = frags.length;
      for (let y = p[1]; y <= r[1]; y++) {
        if (y >= Y0 && y < Y0 + H) {
          const xl = midRight ? long : short, xr = midRight ? short : long;
          for (let x = Math.max(X0, Math.trunc(xl - 0.01)); x < Math.min(X0 + W, Math.trunc(xr + 0.01)); x++) {
            const dx = x + 0.5 - a[0], dy = y - a[1];
            const u = uv[0][0] + gu[0] * dx + gu[1] * dy, v = uv[0][1] + gv[0] * dx + gv[1] * dy;
            const rgb = tex ? A.rgb(M.tex0[(Math.floor(u) & 255) + ((Math.floor(v) & 255) << 8)]).match(/\d+/g).map(Number) : flatCol;
            frags.push({x: x - X0, y: y - Y0, d: a[2] + gz[0] * dx + gz[1] * dy, u, v, f: faces.length, rgb, css: `rgb(${rgb})`});
          }
        }
        if (y === q[1] && !flat) ds = dbc;
        long += dac; short += ds;
      }
      if (frags.length > n0) faces.push({tex, pts: [a, b, c].map(v => [v[0] - X0, v[1] - Y0]), uv});
    }
    /* depths as 0..255 (255: nothing drawn yet), and the test in that unit */
    let lo = Infinity, hi = -Infinity;
    for (const f of frags) { lo = Math.min(lo, f.d); hi = Math.max(hi, f.d); }
    const zb = new Array(W * H).fill(255), cb = new Array(W * H).fill(null);
    for (const f of frags) {
      const k = f.y * W + f.x;
      f.z = Math.round(20 + (f.d - lo) / (hi - lo) * 210); f.old = zb[k]; f.pass = f.z < f.old;
      if (f.pass) { zb[k] = f.z; cb[k] = f.rgb; }
    }
    /* the pixels the ending points at: one where a later face lost (the biggest gap), one first written on empty */
    let lost = null, won = null;
    for (const f of frags) if (!f.pass && zb[f.y * W + f.x] === f.old && f.y > 2 && f.y < H - 3 && f.x > 2 && f.x < W - 3 && (!lost || f.z - f.old > lost.z - lost.old)) lost = f;
    for (const f of frags) if (f.pass && f.old === 255 && zb[f.y * W + f.x] === f.z && Math.hypot(f.x - lost.x, f.y - lost.y) > 9 && f.y < H - 3 && (!won || f.z < won.z)) won = f;
    return Z = {frags, faces, zb, cb, lost, won};
  };
  const grey = z => { const v = 255 - z * 0.75 | 0; return `rgb(${v},${v},${v})`; };
  const BG = [16, 20, 26];
  /* the ending: every Z buffer cell stands up to the height it holds */
  const YAW = -0.42, TILT = 1.0, ZK = 0.1;     /* view angles (rad); height in pixel widths per z step */
  /* (pixel x, pixel y, height) -> [right, down, towards the eye]; t = 0 looks straight down, like the flat picture */
  const proj = (x, y, h, t) => {
    const X = x - W / 2, Y = y - H / 2, a = YAW * t, b = TILT * t;
    const rx = X * Math.cos(a) - Y * Math.sin(a), ry = X * Math.sin(a) + Y * Math.cos(a);
    return [rx, ry * Math.cos(b) - h * Math.sin(b), ry * Math.sin(b) + h * Math.cos(b)];
  };
  const height = z => Math.round((255 - z) * ZK);   /* whole voxels, standing on z = 255 */
  function depthView(g, t, lift, over, F, zx, zy) {
    const {zb, cb, lost, won, frags} = build();
    const turn = t * (1 - over);   /* how far the camera is tipped: back to straight above at the very end */
    /* fit the final view into its box, and travel there from the Z buffer panel */
    const [bx, by, bw, bh] = F.narrow ? [8, 70, 344, 420] : [20, 48, 600, 292];
    const ends = [];
    for (const x of [0, W]) for (const y of [0, H]) for (const h of [0, height(20)]) ends.push(proj(x, y, h, 1));
    const xs = ends.map(e => e[0]), ys = ends.map(e => e[1]);
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    const s1 = Math.min(bw / (x1 - x0), bh / (y1 - y0)), S0 = S * 0.75;
    const s = S0 + (s1 - S0) * t;
    const s2 = Math.min(bw / W, bh / H);                      /* seen from above */
    const sc = s + (s2 - s) * over;
    const ex = bx + bw / 2 - s1 * (x0 + x1) / 2, ey = by + bh / 2 - s1 * (y0 + y1) / 2;
    const mx = (zx + W * S0 / 2) * (1 - t) + (ex + (bx + bw / 2 - ex) * over) * t;
    const my = (zy + H * S0 / 2) * (1 - t) + (ey + (by + bh / 2 - ey) * over) * t;
    const at = (x, y, h) => { const e = proj(x, y, h, turn); return [mx + e[0] * sc, my + e[1] * sc]; };
    const fade = clamp((lift - 0.7) / 0.3, 0, 1);

    /* voxels: each pixel is a stack of cubes as high as its stored z, drawn from the far side. No edge
       lines; the three faces are lit differently and neighbouring cubes differ slightly in shade */
    const high = (x, y) => x < 0 || y >= H ? 0 : height(zb[y * W + x]) * lift;
    const cells = [];
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) cells.push([x, y, proj(x + 0.5, y + 0.5, 0, turn)[2]]);
    cells.sort((a, b) => a[2] - b[2]);
    const colour = clamp((lift - 0.4) / 0.6, 0, 1);   /* the Z buffer's grey turns into the pixel's colour */
    for (const [x, y] of cells) {
      const h = high(x, y), v = 255 - zb[y * W + x] * 0.75;
      const base = (cb[y * W + x] || BG).map(c => v + (c - v) * colour);
      const face = (pts, light, k) => {
        const f = light * (1 - 0.08 * ((x + y + k) & 1) * turn), col = `rgb(${base[0] * f | 0},${base[1] * f | 0},${base[2] * f | 0})`;
        poly(g, pts, col, col, 0.7);
      };
      const wall = (x1, y1, x2, y2, low, light) => {
        if (turn < 0.02) return;   /* no sides from straight above */
        for (let k = Math.floor(low); k < h; k++) {
          const z0 = Math.max(low, k), z1 = Math.min(h, k + 1);
          face([at(x1, y1, z1), at(x2, y2, z1), at(x2, y2, z0), at(x1, y1, z0)], light, k);
        }
      };
      wall(x, y + 1, x + 1, y + 1, high(x, y + 1), 0.78);   /* front */
      wall(x, y, x, y + 1, high(x - 1, y), 0.6);           /* left */
      face([at(x, y, h), at(x + 1, y, h), at(x + 1, y + 1, h), at(x, y + 1, h)], 1, Math.round(h) - 1);
    }
    if (!fade) return;
    const lx = F.narrow ? 8 : 20, ly = F.narrow ? 540 : 362;
    if (over) {
      g.save(); g.globalAlpha = clamp((over - 0.6) / 0.4, 0, 1);
      text(g, '真上から見る = 画面に出る絵', lx, F.narrow ? 24 : 18, C.ink);
      text(g, '各画素でいちばん高い（手前の）ものだけが見える', lx, F.narrow ? 46 : 38, C.muted);
      poly(g, [[0, 0], [W, 0], [W, H], [0, H]].map(([x, y]) => at(x, y, 0)), null, C.muted, 1);
      g.restore();
    }
    /* the labels of the oblique view leave as the camera moves up */
    g.save(); g.globalAlpha = fade * clamp(1 - over * 3, 0, 1);
    if (!g.globalAlpha) { g.restore(); return; }
    /* the face that lost at the marked pixel, along its row, seen through what is in front */
    const row = frags.filter(f => f.f === lost.f && f.y === lost.y && !f.pass).sort((a, b) => a.x - b.x);
    for (let k = 1; k < row.length; k++) if (row[k].x === row[k - 1].x + 1) {
      const P = at(row[k - 1].x + 0.5, lost.y + 0.5, height(row[k - 1].z)), Q = at(row[k].x + 0.5, lost.y + 0.5, height(row[k].z));
      line(g, ...P, ...Q, '#000', 4); line(g, ...P, ...Q, '#fff', 2, [4, 3]);
    }
    const mark = (x, y, z, num, col) => {
      const [px, py] = at(x + 0.5, y + 0.5, height(z));
      dot(g, px, py, 10, C.panel); dot(g, px, py, 8, col);
      text(g, num, px, py + 4, '#fff', 'center', 'bold 12px sans-serif');
    };
    const top = zb[lost.y * W + lost.x];
    line(g, ...at(lost.x + 0.5, lost.y + 0.5, height(top)), ...at(lost.x + 0.5, lost.y + 0.5, height(lost.z)), '#000', 2);
    mark(lost.x, lost.y, top, '1', '#a86f10'); mark(lost.x, lost.y, lost.z, '2', C.a); mark(won.x, won.y, won.z, '3', C.b);
    text(g, 'Zバッファの値を高さにする: 手前ほど高い', lx, F.narrow ? 24 : 18, C.ink);
    text(g, '新しい画素は、いま立っている高さより上のときだけ書ける', lx, F.narrow ? 46 : 38, C.muted);
    [['①', `ここの高さは、先に描いた手前の三角形の z=${top}`, '#a86f10'],
     ['②', `あとから来た三角形の z=${lost.z} は届かない → 捨てる（点線）`, C.a],
     ['③', `z=${won.z} は何もない 255 より上 → 書いて高さが上がる`, C.b]].forEach(([k, str, col], i) => {
      text(g, k, lx, ly + i * 22, col); text(g, str, lx + 20, ly + i * 22, C.ink);
    });
    g.restore();
  }
  /* zoom 0..1 from the whole frame to the piece, in the colour buffer's place */
  let frameCv = null;
  const zoomFrame = (g, zoom, alpha, ox, oy) => {
    const bw = W * S, bh = H * S;
    const s0 = Math.min(bw / 240, bh / 320), s = s0 * Math.pow(S / s0, zoom), k = (s - s0) / (S - s0);
    const cx = 120 + (X0 + W / 2 - 120) * k, cy = 160 + (Y0 + H / 2 - 160) * k;
    const at = (x, y) => [ox + bw / 2 + (x - cx) * s, oy + bh / 2 + (y - cy) * s];
    frameCv ||= FIGS.frameData.final();
    const a0 = g.globalAlpha;
    g.save(); g.beginPath(); g.rect(ox, oy, bw, bh); g.clip();
    g.globalAlpha = a0 * alpha;
    g.fillStyle = '#000'; g.fillRect(ox, oy, bw, bh);
    g.imageSmoothingEnabled = s < 3; g.drawImage(frameCv, ...at(0, 0), 240 * s, 320 * s); g.imageSmoothingEnabled = true;
    const [qx, qy] = at(X0, Y0);
    g.strokeStyle = '#fff'; g.lineWidth = 1.5; g.strokeRect(qx, qy, W * s, H * s);
    g.restore();
  };
  FIGS.pixel = {h: 420, period: 36, narrow: {h: 818},
    /* the whole frame at the start of the zoom, as a rectangle on the figure */
    frameBox: nw => { const ox = nw ? 36 : 10, s0 = Math.min(W * S / 240, H * S / 320); return [ox + W * S / 2 - 120 * s0, 30 + H * S / 2 - 160 * s0, 240 * s0, 320 * s0]; },
    draw(g, p, F) {
    const nw = F.narrow, zoom = F.zoom ?? 1, {frags, faces} = build();
    /* slow for the first faces, then faster */
    const n = frags.length, q = clamp(p / 0.60, 0, 1);
    const tilt = ease((p - 0.62) / 0.08), lift = ease((p - 0.70) / 0.08), over = ease((p - 0.87) / 0.07);
    const i = Math.min(n - 1, Math.floor(q < 0.3 ? q / 0.3 * 44 : 44 + (q - 0.3) / 0.7 * (n - 44)));
    const cur = frags[i];
    const ox = nw ? 36 : 10, zx = nw ? 72 : 10, oy = 30, zy = 246;
    const near = ease((zoom - 0.8) / 0.2);
    const rest = 1 - clamp(tilt * 3, 0, 1);   /* everything but the picture fades out as it tips over */
    g.save();
    if (zoom < 1) zoomFrame(g, zoom, 1 - ease((zoom - 0.75) / 0.25), ox, oy);
    g.globalAlpha = rest * near;
    text(g, `色バッファ（実際のフレームの一部 ${W}×${H}）`, ox, 20, C.muted); text(g, 'Zバッファ（明るいほど手前）', zx, 236, C.muted);
    /* replay up to the current fragment */
    const col = new Array(W * H).fill(null), zb = new Array(W * H).fill(255);
    for (let k = 0; k <= i; k++) { const f = frags[k]; if (f.pass) { col[f.y * W + f.x] = f.css; zb[f.y * W + f.x] = f.z; } }
    for (let y = 0; y < H; y++) for (let x = 0; x < W; x++) {
      g.fillStyle = col[y * W + x] || '#10141a';
      g.fillRect(ox + x * S, oy + y * S, S, S);
      g.fillStyle = grey(zb[y * W + x]);
      if (!tilt) g.fillRect(zx + x * (S * 0.75), zy + y * (S * 0.75), S * 0.75, S * 0.75);
    }
    /* the face being drawn */
    const fc = faces[cur.f];
    g.save(); g.beginPath(); g.rect(ox, oy, W * S, H * S); g.clip();
    poly(g, fc.pts.map(([x, y]) => [ox + x * S, oy + (y + 0.5) * S]), null, '#fff', 1.2);
    g.restore();
    text(g, `三角形 ${cur.f + 1} / ${faces.length}`, ox + W * S, 20, C.muted, 'right');
    g.strokeStyle = '#fff'; g.lineWidth = 2; g.strokeRect(ox + cur.x * S - 1, oy + cur.y * S - 1, S + 2, S + 2); g.lineWidth = 1;
    if (!tilt) g.strokeStyle = C.b, g.strokeRect(zx + cur.x * 6 - 1, zy + cur.y * 6 - 1, 8, 8);
    const {u, v, z, old, pass} = cur;
    const TX = nw ? 52 : 374, TY = nw ? 440 : 30;
    text(g, 'テクスチャ', TX, TY - 10, C.muted);
    g.drawImage(texCanvas, TX, TY, 256, 256);
    if (fc.tex) {
      const T = fc.uv.map(([a, b]) => [TX + a, TY + b]);
      poly(g, T, null, '#fff', 3); poly(g, T, null, '#c2361f', 1.2);
      dot(g, TX + (u & 255), TY + (v & 255), 4, '#c2361f');
      if (pass) arrow(g, TX + (u & 255), TY + (v & 255), ox + cur.x * S + S / 2, oy + cur.y * S + S / 2, C.b, 1.5);
    }
    const x = nw ? 8 : 310, y0 = nw ? 722 : 320;
    [['① 進める', `z=${z}  u=${u.toFixed(1)}  v=${v.toFixed(1)}`],
     ['② 比べる', `${z} < ${old} ? → ${pass ? '手前' : '奥'}`],
     ['③ 読む', pass ? (fc.tex ? `tex[${Math.floor(u) & 255} + (${Math.floor(v) & 255} << 8)]` : '面の色') : '読まない'],
     ['④ 書く', pass ? `color と z=${z}` : '書かない']].forEach(([k, s], j) => {
      const y = y0 + j * 26;
      text(g, k, x, y, j > 1 && !pass ? C.muted : C.a); text(g, s, x + 80, y, j > 1 && !pass ? C.muted : C.ink, 'left', mono);
    });
    if (pass) { g.fillStyle = cur.css; g.fillRect(x + 292, y0 + 36, 28, 28); g.strokeStyle = C.line; g.strokeRect(x + 292, y0 + 36, 28, 28); }
    text(g, '顔の前に髪の三角形が重なる所。描く順番も実機と同じ', nw ? 8 : 10, nw ? 410 : 412, C.muted);
    g.restore();
    if (tilt) depthView(g, tilt, lift, over, F, zx, zy);
  }};
}

/* camera matrices of the frame, for the camera figure */
{
const V = M.view, Pm = M.proj;
const all = Array.from({length: M.nf}, (_, i) => i);
/* ---- put the camera, move the world, squash the frustum ---- */
{
  /* display space is right handed, y up: world (x, y, -z), view (x, -y, z); between them a pure rotation + shift */
  const S1 = [1, 1, -1], S2 = [1, -1, 1];
  const R = [0, 1, 2].map(r => [0, 1, 2].map(c => S2[r] * V[4 * c + r] * S1[c]));
  const tr = [0, 1, 2].map(r => S2[r] * V[12 + r]);
  const ap = (m, v) => [0, 1, 2].map(r => m[r][0] * v[0] + m[r][1] * v[1] + m[r][2] * v[2]);
  const Rt = [0, 1, 2].map(r => [R[0][r], R[1][r], R[2][r]]);
  const eye = ap(Rt, tr).map(v => -v);
  /* rotation part way from identity to R: same axis, k times the angle */
  const ang = Math.acos(clamp((R[0][0] + R[1][1] + R[2][2] - 1) / 2, -1, 1));
  let ax = [R[2][1] - R[1][2], R[0][2] - R[2][0], R[1][0] - R[0][1]];
  const al = Math.hypot(...ax); ax = ax.map(v => v / al);
  const rotK = k => {
    const c = Math.cos(ang * k), s = Math.sin(ang * k), [x, y, z] = ax, C1 = 1 - c;
    return [[c + x * x * C1, x * y * C1 - z * s, x * z * C1 + y * s], [y * x * C1 + z * s, c + y * y * C1, y * z * C1 - x * s],
            [z * x * C1 - y * s, z * y * C1 + x * s, c + z * z * C1]];
  };
  /* camera pose goes from where it is to the origin; everything moves rigidly with it */
  const world = k => {
    const e = eye.map(v => v * (1 - k));   /* camera position */
    const cam = k >= 1 ? [[1, 0, 0], [0, 1, 0], [0, 0, 1]] : (() => {   /* slerp from Rt (world pose) to identity */
      const c = Math.cos(-ang * (1 - k)), s = Math.sin(-ang * (1 - k)), [x, y, z] = ax, C1 = 1 - c;
      return [[c + x * x * C1, x * y * C1 - z * s, x * z * C1 + y * s], [y * x * C1 + z * s, c + y * y * C1, y * z * C1 - x * s],
              [z * x * C1 - y * s, z * y * C1 + x * s, c + z * z * C1]];
    })();
    return p => { const v = ap(R, p).map((q, i) => q + tr[i]); const w = ap(cam, v); return [w[0] + e[0], w[1] + e[1], w[2] + e[2]]; };
  };
  const wpts = [];
  for (let v = 0; v < M.nv; v++) wpts.push([M.pose[3 * v], M.pose[3 * v + 1], -M.pose[3 * v + 2]]);
  let mid = [0, 0, 0];
  for (const q of wpts) mid = mid.map((m, i) => m + q[i] / M.nv);
  const d0 = -(ap(R, mid)[2] + tr[2]);
  const tx = 1 / (2 * Pm[0]), ty = 1 / (2 * Pm[5]);   /* half width / height of the view at distance 1 */
  let dyaw = 0, dpitch = 0;
  const screenRect = [320 - tx * d0 * 12.8, 225 - ty * d0 * 12.8, 2 * tx * d0 * 12.8, 2 * ty * d0 * 12.8];
  const mix = (a, b, k) => a + (b - a) * k;
  FIGS.cam = {screenRect, h: 440, period: 20, narrow: {h: 500, panels: [[0, 444, 360, 46], [40, 36, 560, 404]]},
    drag: (dx, dy) => { dyaw += dx * 0.008; dpitch = clamp(dpitch + dy * 0.006, -1, 1); },
    draw(g, p, F) {
      const t = p * 10;
      if (F.narrow) g.font = '19px sans-serif';
      const place = ease(t / 1.5), move = ease((t - 2.5) / 2), squash = ease((t - 5.5) / 1.5), front = ease((t - 8) / 1.2);
      const T = world(move);
      /* squash: x, y of a view-space point scaled by d0 / distance */
      const persp = q => { const d = Math.max(1, -q[2]), f = mix(1, d0 / d, squash); return [q[0] * f, q[1] * f, q[2]]; };
      const yaw = mix(1.05 + dyaw, 0, front), pitch = mix(0.35 + dpitch, 0, front);
      const pivot = [0, 1, 2].map(i => {
        const a = (eye[i] + mid[i]) / 2, b = [0, 0, -d0 / 2][i], f = [0, 0, -d0][i];
        return mix(mix(a, b, move), f, front);
      });
      const scale = mix(7.2, 12.8, front);
      const cy = Math.cos(yaw), sy = Math.sin(yaw), cp = Math.cos(pitch), sp = Math.sin(pitch);
      const obs = q => {
        const x = q[0] - pivot[0], y = q[1] - pivot[1], z = q[2] - pivot[2];
        const X = x * cy - z * sy, Z = x * sy + z * cy, Y = y * cp - Z * sp, Z2 = y * sp + Z * cp;
        return [320 + X * scale, 225 - Y * scale, -Z2];
      };
      const seg = (a, b, col, w, dash) => { const p1 = obs(a), p2 = obs(b); line(g, p1[0], p1[1], p2[0], p2[1], col, w, dash); };
      /* floor grid, moving with the world */
      g.globalAlpha = 1 - front;
      for (let i = -20; i <= 20; i += 5) {
        for (let j = -20; j < 20; j += 5) {
          const base = [mid[0], 0, mid[2]];
          seg(persp(T([base[0] + i, 0, base[2] + j])), persp(T([base[0] + i, 0, base[2] + j + 5])), C.line, 1);
          seg(persp(T([base[0] + j, 0, base[2] + i])), persp(T([base[0] + j + 5, 0, base[2] + i])), C.line, 1);
        }
      }
      g.globalAlpha = 1;
      A.paint(g, M.faces, all, wpts.map(q => obs(persp(T(q)))), i => A.rgb(M.fcol[i]));
      /* the camera and what it sees (in view space, then carried back by the part of the move not done yet) */
      const fromView = v => {   /* view space -> current display space */
        const w = ap(Rt, [v[0] - tr[0], v[1] - tr[1], v[2] - tr[2]]);
        return T(w);
      };
      const rect = d => [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => [a * tx * d, b * ty * d, -d]);
      const near = rect(10).map(fromView), far = rect(d0 + 14).map(fromView), o = fromView([0, 0, 0]);
      /* placing: the camera slides in along its line of sight */
      const slide = p3 => { const a = fromView([0, 0, 18 * (1 - place)]); return [0, 1, 2].map(i => p3[i] + a[i] - o[i]); };
      g.globalAlpha = place * (1 - front);
      for (let i = 0; i < 4; i++) {
        let prev = persp(fromView([0, 0, -1]));
        const corner = rect(d0 + 14)[i];
        for (let d = 2; d <= d0 + 14; d += 3) {
          const q = persp(fromView(corner.map(v => v * d / (d0 + 14))));
          if (d > 2) seg(slide(prev), slide(q), C.c, 1);
          prev = q;
        }
        seg(slide(persp(far[i])), slide(persp(far[(i + 1) % 4])), C.c, 1);
        seg(slide(persp(near[i])), slide(persp(near[(i + 1) % 4])), C.c, 2);
        g.globalAlpha = place * (1 - front) * (1 - squash);
        seg(slide(o), slide(near[i]), C.b, 2);   /* rays to the eye: gone once squashed */
        g.globalAlpha = place * (1 - front);
      }
      const body = [[-1.6, -1.2, 0], [1.6, -1.2, 0], [1.6, 1.2, 0], [-1.6, 1.2, 0]];
      for (const dz of [0, 3]) for (let i = 0; i < 4; i++) {
        const a = body[i], b = body[(i + 1) % 4];
        seg(slide(fromView([a[0], a[1], dz])), slide(fromView([b[0], b[1], dz])), C.b, 2);
        if (!dz) seg(slide(fromView([a[0], a[1], 0])), slide(fromView([a[0], a[1], 3])), C.b, 2);
      }
      const co = obs(slide(o));
      text(g, 'カメラ', co[0], co[1] - 18, C.b, 'center');
      g.globalAlpha = 1;
      /* axes at the origin of the current display space */
      g.globalAlpha = 1 - front;
      [[[8, 0, 0], 'x'], [[0, 8, 0], 'y'], [[0, 0, 8], 'z']].forEach(([v, n]) => {
        const a = obs([0, 0, 0]), b = obs(v); arrow(g, a[0], a[1], b[0], b[1], C.muted); text(g, n, b[0] + 4, b[1], C.muted);
      });
      const org = obs([0, 0, 0]);
      text(g, move > 0.99 ? '原点 = カメラ' : '原点', org[0] - 12, org[1] + 38, C.muted);
      g.globalAlpha = 1;
      if (front > 0.99) {
        const hw = tx * d0 * scale, hh = ty * d0 * scale;
        g.globalAlpha = 0.75; g.fillStyle = C.panel;   /* outside the screen is not drawn */
        g.fillRect(0, 34, 320 - hw, 406); g.fillRect(320 + hw, 34, 320 - hw, 406); g.globalAlpha = 1;
        g.strokeStyle = C.ink; g.lineWidth = 2; g.strokeRect(320 - hw, 225 - hh, 2 * hw, 2 * hh); g.lineWidth = 1;
      }
      const label = t < 2.5 ? '① 世界の中にカメラを置く' : t < 5.5 ? '② 世界ごと動かして、カメラを原点・正面向きに（視点変換）'
        : t < 8 ? '③ 遠いほど中心へ寄せる: 視野の四角すいが直方体に（透視）' : '④ カメラの側から見れば、それが画面';
      if (F.narrow) {
        g.font = '13px sans-serif';
        const cut = label.indexOf('、') > 0 ? label.indexOf('、') + 1 : label.indexOf('（') > 0 ? label.indexOf('（') : label.indexOf(': ') > 0 ? label.indexOf(': ') + 2 : label.length;
        text(g, label.slice(0, cut), 8, 462); text(g, label.slice(cut), 8, 482);
      } else text(g, label, 12, 22);
    }};
}

}

})();
