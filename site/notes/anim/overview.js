/* The overview page's long figure: one frame of the player, from the motion keys to the LCD, as one
   animation of about two minutes. Each scene is drawn on its own layer and the layers are joined by a zoom
   between matching places. The triangle scenes are the chapter pages' own figures (figs.js). Everything is
   computed from the exported runtime data (data.js, overview_data.js). */
'use strict';
(() => {
const {C, fig, text, mono, line, arrow, poly, dot, clamp, ease, rgb} = A;
const M = A.data(), X = window.MMDX;
const raw = s => Uint8Array.from(atob(s), c => c.charCodeAt(0)).buffer;
const WROT = new Int16Array(raw(X.wrot)), RIG = new Int16Array(raw(X.rig)), JOINT = new Int16Array(raw(X.joint));
const IKS = new Int16Array(raw(X.ik)), OFFP = new Int16Array(raw(X.offpos)), OFFR = new Int16Array(raw(X.offrot));
const CAMS = new Float32Array(raw(X.cams));
const MIX = new Int16Array(raw(X.mixed));    /* bone0, bone1, % of bone1 */
const NB = M.nb, NV = M.nv, NF = M.nf, CF = M.clipFrames, SW = 240, SH = 320, BN = 40, NBAND = 8, KEY = 0xF81F;
const small = '11px IBM Plex Sans JP, Hiragino Sans, system-ui, sans-serif', mono10 = '10px IBM Plex Mono, ui-monospace, Menlo, monospace';
const body = '13px IBM Plex Sans JP, Hiragino Sans, system-ui, sans-serif';
/* piecewise linear through [seconds, value] knots: how a scene is slow in one place and quick in another */
const warp = (t, K) => {
  let i = 0;
  while (i < K.length - 2 && t > K[i + 1][0]) i++;
  const [a, p] = K[i], [b, q] = K[i + 1];
  return p + (q - p) * Math.max(0, Math.min(1, (t - a) / (b - a)));
};
const f2 = (v, n = 2) => (v < 0 ? '−' : '') + Math.abs(v).toFixed(n);
const screenBox = (g, x, y, k) => { g.fillStyle = '#10141a'; g.fillRect(x, y, SW * k, SH * k); };
const mul = (m, x, y, z, w) => [0, 1, 2, 3].map(r => m[r] * x + m[4 + r] * y + m[8 + r] * z + m[12 + r] * w);
const finalCv = FIGS.frameData.final();

/* ---------------------------------------------------------------- the skeleton over the clip */
/* rotate (x, y, z) by the quaternion q = [x, y, z, w] */
const qrot = (q, x, y, z) => {
  const tx = 2 * (q[1] * z - q[2] * y), ty = 2 * (q[2] * x - q[0] * z), tz = 2 * (q[0] * y - q[1] * x);
  return [x + q[3] * tx + q[1] * tz - q[2] * ty, y + q[3] * ty + q[2] * tx - q[0] * tz, z + q[3] * tz + q[0] * ty - q[1] * tx];
};
/* world position and rotation of every bone at clip frame c (15 fps), interpolated between the exported frames */
const poseCache = new Map();
function pose(c) {
  c = clamp(c, 0, CF - 1.001);
  const key = Math.round(c * 8) / 8;
  if (poseCache.has(key)) return poseCache.get(key);
  const i0 = Math.floor(key), i1 = Math.min(CF - 1, i0 + 1), k = key - i0;
  const P = new Float32Array(NB * 3), Q = new Float32Array(NB * 4);
  for (let b = 0; b < NB; b++) {
    for (let j = 0; j < 3; j++) P[b * 3 + j] = M.clip[(i0 * NB + b) * 3 + j] * (1 - k) + M.clip[(i1 * NB + b) * 3 + j] * k;
    const o0 = (i0 * NB + b) * 4, o1 = (i1 * NB + b) * 4;
    let d = 0;
    for (let j = 0; j < 4; j++) d += WROT[o0 + j] * WROT[o1 + j];
    const sg = d < 0 ? -1 : 1;
    let n = 0;
    for (let j = 0; j < 4; j++) { const v = WROT[o0 + j] * (1 - k) + sg * WROT[o1 + j] * k; Q[b * 4 + j] = v; n += v * v; }
    n = Math.sqrt(n);
    for (let j = 0; j < 4; j++) Q[b * 4 + j] /= n;
  }
  const r = {P, Q};
  if (poseCache.size > 400) poseCache.clear();
  poseCache.set(key, r);
  return r;
}
const bq = (B, b) => B.Q.subarray(b * 4, b * 4 + 4);
/* posed vertices: skin matrix of a bone = T(world position - R rest) R; BDEF2 vertices mix two of them */
function skin(B) {
  const T = new Float32Array(NB * 12);
  for (let b = 0; b < NB; b++) {
    const [x, y, z, w] = bq(B, b), o = b * 12;
    const R = [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w),
               2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w),
               2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)];
    const rx = M.rest[b * 3], ry = M.rest[b * 3 + 1], rz = M.rest[b * 3 + 2];
    for (let r = 0; r < 3; r++) {
      T[o + r * 4] = R[r * 3]; T[o + r * 4 + 1] = R[r * 3 + 1]; T[o + r * 4 + 2] = R[r * 3 + 2];
      T[o + r * 4 + 3] = B.P[b * 3 + r] - (R[r * 3] * rx + R[r * 3 + 1] * ry + R[r * 3 + 2] * rz);
    }
  }
  const out = new Float32Array(NV * 3);
  for (let v = 0; v < NV; v++) {
    const x = M.vrest[v * 3], y = M.vrest[v * 3 + 1], z = M.vrest[v * 3 + 2], w = M.vweight[v] / 100;
    const a = M.vbone[v * 2] * 12, b = M.vbone[v * 2 + 1] * 12;
    for (let r = 0; r < 3; r++) {
      const pa = T[a + r * 4] * x + T[a + r * 4 + 1] * y + T[a + r * 4 + 2] * z + T[a + r * 4 + 3];
      const pb = w ? T[b + r * 4] * x + T[b + r * 4 + 1] * y + T[b + r * 4 + 2] * z + T[b + r * 4 + 3] : pa;
      out[v * 3 + r] = pa * (1 - w) + pb * w;
    }
  }
  return out;
}
const depth = new Int16Array(NB);
for (let b = 0; b < NB; b++) { let d = 0; for (let p = M.parent[b]; p >= 0; p = M.parent[p]) d++; depth[b] = d; }
const maxDepth = Math.max(...depth);
function skeleton(g, P, map, color, w = 1.5, only) {
  for (let b = 0; b < NB; b++) {
    const p = M.parent[b];
    if (p < 0 || (only && !only(b))) continue;
    const a = map(P, p), c = map(P, b);
    line(g, a[0], a[1], c[0], c[1], typeof color === 'function' ? color(b) : color, w);
  }
}
const legsOn = (g, at, m, label) => {
  g.save(); g.globalAlpha = m;
  LEGS.forEach((k, i) => {
    const col = i ? C.d : C.c, a = at(k.links[1]), b = at(k.links[0]), c = at(k.eff), t = at(k.bone);
    line(g, a[0], a[1], b[0], b[1], col, 2 + 3 * m); line(g, b[0], b[1], c[0], c[1], col, 2 + 3 * m);
    for (const p of [a, b, c]) dot(g, p[0], p[1], 3, C.ink);
    g.strokeStyle = C.b; g.lineWidth = 2.5; g.beginPath(); g.arc(t[0], t[1], 7 + 10 * (1 - m), 0, 7); g.stroke();
    if (label && i) { const u = at(LEGS[0].bone); text(g, '足IK（目標）', (t[0] + u[0]) / 2, Math.max(t[1], u[1]) + 24, C.b, 'center', body); }
  });
  g.restore();
};
const front = (cx, cy, s, ymid) => (P, b) => [cx + P[b * 3] * s, cy - (P[b * 3 + 1] - ymid) * s];
const side = (cx, cy, s, ymid) => (P, b) => [cx + P[b * 3 + 2] * s, cy - (P[b * 3 + 1] - ymid) * s];


const JOIN_S = 1.0;                                 /* seconds a join takes, at the start of the new scene */

/* ---- the frame being made, on the 240 x 320 screen at (x, y) scaled by k */
const camXY = c => {                                 /* bone -> screen, the pose at clip frame c, camera of 20 */
  const P = pose(c).P;
  return b => {
    const q = mul(M.proj, ...mul(M.view, P[3 * b], P[3 * b + 1], P[3 * b + 2], 1));
    return [q[0] / q[3] * SW + SW / 2, q[1] / q[3] * SH + SH / 2];
  };
};
const onScreen = (g, x, y, k, draw) => { g.save(); g.beginPath(); g.rect(x, y, SW * k, SH * k); g.clip(); draw(); g.restore(); };
const ONE = '#6fb6ff', TWO = '#ffc24d';              /* vertices with one matrix / with a mixed one */
/* every vertex on its way from the rest pose (u = 0) to where its matrix puts it (u = 1) */
const vertsFly = (g, x, y, k, u, data = FIGS.frameData) => onScreen(g, x, y, k, () => {
  const to = data.scr;
  for (let v = 0; v < NV; v++) {
    const a = [SW / 2 + M.vrest[v * 3] * 12, SH / 2 - (M.vrest[v * 3 + 1] - 10) * 12], b = to[v];
    g.fillStyle = M.vweight[v] ? TWO : ONE;
    g.fillRect(x + (a[0] + (b[0] - a[0]) * u) * k - 0.8, y + (a[1] + (b[1] - a[1]) * u) * k - 0.8, 1.6, 1.6);
  }
});
/* the picture on the wireframe: step 0..64 of FIGS.frameData.steps() */
const wireAndPaint = (g, x, y, k, wire, step, data = FIGS.frameData) => {
  g.save(); g.globalAlpha *= wire; g.drawImage(data.wire, x, y, SW * k, SH * k); g.restore();
  if (step > 0) {
    g.imageSmoothingEnabled = false;
    g.drawImage(data.steps()[Math.min(64, Math.round(step))], x, y, SW * k, SH * k);
    g.imageSmoothingEnabled = true;
  }
};

/* ---- flesh on the bones: the mesh at clip frame c under the skeleton, seen as m3(x, y, z) -> [x, y, depth]
   (larger depth = farther) draws it, with the bones kept on top. Used at the end of the skeleton scenes */
const YELLOW = '#ffd24a';
const flesh = document.createElement('canvas');
const ALL = Array.from({length: NF}, (_, i) => i);
let skinned = null, skinnedAt = null;
const REST = {P: M.rest, Q: new Float32Array(NB * 4).map((_, i) => i % 4 === 3 ? 1 : 0)};   /* the bind pose */
const dress = (g, c, m3, a) => {            /* c: a clip frame, or a pose such as REST */
  if (a <= 0) return;
  const B = typeof c === 'number' ? pose(c) : c;
  if (skinnedAt !== B) { skinnedAt = B; skinned = skin(B); }
  const pts = [];
  for (let v = 0; v < NV; v++) pts.push(m3(skinned[3 * v], skinned[3 * v + 1], skinned[3 * v + 2]));
  /* painted whole on its own canvas and then faded in, so the faces do not show through each other */
  flesh.width = g.canvas.width; flesh.height = g.canvas.height;
  const f = flesh.getContext('2d');
  f.setTransform(g.getTransform());
  A.paint(f, M.faces, ALL, pts, i => rgb(M.fcol[i]));
  g.save();
  g.globalAlpha *= a;
  g.setTransform(1, 0, 0, 1, 0, 0);
  g.drawImage(flesh, 0, 0);
  g.restore();
  if (flying) return;                       /* the travelling skeleton takes their place */
  a = (a - FAINT) / (1 - FAINT);            /* faint flesh sits behind the figure's own bones */
  if (a <= 0) return;
  const at = b => m3(B.P[3 * b], B.P[3 * b + 1], B.P[3 * b + 2]);
  g.save(); g.globalAlpha *= a;
  for (const [col, w] of [['#0008', 3.2], [YELLOW, 1.5]])
    for (let b = 0; b < NB; b++) if (body_(b)) { const p = at(M.parent[b]), q = at(b); line(g, p[0], p[1], q[0], q[1], col, w); }
  g.restore();
};
/* how far the flesh is on, t seconds into a scene that lasts d: it forms as the travelling skeleton lands,
   thins right after to a faint trace that stays, and returns in full at the end */
const FAINT = 0.22;
const fleshIn = t => ease((t - 0.65 * JOIN_S) / 0.3) * (1 - (1 - FAINT) * ease((t - JOIN_S - 0.2) / 0.6));
const fleshAt = (t, d) => Math.max(fleshIn(t), ease((t - (d - 1.5)) / 0.5));
const frontView = (cx, cy, s, x0 = 0) => (x, y, z) => [cx + (x - x0) * s, cy - (y - 10.5) * s, z];

/* ---------------------------------------------------------------- the scenes
   {name, g (group), d (seconds), say(t), draw(g, t, narrow), size(narrow) -> [w, h] of its layer,
    anchor(narrow, atEnd) -> [x, y, w, h] on the layer, the place that stays put across the join} */
const scenes = [];
/* a scene that shows the skeleton gives bones(narrow, t) -> {at(b) -> [x, y] on its layer, legs 0..1}. Across a
   join between two such scenes one skeleton travels from one to the other, and the layers leave theirs out */
let flying = false;
let stepped = false;      /* the narrated video: keys used as they are, without interpolation */
let danceShot = null;     /* (g, clip frame, x, y, k): the motion's camera on the dance, set further down */
const body_ = b => b > 0 && b < 92 && M.parent[b] > 0;
let LEGS = [];                                       /* [{links, eff, bone}] left then right, set by the IK block */
const std = () => [360, 300];                       /* the scenes drawn here use a 360 x 300 layer */
const SCREEN = [180 - SW * 0.44, 9, SW * 0.88, SH * 0.88];

/* the result, then the bones that move it */
{
  const PAINT = 4.2;      /* first the frame's triangles are painted, one after another, on its wireframe */
  const DANCE = 5.6;      /* seconds of dancing before it stops on the frame that is taken apart */
  /* the board, beside the dance. Photo: "ESP32-S3 on paper" by VectorVoyager, Wikimedia Commons, CC BY-SA 4.0
     (cropped and scaled down here) */
  const board = new Image();
  board.src = 'esp32s3.jpg';
  const camXY = b => {
    const P = pose(20).P, q = mul(M.proj, ...mul(M.view, P[3 * b], P[3 * b + 1], P[3 * b + 2], 1));
    return [SCREEN[0] + (q[0] / q[3] * SW + SW / 2) * 0.88, SCREEN[1] + (q[1] / q[3] * SH + SH / 2) * 0.88];
  };
  scenes.push({name: 'できあがる1フレーム', g: 'b', d: PAINT + DANCE + 4.8, anchor: () => SCREEN,
    bones: () => ({at: camXY, legs: 0}),
    say: t => [t < PAINT + DANCE + 2.0 ? 'GPU のない ESP32-S3（2コア）が、ダンスのデータから液晶 240×320 の画素を作ります。1フレーム平均 14.7 ms（約 68 fps）。その中身を順にたどります。'
                       : 'この絵を動かしているのは、体の中の骨です。まず、骨がどう決まるかから見ていきます。'],
    draw(g, t0) {
      const t = Math.max(0, t0 - PAINT), intro = t0 < PAINT + 0.3;
      const still = ease((t - DANCE) / 0.4);
      /* while it dances the screen stands to the right of the board, then moves to the middle */
      const aside = 1 - ease((t - DANCE - 0.25) / 0.6), photo = 1 - ease((t - DANCE) / 0.25);
      if (photo > 0 && board.naturalWidth) {
        g.globalAlpha = photo;
        g.drawImage(board, 3, 62, 138, 138);
        text(g, 'ESP32-S3', 72, 218, C.ink, 'center', body);
        text(g, '（写真は開発ボード）', 72, 234, C.muted, 'center', small);
        text(g, '写真: VectorVoyager', 72, 262, C.muted, 'center', '8px sans-serif');
        text(g, 'CC BY-SA 4.0（切り抜き）', 72, 273, C.muted, 'center', '8px sans-serif');
        g.globalAlpha = 1;
      }
      g.save(); g.translate((147 - SCREEN[0]) * aside, 0);
      if (intro) {        /* the wireframe, then the triangles band by band as the rasteriser paints them */
        screenBox(g, SCREEN[0], SCREEN[1], 0.88);
        wireAndPaint(g, SCREEN[0], SCREEN[1], 0.88, ease(t0 / 0.5) * (1 - 0.6 * ease((t0 - 3.4) / 0.6)), clamp((t0 - 0.6) / 3.0, 0, 1) * 64);
        g.globalAlpha = ease((t0 - PAINT) / 0.3);
      }
      if (still < 1) danceShot(g, 20 + Math.min(t, DANCE) * 15, SCREEN[0], SCREEN[1], 0.88);
      g.globalAlpha = 1;
      if (still <= 0) return g.restore();
      g.globalAlpha = still;
      const k = ease((t - DANCE - 2.0) / 1.4);
      screenBox(g, SCREEN[0], SCREEN[1], 0.88);
      g.globalAlpha = 1 - 0.65 * k;
      g.imageSmoothingEnabled = false; g.drawImage(finalCv, ...SCREEN); g.imageSmoothingEnabled = true;
      g.globalAlpha = k;
      if (!flying && k > 0) {
        g.save(); g.beginPath(); g.rect(...SCREEN); g.clip();
        for (let b = 0; b < NB; b++) if (body_(b)) { const p = camXY(M.parent[b]), q = camXY(b); line(g, p[0], p[1], q[0], q[1], '#ffd24a', 1.6); dot(g, q[0], q[1], 1.8, '#ffd24a'); }
        g.restore();
      }
      g.globalAlpha = 1;
      g.restore();
    }});
}

/* ---- key frames: several channels at once, a few key poses, and the curve of one channel */
{
  const bez = (c, t) => {
    const [x1, y1, x2, y2] = c.map(v => v / 127);
    if (c[0] === c[1] && c[2] === c[3]) return t;
    let lo = 0, hi = 1, s = t;
    for (let i = 0; i < 14; i++) {
      const is = 1 - s, x = 3 * is * is * s * x1 + 3 * is * s * s * x2 + s * s * s;
      if (Math.abs(x - t) < 1e-4) break;
      if (x < t) lo = s; else hi = s;
      s = (lo + hi) / 2;
    }
    const is = 1 - s; return 3 * is * is * s * y1 + 3 * is * s * s * y2 + s * s * s;
  };
  const slerp = (a, b, t) => {
    let d = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    const s = d < 0 ? -1 : 1; d = Math.abs(d);
    if (d > 0.9995) { const q = a.map((v, i) => v + (s * b[i] - v) * t), n = Math.hypot(...q); return q.map(v => v / n); }
    const th = Math.acos(d), w0 = Math.sin((1 - t) * th) / Math.sin(th), w1 = Math.sin(t * th) / Math.sin(th);
    return a.map((v, i) => v * w0 + s * b[i] * w1);
  };
  const F0 = M.startS * 30, F1 = F0 + 96;                /* the window shown: 3.2 s of motion */
  const KEYPOSE = [F0 + 2, F0 + 32, F0 + 62, F0 + 92];
  const FOCUS = 4;                                       /* 左ひじ: its keys have curves in this window */
  const at = (tr, f) => {
    const K = tr.keys;
    let i = 0;
    while (i < K.length - 2 && K[i + 1].f <= f) i++;
    const a = K[i], z = K[i + 1], u = clamp((f - a.f) / Math.max(1, z.f - a.f), 0, 1);
    return {i, a, z, u, y: bez(z.c, u), q: slerp(a.q, z.q, bez(z.c, u)), x: a.p[0] + (z.p[0] - a.p[0]) * bez(z.cx, u)};
  };
  const isPos = tr => /センター|足IK/.test(tr.name);
  const angle = q => 2 * Math.atan2(Math.hypot(q[0], q[1], q[2]), Math.abs(q[3])) * 57.2958;
  const head = t => F0 + (F1 - F0) * clamp((t - 0.6) / 9, 0, 1);
  /* stepped: the motion stays on the last key of the elbow until the next one comes */
  const heldAt = f => { let v = F0; for (const k of X.tracks[FOCUS].keys) if (k.f <= f && k.f > v) v = k.f; return v; };
  const shown = f => stepped ? heldAt(f) : f;
  const clipOf = f => (f - F0) / 2;
  const marked = new Set(X.tracks.map(t => t.bone));
  const figure = (g, c, cx, cy, s, w, marks) => {
    const B = pose(c), map = (P, b) => [cx + (P[b * 3] - P[3]) * s, cy - (P[b * 3 + 1] - 10.5) * s];
    skeleton(g, B.P, map, C.c, w, b => b > 0 && b < 92);
    if (marks) for (const tr of X.tracks) { const p = map(B.P, tr.bone); dot(g, p[0], p[1], tr.name === X.tracks[FOCUS].name ? 4 : 2.6, tr.name === X.tracks[FOCUS].name ? C.b : C.d); }
  };
  /* gr: top and height of the elbow's graph, which shares the channels' time axis; th: y and scale of the key poses,
     each under its own time */
  const lay = nw => nw ? {W: 360, H: 640, x0: 62, x1: 292, ry: 30, rh: 24, sk: [180, 440, 6.6], gr: [268, 80], th: [584, 2.6]}
                       : {W: 640, H: 500, x0: 72, x1: 380, ry: 30, rh: 25, sk: [535, 190, 12.5], gr: [276, 90], th: [440, 4.6]};
  scenes.push({name: 'キーフレームの補間（多チャンネル）', g: 'c', d: 11, size: nw => [lay(nw).W, lay(nw).H],
    anchor: (nw) => { const L = lay(nw); return [L.sk[0] - 7 * L.sk[2], L.sk[1] - 11 * L.sk[2], 14 * L.sk[2], 22 * L.sk[2]]; },
    bones: (nw, t) => {
      const L = lay(nw), P = pose(clipOf(shown(head(t)))).P;
      return {at: b => [L.sk[0] + (P[b * 3] - P[3]) * L.sk[2], L.sk[1] - (P[b * 3 + 1] - 10.5) * L.sk[2]], legs: 0,
              col: fleshAt(t, 11) > 0.5 ? YELLOW : C.c};
    },
    say: () => ['骨ごとに「何フレーム目で、どの向き・位置か」を持つ列（チャンネル）があります。キーは飛び飛びで、時刻は全チャンネル共通。間は後ろのキーのベジェ曲線で補間します。129 本を毎フレーム計算します。'],
    draw(g, t, nw) {
      const L = lay(nw), f = head(t), fx = v => L.x0 + (v - F0) / (F1 - F0) * (L.x1 - L.x0);
      text(g, 'チャンネル（◆ = キー）', 4, 14, C.muted, 'left', small);
      text(g, `フレーム ${f.toFixed(1)}`, L.x1, 14, C.b, 'right', mono);
      const bottom = L.ry + X.tracks.length * L.rh;
      for (const k of KEYPOSE) line(g, fx(k), L.ry - 6, fx(k), bottom - 6, C.line, 1, [3, 3]);
      X.tracks.forEach((tr, j) => {
        const y = L.ry + j * L.rh + 6, s = at(tr, f), foc = j === FOCUS;
        if (foc) { g.fillStyle = C.bSoft; g.fillRect(0, y - 11, L.W === 360 ? 360 : L.x1 + 74, L.rh - 2); }
        text(g, tr.name, 4, y + 4, foc ? C.b : C.ink, 'left', small);
        line(g, L.x0, y, L.x1, y, C.line);
        if (s.a.f <= F1 && s.z.f >= F0) line(g, fx(clamp(s.a.f, F0, F1)), y, fx(clamp(s.z.f, F0, F1)), y, foc ? C.b : C.c, 3);
        for (const k of tr.keys) {
          if (k.f < F0 - 1 || k.f > F1) continue;
          const x = fx(k.f), on = k === s.a || k === s.z;
          poly(g, [[x, y - 5], [x + 4.5, y], [x, y + 5], [x - 4.5, y]], on ? (foc ? C.b : C.c) : C.soft, on ? (foc ? C.b : C.c) : C.muted);
        }
        text(g, isPos(tr) ? `x ${f2(s.x, 1)}` : `${angle(s.q).toFixed(0)}°`, L.x1 + (nw ? 64 : 68), y + 4, foc ? C.b : C.muted, 'right', mono10);
      });
      line(g, fx(f), L.ry - 10, fx(f), L.gr[0] + L.gr[1], C.b, 2);
      /* the pose of the play head, the channels' bones marked */
      if (!flying) figure(g, clipOf(shown(f)), L.sk[0], L.sk[1], L.sk[2], 1.5, true);
      dress(g, clipOf(shown(f)), frontView(L.sk[0], L.sk[1], L.sk[2], pose(clipOf(shown(f))).P[3]), fleshAt(t, 11));
      text(g, 'いまの姿勢', L.sk[0], L.sk[1] + 11.5 * L.sk[2] + 4, C.muted, 'center', small);
      /* the focused channel over the whole stretch, on the same time axis as the rows */
      const tr = X.tracks[FOCUS], [gy, gh] = L.gr, cur = at(tr, f);
      const deg = v => angle(at(tr, v).q), TOP = 150, py = v => gy + gh - clamp(v / TOP, 0, 1) * gh;
      text(g, `${tr.name}の角度`, 4, gy + 12, C.b, 'left', small);
      g.strokeStyle = C.line; g.strokeRect(L.x0, gy, L.x1 - L.x0, gh);
      for (const v of [0, 75, 150]) {
        line(g, L.x0, py(v), L.x1, py(v), C.line, 1, [2, 4]);
        text(g, `${v}°`, L.x0 - 5, clamp(py(v) + 3, gy + 26, gy + gh), C.muted, 'right', mono10);
      }
      const curve = (to, color, w) => {
        g.strokeStyle = color; g.lineWidth = w; g.beginPath(); g.moveTo(fx(F0), py(deg(F0)));
        for (let v = F0 + 0.5; v <= to; v += 0.5) g.lineTo(fx(v), py(deg(shown(v))));
        g.stroke(); g.lineWidth = 1;
      };
      curve(F1, C.line, 1.5);
      curve(f, C.b, 2.5);
      for (const k of tr.keys) if (k.f >= F0 && k.f <= F1) {
        const x = fx(k.f), y = py(deg(k.f)), on = k === cur.a || k === cur.z;
        poly(g, [[x, y - 4], [x + 3.5, y], [x, y + 4], [x - 3.5, y]], on ? C.b : C.soft, on ? C.b : C.muted);
      }
      const now_ = deg(shown(f));
      dot(g, fx(f), py(now_), 4.5, C.b);
      text(g, `${now_.toFixed(0)}°`, L.x1 + (nw ? 64 : 68), py(now_) + 4, C.b, 'right', mono10);
      text(g, stepped ? 'キーの値をそのまま使う → 階段状（カクカク）' : `キー ${cur.a.f} → ${cur.z.f}: 時間 ${cur.u.toFixed(2)} → 進み ${cur.y.toFixed(2)}`, L.x1, gy - 6, stepped ? C.b : C.ink, 'right', small);
      /* key poses */
      const [ty, ts] = L.th;
      text(g, '代表的な時刻の姿勢', 4, ty - 11.5 * ts - 6, C.muted, 'left', small);
      KEYPOSE.forEach(k => {
        const cx = fx(k) + (nw ? 0 : 8), near = Math.abs(f - k) < 8, half = nw ? 28 : 40;
        if (near) { g.fillStyle = C.cSoft; g.fillRect(cx - half, ty - 11.5 * ts, 2 * half, 22 * ts); }
        g.save(); g.globalAlpha = f >= k - 8 ? 1 : 0.35; figure(g, clipOf(k), cx, ty, ts, 1, false); g.restore();
        text(g, `f ${k}`, cx, ty + 11.5 * ts + 4, near ? C.c : C.muted, 'center', mono10);
      });
    }});
}
/* 3: the skeleton, parents first. Frames below are 1/15 s: after the join it stands still for 15, fills in,
   dances, stands still for 10, and takes 5 to pick out what the IK scene is about */
{
  const HOLD = JOIN_S + 15 / 15, FILL = HOLD + 2.8, STOP = FILL + 2.0, TRY = 4.6, MARK = STOP + TRY + 10 / 15, D = MARK + 5 / 15;
  /* FK alone on the model's left leg, seen from the side: the thigh and knee angles are set one at a time and
     the foot lands where they put it. The ring is where the foot is in this frame. The rest of the body faint */
  const KEYS = [[-0.5, -1.0], [0.45, -1.0], [0.45, -0.55], [-0.2, -0.55], [-0.2, 0.3], [0.12, 0.3], [0.12, -0.12], [0, -0.12], [0, 0]];
  const legAt = u => {
    const q = clamp(u, 0, 0.9999) * (KEYS.length - 1), i = Math.floor(q), k = ease((q - i) / 0.8), A_ = KEYS[i], B_ = KEYS[i + 1];
    return {da: A_[0] + (B_[0] - A_[0]) * k, db: A_[1] + (B_[1] - A_[1]) * k, hip: A_[0] !== B_[0]};
  };
  const SIDE = side(279, 152, 11, 10.5);
  const tryFK = (g, t) => {
    const u = (t - STOP) / TRY, show = ease((t - STOP) / 0.4) * (1 - ease((t - STOP - TRY) / 0.4));
    if (show <= 0 || !LEGS.length) return;
    const P = pose(20).P, L_ = LEGS[0];
    const H_ = SIDE(P, L_.links[1]), K0 = SIDE(P, L_.links[0]), F0 = SIDE(P, L_.eff);
    const l1 = Math.hypot(K0[0] - H_[0], K0[1] - H_[1]), l2 = Math.hypot(F0[0] - K0[0], F0[1] - K0[1]);
    const t1 = Math.atan2(K0[1] - H_[1], K0[0] - H_[0]), t2 = Math.atan2(F0[1] - K0[1], F0[0] - K0[0]) - t1;
    const legPts = (da, db) => { const K = [H_[0] + l1 * Math.cos(t1 + da), H_[1] + l1 * Math.sin(t1 + da)];
      return [K, [K[0] + l2 * Math.cos(t1 + da + t2 + db), K[1] + l2 * Math.sin(t1 + da + t2 + db)]]; };
    g.save(); g.globalAlpha = show;
    g.fillStyle = C.panel; g.strokeStyle = C.line; g.fillRect(202, 28, 154, 262); g.strokeRect(202, 28, 154, 262);
    g.beginPath(); g.rect(202, 28, 154, 262); g.clip();
    text(g, 'FK だけで左足を置く', 279, 44, C.ink, 'center', small);
    g.globalAlpha = show * 0.22;
    dress(g, 20, (x, y, z) => [279 + z * 11, 152 - (y - 10.5) * 11, -x], 1);
    skeleton(g, P, SIDE, C.muted, 1.2, b => body_(b));
    g.globalAlpha = show;
    const {da, db, hip} = legAt(u), [K, F] = legPts(da, db);
    for (let n = 1; n <= 24 && u - n * 0.012 >= 0; n++) { const p = legAt(u - n * 0.012), q = legPts(p.da, p.db)[1]; dot(g, q[0], q[1], 1.5, C.muted); }
    g.strokeStyle = C.b; g.lineWidth = 2.5; g.beginPath(); g.arc(F0[0], F0[1], 8, 0, 7); g.stroke(); g.lineWidth = 1;
    line(g, H_[0], H_[1], K[0], K[1], C.c, 5); line(g, K[0], K[1], F[0], F[1], C.c, 5);
    [H_, K, F].forEach(p => dot(g, p[0], p[1], 4, C.ink));
    const J = hip ? H_ : K;
    if (u < 0.99) { g.strokeStyle = C.d; g.lineWidth = 2; g.beginPath(); g.arc(J[0], J[1], 10, 0, 7); g.stroke(); g.lineWidth = 1; }
    text(g, u >= 0.99 ? 'やっと届いた' : hip ? 'ももを回す' : 'ひざを回す', 279, 64, u >= 0.99 ? C.b : C.d, 'center', body);
    text(g, '角度を変えるたびに足がずれる', 279, 284, C.muted, 'center', small);
    g.restore();
  };
  const map = front(180, 150, 12.5, 10.5);
  const frameAt = t => 20 + clamp(t - FILL, 0, STOP - FILL) * 15;
  const state = t => {
    if (t >= FILL) { const P = pose(frameAt(t)).P; return {k: maxDepth + 2, at: b => map(P, b)}; }
    const k = clamp((t - HOLD) / (FILL - HOLD - 0.2), 0, 1) * (maxDepth + 1), P = pose(20).P;
    return {k, at: b => depth[b] < k ? map(P, b) : map(M.rest, b)};
  };
  const mark = t => ease((t - MARK) / (D - MARK));
  scenes.push({name: '骨格（親から順に）', g: 'c', d: D, anchor: () => [90, 20, 180, 260],
    bones: (nw, t) => ({at: state(t).at, legs: mark(t), col: fleshIn(t) > 0.5 ? YELLOW : t < HOLD ? C.line : t < STOP - 0.4 ? C.c : YELLOW}),
    say: t => ['骨は 197 本。親の位置と向きに自分の回転を重ねて、根元の「全ての親」から順に決めます。',
               t < HOLD ? 'これは何も動かしていない初期の姿勢です。' : t < FILL ? `いま確定した深さ: ${Math.min(maxDepth, Math.floor(state(t).k))} / ${maxDepth}`
               : t < STOP ? '全部決まったら、次のフレームでまた同じことをします。' : t < MARK ? 'FK では関節の角度を決め、足の位置はその結果です。狙った所に足を置くには、角度を何度も合わせ直すことになります。' : 'ただし脚だけは、決め方が逆です。足首の位置から、ももとひざを求めます（IK）。',
               '回転を別の骨から分けてもらう「付与」もここで計算します。'],
    draw(g, t) {
      if (flying) return;
      const S = state(t), m = mark(t);
      g.globalAlpha = 1 - 0.65 * m;
      skeleton(g, null, (P, b) => S.at(b), b => depth[b] < S.k ? C.c : C.line, 1.6, b => M.parent[b] > 0);
      g.globalAlpha = 1;
      dress(g, t < HOLD ? REST : frameAt(t), frontView(180, 150, 12.5), Math.max(fleshIn(t), ease((t - (STOP - 0.7)) / 0.5) * (1 - 0.65 * m)));
      if (t >= HOLD && t < FILL) for (let b = 0; b < NB; b++) if (Math.floor(S.k) === depth[b]) { const p = S.at(b); dot(g, p[0], p[1], 2.5, C.b); }
      if (m > 0) legsOn(g, S.at, m, true);
      if (!flying) tryFK(g, t);
    }});
}


/* ---- IK: both legs */
{
  const iks = [];
  for (let i = 0; i < IKS.length;) { const n = IKS[i + 2]; iks.push({bone: IKS[i], eff: IKS[i + 1], links: [...IKS.subarray(i + 3, i + 3 + n)]}); i += 3 + n; }
  /* the legs: ankle (effector) under knee (links[0]) under thigh (links[1]); +x is the model's left */
  const legs = iks.filter(k => k.links.length === 2 && M.parent[k.eff] === k.links[0] && M.parent[k.links[0]] === k.links[1])
                  .sort((a, b) => M.rest[b.eff * 3] - M.rest[a.eff * 3]);
  LEGS = legs;
  const B = pose(20), sv = b => [B.P[b * 3 + 2], -B.P[b * 3 + 1]];
  const rotAbout = (pts, j, a) => pts.map((p, i) => i <= j ? p : [pts[j][0] + (p[0] - pts[j][0]) * Math.cos(a) - (p[1] - pts[j][1]) * Math.sin(a),
                                                                  pts[j][1] + (p[0] - pts[j][0]) * Math.sin(a) + (p[1] - pts[j][1]) * Math.cos(a)]);
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  /* a 2D CCD with each leg's own lengths in the side view, from a leg swung away from its target */
  const solve = (leg, i) => {
    const J0 = sv(leg.links[1]), J1 = sv(leg.links[0]), E = sv(leg.eff), T = sv(leg.bone);
    const L1 = Math.hypot(J1[0] - J0[0], J1[1] - J0[1]), L2 = Math.hypot(E[0] - J1[0], E[1] - J1[1]);
    const side_ = Math.sign(cr(J0, E, J1)) || 1;
    const chain = (swing, bend) => {
      const a1 = Math.PI / 2 + swing, a2 = a1 + bend, k = [J0[0] + L1 * Math.cos(a1), J0[1] + L1 * Math.sin(a1)];
      return [J0.slice(), k, [k[0] + L2 * Math.cos(a2), k[1] + L2 * Math.sin(a2)]];
    };
    const sw = i ? 0.65 : 0.95;
    let cur = chain(-sw, 0.7);
    if (Math.sign(cr(cur[0], cur[2], cur[1])) !== side_) cur = chain(sw, -0.7);
    const steps = [];
    for (let it = 0; it < 4; it++) for (const j of [1, 0]) {
      const e = [cur[2][0] - cur[j][0], cur[2][1] - cur[j][1]], v = [T[0] - cur[j][0], T[1] - cur[j][1]];
      const a = Math.atan2(e[0] * v[1] - e[1] * v[0], e[0] * v[0] + e[1] * v[1]);
      steps.push({j, a, from: cur});
      cur = rotAbout(cur, j, a);
    }
    return {J0, T, span: L1 + L2, steps, end: cur};
  };
  const sol = legs.map(solve), NS = sol[0].steps.length;
  /* second at which each CCD step starts: the first ones slow enough to follow, then quick */
  /* the legs stay still after the join so the picture can be read before anything turns */
  const START = JOIN_S + 2.0;
  const TAKES = [1.4, 1.2, 0.7, 0.5, 0.35, 0.3, 0.25, 0.25];
  const STEP = TAKES.reduce((K, d, i) => K.concat([[K[i][0] + d, i + 1]]), [[START, 0]]);
  const stepAt = t => warp(t, STEP);                 /* 0 .. NS, whole numbers where a step starts */
  /* part 2: the runtime's own solution over time. Only the targets are given; thigh and knee follow */
  const MOVE = START + 5.8, D = MOVE + 9.2, RATE = 11;                     /* second where part 2 starts; clip frames per second */
  const clipAt = t => clamp((t - MOVE) * RATE, 0, 100);
  const angles = (c, leg) => {
    const P = pose(c).P, v = (a, b) => [0, 1, 2].map(k => P[b * 3 + k] - P[a * 3 + k]);
    const between = (a, b) => Math.acos(clamp((a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / (Math.hypot(...a) * Math.hypot(...b)), -1, 1)) * 57.2958;
    const thigh = v(leg.links[1], leg.links[0]), shin = v(leg.links[0], leg.eff);
    return [between(thigh, [0, -1, 0]), between(thigh, shin)];
  };
  const followMap = P => {
    const yaw = 0.7, cx = P[3], cz = P[5];
    return (Q, b) => [78 + ((Q[b * 3] - cx) * Math.cos(yaw) + (Q[b * 3 + 2] - cz) * Math.sin(yaw)) * 11.5, 160 - (Q[b * 3 + 1] - 10) * 11.5];
  };
  const follow = (g, t) => {
    const c = clipAt(t), P = pose(c).P, map = followMap(P);
    line(g, 5, 275, 155, 275, C.line, 2);
    if (!flying) skeleton(g, P, map, C.line, 1.4, b => b > 0 && b < 92 && M.parent[b] > 0);
    {
      const yaw = 0.7, cx = P[3], cz = P[5], cs = Math.cos(yaw), sn = Math.sin(yaw);
      dress(g, c, (x, y, z) => [78 + ((x - cx) * cs + (z - cz) * sn) * 11.5, 160 - (y - 10) * 11.5, (z - cz) * cs - (x - cx) * sn],
            fleshAt(t, D));
    }
    if (!flying) legs.forEach((k, i) => {
      const col = i ? C.d : C.c;
      /* where the target has been */
      for (let n = 1; n <= 14; n++) {
        const q = map(pose(Math.max(0, c - n * 1.2)).P, k.bone);
        g.globalAlpha = 0.5 * (1 - n / 15); dot(g, q[0], q[1], 2.5, C.b); g.globalAlpha = 1;
      }
      skeleton(g, P, map, col, 4, b => b === k.eff || b === k.links[0]);
      for (const b of [k.links[1], k.links[0], k.eff]) { const q = map(P, b); dot(g, q[0], q[1], 2.8, C.ink); }
      const a = map(P, k.bone);
      g.strokeStyle = C.b; g.lineWidth = 2.5; g.beginPath(); g.arc(a[0], a[1], 8, 0, 7); g.stroke(); g.lineWidth = 1;
    });
    text(g, '指定するのは輪（目標）だけ', 80, 294, C.b, 'center', small);
    /* the angles the solver came up with */
    const X0 = 196, W_ = 152;
    ['もも（真下から）', 'ひざの曲げ'].forEach((name, row) => {
      const top = 34 + row * 128, H_ = 92;
      text(g, name + 'の角度', X0, top - 8, C.ink, 'left', small);
      g.strokeStyle = C.line; g.strokeRect(X0, top, W_, H_);
      legs.forEach((k, i) => {
        const col = i ? C.d : C.c;
        g.strokeStyle = col; g.lineWidth = 2; g.beginPath();
        for (let q = 0; q <= c; q += 1) {
          const y = top + H_ - clamp(angles(q, k)[row] / 130, 0, 1) * H_, x = X0 + q / 100 * W_;
          q ? g.lineTo(x, y) : g.moveTo(x, y);
        }
        g.stroke(); g.lineWidth = 1;
        text(g, `${i ? '右' : '左'} ${angles(c, k)[row].toFixed(0)}°`, X0 + (i ? 76 : 0), top + H_ + 14, col, 'left', mono10);
      });
    });
    text(g, '角度は IK が毎フレーム決める', X0 + W_ / 2, 294, C.muted, 'center', small);
  };
  scenes.push({name: 'IK（両脚を目標へ曲げる）', g: 'c', d: D, anchor: () => [30, 20, 120, 260],
    bones: (nw, t) => {
      const P = pose(t < MOVE ? 20 : clipAt(t)).P, map = t < MOVE ? side(70, 150, 11, 10.5) : followMap(P);
      return {at: b => map(P, b), legs: 1, col: fleshAt(t, D) > 0.5 ? YELLOW : C.line};
    },
    say: t => {
      if (t >= MOVE) return ['IK のおかげで、動きのデータは足首の目標を動かすだけで済み、ももとひざは勝手に付いてきます。関節の角度を1つずつ指定して、足を狙った場所に置くのは大変です。（実機の計算結果をそのまま表示）'];
      const n = Math.min(NS - 1, Math.floor(stepAt(t)));
      return [`足首が目標（足IKの骨、輪）に届くように、ひざ → もも の順に少しずつ回します（CCD 法）。いま ${n + 1} 回目: ${n % 2 ? 'もも' : 'ひざ'}。右の2本は脚ごとに2次元へ簡略化した図で、実機は IK 7 本を3次元で解き、左右の脚を2コアで分けます。`];
    },
    draw(g, t) {
      if (t >= MOVE) { g.globalAlpha = clamp((t - MOVE) / 0.5, 0, 1); follow(g, t); g.globalAlpha = 1; return; }
      const Bp = pose(20), map = side(70, 150, 11, 10.5);
      if (!flying) skeleton(g, Bp.P, map, C.line, 1.4, b => b > 0 && b < 92);
      dress(g, 20, (x, y, z) => [70 + z * 11, 150 - (y - 10.5) * 11, -x], fleshIn(t));
      if (!flying) legs.forEach((k, i) => {
        const col = i ? C.d : C.c, a = map(Bp.P, k.bone);
        skeleton(g, Bp.P, map, col, 3, b => b === k.eff || b === k.links[0]);
        g.strokeStyle = col; g.lineWidth = 2; g.beginPath(); g.arc(a[0], a[1], 7, 0, 7); g.stroke(); g.lineWidth = 1;
      });
      text(g, '横から（両脚）', 70, 292, C.muted, 'center', small);
      sol.forEach((s, i) => {
        const col = i ? C.d : C.c, sc = 180 / s.span, ox = (i ? 305 : 200) - s.J0[0] * sc, oy = 58 - s.J0[1] * sc, m = p => [ox + p[0] * sc, oy + p[1] * sc];
        const q = stepAt(t), n = Math.min(NS - 1, Math.floor(q)), k = ease((q - n) / 0.8);
        const st = s.steps[n], pts = q >= NS ? s.end : rotAbout(st.from, st.j, st.a * k);
        const tg = m(s.T), P2 = pts.map(m);
        g.strokeStyle = C.b; g.lineWidth = 2; g.beginPath(); g.arc(tg[0], tg[1], 10, 0, 7); g.stroke(); g.lineWidth = 1;
        line(g, P2[0][0], P2[0][1], P2[1][0], P2[1][1], col, 6); line(g, P2[1][0], P2[1][1], P2[2][0], P2[2][1], col, 6);
        P2.forEach(p => dot(g, p[0], p[1], 5, C.ink));
        if (q < NS) {
          const j = P2[st.j];
          g.strokeStyle = C.b; g.lineWidth = 2; g.beginPath(); g.arc(j[0], j[1], 12, 0, 7); g.stroke(); g.lineWidth = 1;
          line(g, j[0], j[1], tg[0], tg[1], C.b, 1, [4, 4]);
        }
        text(g, i ? '右脚' : '左脚', P2[0][0], 30, col, 'center', body);
        text(g, `差 ${Math.hypot(pts[2][0] - s.T[0], pts[2][1] - s.T[1]).toFixed(2)}`, i ? 305 : 200, 280, C.muted, 'center', mono10);
      });
      text(g, '輪 = 目標', 252, 296, C.b, 'center', small);
    }});
}
/* 4: physics */
{
  const NR = X.nrb, dynIndex = new Int16Array(NR).fill(-1);
  let nd = 0;
  for (let r = 0; r < NR; r++) if (RIG[r * 9 + 2] !== 0 && RIG[r * 9] >= 0) dynIndex[r] = nd++;
  const rigidAt = (P, q, r) => {
    const b = RIG[r * 9], o = qrot(q, RIG[r * 9 + 6] / 100 - M.rest[b * 3], RIG[r * 9 + 7] / 100 - M.rest[b * 3 + 1], RIG[r * 9 + 8] / 100 - M.rest[b * 3 + 2]);
    return [P[0] + o[0], P[1] + o[1], P[2] + o[2]];
  };
  const on = (B, r) => { const b = RIG[r * 9]; return rigidAt(B.P.subarray(b * 3, b * 3 + 3), bq(B, b), r); };
  const off = (c, r) => {
    const k = dynIndex[r], i0 = Math.floor(clamp(c, 0, CF - 1)), i1 = Math.min(CF - 1, i0 + 1), w = c - i0;
    const at = i => { const o = (i * nd + k); return rigidAt([OFFP[o * 3] / 100, OFFP[o * 3 + 1] / 100, OFFP[o * 3 + 2] / 100], [...OFFR.subarray(o * 4, o * 4 + 4)].map(v => v / 32000), r); };
    const a = at(i0), b = at(i1);
    return a.map((v, j) => v + (b[j] - v) * w);
  };
  scenes.push({name: '物理（髪・スカート）', g: 'c', d: 8, anchor: () => [90, 20, 180, 260],
    bones: (nw, t) => { const P = pose(20 + t * 11).P; return {at: b => [180 + P[b * 3] * 12.5, 150 - (P[b * 3 + 1] - 10.5) * 12.5], legs: 0, col: fleshAt(t, 8) > 0.5 ? YELLOW : C.line}; },
    say: () => ['髪・スカート・ネクタイは剛体 45 個（動くもの 27 個）を、ばね付きの関節 27 本でつないだもの。1/60 秒ごとに重力で進め、拘束を 10 回解きます。点線の円は物理を切ったときの位置です。'],
    draw(g, t) {
      const c = 20 + t * 11, B = pose(c), map = (P, b) => [180 + P[b * 3] * 12.5, 150 - (P[b * 3 + 1] - 10.5) * 12.5];
      const m3 = p => [180 + p[0] * 12.5, 150 - (p[1] - 10.5) * 12.5];
      if (!flying) skeleton(g, B.P, map, C.line, 1);
      const on_ = fleshAt(t, 8);
      dress(g, c, frontView(180, 150, 12.5), on_);
      g.save(); g.globalAlpha *= 1 - 0.7 * on_;
      for (let j = 0; j < X.njoint; j++) {
        const a = m3(on(B, JOINT[j * 2])), b = m3(on(B, JOINT[j * 2 + 1]));
        line(g, a[0], a[1], b[0], b[1], C.c, 1.2);
      }
      for (let r = 0; r < NR; r++) {
        const rad = Math.max(2, RIG[r * 9 + 3] / 100 * 12.5), p = m3(on(B, r));
        if (dynIndex[r] >= 0) {
          const q = m3(off(c, r));
          g.save(); g.setLineDash([3, 3]); g.strokeStyle = C.muted; g.beginPath(); g.arc(q[0], q[1], rad, 0, 7); g.stroke(); g.restore();
          g.save(); g.globalAlpha *= 0.75; dot(g, p[0], p[1], rad, C.b); g.restore();
        } else if (RIG[r * 9 + 2] === 0) {
          g.strokeStyle = C.c; g.beginPath(); g.arc(p[0], p[1], rad, 0, 7); g.stroke();
        }
      }
      g.restore();
      text(g, 'オレンジ: 動く剛体　青の輪: 骨に付いて動く剛体　青線: 関節', 6, 294, C.muted, 'left', small);
    }});
}

/* ---- the chapter pages' own figures */
const wideSize = o => nw => nw ? [360, o.narrow.h] : [640, o.h];
const figF = nw => ({narrow: nw, ov: true});
const set = (o, group, v) => o.buttons[group].set(v);

/* the camera */
{
  const o = FIGS.cam, tmp = document.createElement('canvas');
  const R = o.screenRect, pk = 360 / 560;
  scenes.push({name: 'カメラ変換（視点と透視）', g: 'd', d: 13,
    size: nw => nw ? [360, 314] : [640, o.h],
    anchor: (nw, end) => !end ? (nw ? [90, 60, 180, 240] : [200, 40, 240, 370]) : nw ? [(R[0] - 40) * pk, 54 + (R[1] - 36) * pk, R[2] * pk, R[3] * pk] : R,
    say: () => ['骨が決まったら、次は見る側です。世界ごと動かしてカメラを原点に置き、遠いほど中心へ寄せると、正面から見た形が画面になります。このカメラと投影の行列を、次は骨の行列に掛けます。'],
    draw(g, t, nw, res) {
      const p = clamp(t / 12.3, 0, 0.985);
      if (!nw) return o.draw(g, p, figF(false));
      /* phone: as the chapter page, the label and the picture cut out of a larger canvas */
      tmp.width = 640 * res; tmp.height = o.narrow.h * res;
      const tg = tmp.getContext('2d');
      tg.setTransform(res, 0, 0, res, 0, 0); tg.font = body;
      o.draw(tg, p, figF(true));
      let y = 0;
      for (const [sx, sy, sw, sh] of o.narrow.panels) {
        const k = Math.min(360 / sw, 1.25);
        g.drawImage(tmp, sx * res, sy * res, sw * res, sh * res, (360 - sw * k) / 2, y, sw * k, sh * k);
        y += sh * k + 8;
      }
    }});
}

/* ---- bone matrices: one per bone, and mixed ones for the vertices between two bones */
{
  const mm = (A_, B_) => { const o = new Array(16).fill(0); for (let c = 0; c < 4; c++) for (let r = 0; r < 4; r++) for (let k = 0; k < 4; k++) o[c * 4 + r] += A_[k * 4 + r] * B_[c * 4 + k]; return o; };
  const VP = mm(M.proj, M.view);
  const world = (B, b) => {
    const [x, y, z, w] = bq(B, b);
    const Rm = [1 - 2 * (y * y + z * z), 2 * (x * y + z * w), 2 * (x * z - y * w), 0,
                2 * (x * y - z * w), 1 - 2 * (x * x + z * z), 2 * (y * z + x * w), 0,
                2 * (x * z + y * w), 2 * (y * z - x * w), 1 - 2 * (x * x + y * y), 0, 0, 0, 0, 1];
    const r = M.rest.subarray(b * 3, b * 3 + 3);
    for (let k = 0; k < 3; k++) Rm[12 + k] = B.P[b * 3 + k] - (Rm[k] * r[0] + Rm[4 + k] * r[1] + Rm[8 + k] * r[2]);
    return Rm;
  };
  const NAMED = [[1, 'センター'], [4, '上半身'], [7, '頭'], [21, '左腕'], [23, '左ひじ'], [44, '左足'], [45, '左ひざ']];
  const nMixedV = M.vweight.reduce((n, w) => n + (w > 0 ? 1 : 0), 0);
  /* a bent tube around a joint: with one matrix per vertex, or the two mixed by weight */
  /* the real left arm raised at its root (左腕; the elbow of this model has few mixed vertices): every vertex follows its bone (the one with more weight), or the two
     bones mixed by weight; the rest of the body faint. Front view of the rest pose */
  const under = (b, top) => { for (; b > 0; b = M.parent[b]) if (b === top) return true; return b === top; };
  let ARM = null;
  const arm = () => {
    if (ARM) return ARM;
    const inArm = v => under(M.vbone[2 * v], 20) || (M.vweight[v] > 0 && under(M.vbone[2 * v + 1], 20));
    const faces = [], rest = [];
    for (let f = 0; f < NF; f++) {
      if (M.fcol[f] === KEY) continue;
      const vs = [0, 1, 2].map(k => M.faces[3 * f + k]);
      (vs.every(inArm) ? faces : rest).push(f);
    }
    return ARM = {faces, rest, E: [M.rest[21 * 3], M.rest[21 * 3 + 1]]};
  };
  const elbow = (g, ox, oy, s, mixed, a, zoom = 0, wire = 0) => {
    const {faces, rest, E} = arm(), k = (20 + 45 * zoom) * s, co = Math.cos(a), si = Math.sin(a), ey = oy + 40 * s;
    const at = (x, y) => [ox + (x - E[0]) * k, ey - (y - E[1]) * k];
    g.save(); g.beginPath(); g.rect(ox - 135 * s, oy - 58 * s, 270 * s, 205 * s); g.clip();
    const still = [];
    for (let v = 0; v < NV; v++) still.push([...at(M.vrest[3 * v], M.vrest[3 * v + 1]), -M.vrest[3 * v + 2]]);
    g.globalAlpha = 0.2; A.paint(g, M.faces, rest, still, f => rgb(M.fcol[f])); g.globalAlpha = 1;
    const pos = v => {
      const x = M.vrest[3 * v], y = M.vrest[3 * v + 1], dx = x - E[0], dy = y - E[1];
      const turned = [E[0] + dx * co - dy * si, E[1] + dx * si + dy * co];
      const p = b => under(b, 21) ? turned : [x, y];
      const w = M.vweight[v] / 100, b0 = M.vbone[2 * v], b1 = M.vbone[2 * v + 1];
      let q;
      if (!w) q = p(b0);
      else if (!mixed) q = p(w >= 0.5 ? b1 : b0);
      else { const q0 = p(b0), q1 = p(b1); q = [q0[0] * (1 - w) + q1[0] * w, q0[1] * (1 - w) + q1[1] * w]; }
      return [...at(q[0], q[1]), -M.vrest[3 * v + 2]];
    };
    const pts = [];
    for (let v = 0; v < NV; v++) pts.push(pos(v));
    g.globalAlpha = 1 - 0.85 * wire; A.paint(g, M.faces, faces, pts, f => rgb(M.fcol[f])); g.globalAlpha = 1;
    if (wire > 0) {        /* the mesh: blue vertices follow one bone, orange ones mix two */
      g.globalAlpha = wire;
      for (const f of faces) poly(g, [0, 1, 2].map(j => pts[M.faces[3 * f + j]]), null, C.ink, 0.6);
      const seen = new Set();
      for (const f of faces) for (let j = 0; j < 3; j++) { const v = M.faces[3 * f + j]; if (seen.has(v)) continue; seen.add(v); dot(g, pts[v][0], pts[v][1], 1.6, M.vweight[v] ? C.b : C.c); }
      g.globalAlpha = 1;
    }
    g.restore();
    dot(g, ox, ey, 3.5, C.b);
  };
  const FH = 46;   /* the formula under the picture */
  const lay = nw => nw ? {W: 360, H: 600 + FH, HB: 600, sk: [142, 140, 8.6], gx: 180, gy: 30, T: 8.4, mx: 188, my: 244, el: [[92, 420], [272, 420]], es: 0.58, ey: 346,
                          mm: [[104, 372], [104, 456], [104, 540]], op: [[60, 436], [60, 520]], sc: [0, 70, 1.5]}
                       : {W: 640, H: 500 + FH, HB: 500, sk: [164, 150, 10.5], gx: 232, gy: 34, T: 9, mx: 454, my: 70, el: [[180, 376], [470, 376]], es: 0.7, ey: 334,
                          mm: [[20, 376], [235, 376], [450, 376]], op: [[209, 400], [424, 400]], sc: [140, 10, 1.5]};
  /* three of the 244 mixed matrices: entry, names of its two bones */
  const EX = [[219, '左ひざ', '左足', 'ひざ'], [36, '左肩', '左腕', '肩'], [44, '上半身', '下半身', '腰']].map(([i, na, nb, where]) => {
    const a = MIX[i * 3], b = MIX[i * 3 + 1], w = MIX[i * 3 + 2];
    let n = 0;
    for (let v = 0; v < NV; v++) if (M.vweight[v] === w && M.vbone[v * 2] === a && M.vbone[v * 2 + 1] === b) n++;
    return {i, a, b, w: w / 100, na, nb, where, n};
  });
  const T_NAMED = 2.2, T_MIX = 4.9, T_BEND = T_MIX + 4.9, T_VERT = T_BEND + 5.6, T_WIRE = T_VERT + 1.7, T_PAINT = T_WIRE + 1.0, D = T_PAINT + 2.4;
  const B0 = T_VERT - 0.3;   /* the vertex transform is a scene of its own, after the camera: its time 0 is B0 here */
  /* the formula at the bottom, the part being shown in colour */
  const formula = (g, L, parts) => {
    const nw = L.W < 400, y = L.HB + (nw ? 18 : 22);
    line(g, 8, L.HB + 2, L.W - 8, L.HB + 2, C.line);
    parts.forEach((lineParts, j) => {
      let x = nw ? 8 : 16;
      const font = nw ? small : body;
      for (const [str, col] of lineParts) { text(g, str, x, y + j * (nw ? 18 : 22), col || C.ink, 'left', font); g.font = font; x += g.measureText(str).width; }
    });
  };
  const NAMED_AT = [2.9, 3.6, 3.85, 4.05, 4.25, 4.45];   /* when the next bone is shown */
  const exAt = t => EX[t < T_MIX + 2.6 ? 0 : t < T_MIX + 3.9 ? 1 : 2];
  const matrix = (g, x, y, S_, title, color) => {
    text(g, title, x, y - 18, color, 'left', small);
    for (let r = 0; r < 4; r++) for (let c = 0; c < 4; c++) text(g, f2(S_[c * 4 + r]), x + c * 42 + 36, y + r * 15, C.ink, 'right', mono10);
    g.strokeStyle = color; g.strokeRect(x - 3, y - 12, 170, 62);
  };
  const SAY_A = t => {
      if (t < T_MIX) return ['関節の角度で決めたポーズを、骨ごとに 4×4 の行列（回転と移動）で表します。マス目の番号 = 骨の番号です。'];
      if (t < T_BEND) { const e = exAt(t); return [`関節の近くの頂点には、2本の骨の行列を割合で足した行列を使います。例（${e.where}）: ${e.na} ${Math.round((1 - e.w) * 100)}% + ${e.nb} ${Math.round(e.w * 100)}%。成分ごとに足すだけで、この行列を使う頂点は ${e.n} 個です。`]; }
      if (t < T_VERT) return [`混ぜずに片方の行列だけを使うと、折れ目が崩れます。混ぜると滑らかに曲がります（このモデルで ${nMixedV.toLocaleString()} 頂点）。同じ組み合わせは 244 個にまとめて先に作ります。`];
      if (t < T_WIRE) return [`骨の行列に、カメラと投影の行列も先に掛けておきます。${NV.toLocaleString()} 個の頂点にそれぞれ1回掛けるだけで画面の座標になります（青: 骨1本の行列、橙: 混ぜた行列）。`];
      if (t < T_PAINT) return ['頂点を結ぶと三角形の網になります。裏向きの面と、手前の面に隠れる線を消すと、こう見えます。'];
      return ['この線の内側を、上の帯から順に実際に塗っていきます。次は、塗らない面をどう決めているかを見ます。'];
    };
  const drawAll = (g, t, nw, part) => {
      const L = lay(nw), n = Math.floor(clamp(t / T_NAMED, 0, 1) * 441), gone = part === 'B' ? 1 : 0;
      if (gone < 1) {
        const mixing = t >= T_MIX && t < T_BEND, e = exAt(t);
        const sel = NAMED[NAMED_AT.filter(v => t >= v).length], b = t < T_NAMED || t >= T_MIX ? -1 : sel[0];
        const B = pose(20), map = front(L.sk[0], L.sk[1], L.sk[2], 10.5);
        if (!flying) {
          skeleton(g, B.P, map, C.line, 1.4, i => i > 0 && i < 92 && M.parent[i] > 0);
          for (const [i] of NAMED) { const p = map(B.P, i); dot(g, p[0], p[1], 2.6, C.c); }
        }
        dress(g, 20, frontView(L.sk[0], L.sk[1], L.sk[2]), fleshIn(t));
        const cell = i => [L.gx + (i % 21) * L.T, L.gy + Math.floor(i / 21) * L.T];
        for (let i = 0; i < 441; i++) {
          const [x, y] = cell(i);
          g.fillStyle = i >= n ? C.soft : i < NB ? C.c : C.d;
          g.fillRect(x, y, L.T - 1.4, L.T - 1.4);
        }
        text(g, '骨の行列 197', L.gx, L.gy - 8, C.c, 'left', small);
        text(g, '混ぜた行列 244', L.gx + 21 * L.T, L.gy - 8, C.d, 'right', small);
        const mark = (i, color) => { const [x, y] = cell(i); g.fillStyle = color; g.fillRect(x - 1.5, y - 1.5, L.T + 1.6, L.T + 1.6); return [x + L.T / 2, y + L.T / 2]; };
        if (b >= 0) {
          const p = map(B.P, b), q = mark(b, C.b), name = NAMED.find(v => v[0] === b)[1];
          line(g, p[0], p[1], q[0], q[1], C.b, 1.2);
          dot(g, p[0], p[1], 5, C.b);
          text(g, `${name} = ${b} 番`, nw ? 84 : L.sk[0], L.sk[1] + 11.4 * L.sk[2], C.b, 'center', body);
          matrix(g, L.mx, L.my, world(B, b), `${name}の行列`, C.b);
          text(g, '= 親の行列 × 移動 × 回転（関節の角度）', L.mx, L.my + 66, C.muted, 'left', small);
        }
        if (mixing) {
          /* which two tiles went into which */
          const to = mark(NB + e.i, C.b);
          [[e.a, C.c], [e.b, C.a]].forEach(([bone, col]) => {
            const from = mark(bone, col), p = map(B.P, bone);
            arrow(g, from[0], from[1], to[0], to[1], col);
            line(g, p[0], p[1], from[0], from[1], col, 1.2);
            dot(g, p[0], p[1], 5, col);
          });
          text(g, `混ぜた行列 ${e.i} 番 = ${e.a} 番 と ${e.b} 番`, nw ? 124 : L.sk[0], L.sk[1] + 11.4 * L.sk[2], C.b, nw ? 'left' : 'center', small);
          const A_ = world(B, e.a), B_ = world(B, e.b);
          line(g, 8, L.ey - 22, L.W - 8, L.ey - 22, C.line);
          matrix(g, ...L.mm[0], A_, `${e.na}（${e.a} 番）× ${(1 - e.w).toFixed(2)}`, C.c);
          matrix(g, ...L.mm[1], B_, `${e.nb}（${e.b} 番）× ${e.w.toFixed(2)}`, C.a);
          matrix(g, ...L.mm[2], A_.map((v, i) => v * (1 - e.w) + B_[i] * e.w), `混ぜた行列（${e.i} 番）`, C.b);
          text(g, '+', ...L.op[0], C.ink, 'center', body); text(g, '=', ...L.op[1], C.ink, 'center', body);
        }
        /* why mix */
        if (t >= T_BEND) {
          g.save(); g.globalAlpha = clamp((t - T_BEND) / 0.4, 0, 1);
          line(g, 8, L.ey - 22, L.W - 8, L.ey - 22, C.line);
          text(g, '混ぜる意味: 関節のまわりを曲げてみる', 8, L.ey - 4, C.ink, 'left', body);
          /* closer, then the wireframe, then bend */
          const tb = t - T_BEND, zoom = ease((tb - 0.3) / 1.0), wire = ease((tb - 1.5) / 0.6);
          const a = (0.5 - 0.5 * Math.cos(clamp((tb - 2.3) / 2.0, 0, 1) * Math.PI)) * 1.2;
          elbow(g, L.el[0][0], L.el[0][1], L.es, false, a, zoom, wire);
          elbow(g, L.el[1][0], L.el[1][1], L.es, true, a, zoom, wire);
          const ly = L.HB - (nw ? 28 : 5);
          text(g, '行列1つだけ: 折れ目が崩れる', L.el[0][0], ly, C.muted, 'center', small);
          text(g, '2つを重みで混ぜる', L.el[1][0], ly, C.a, 'center', small);
          const leg = '左腕のつけ根（実際のメッシュ）　青: 骨1本　橙: 2本を混ぜる頂点';
          if (nw) text(g, leg, 180, L.HB - 8, C.muted, 'center', small);
          else text(g, leg, 632, L.ey - 4, C.muted, 'right', small);
          g.restore();
        }
        const M1 = t >= T_MIX ? C.ink : C.b, M2 = t >= T_MIX ? C.b : C.muted;
        formula(g, L, [[['骨の行列 M = 親の M × 移動 × 回転（関節の角度）', M1]],
                       [['頂点\u2032 = (w₁·M₁ + w₂·M₂) × 頂点', M2], [t >= T_MIX ? '　w: 重み（関節のまわりだけ 2本）' : '', C.muted]]]);
      }
      if (gone <= 0) return;
      /* the vertices, the wireframe, the picture */
      g.save(); g.globalAlpha = gone;
      g.fillStyle = C.panel; g.fillRect(0, 0, L.W, L.H);
      const [x, y, k] = L.sc;
      screenBox(g, x, y, k);
      const wire = ease((t - T_WIRE) / 0.5), step = Math.pow(clamp((t - T_PAINT) / 2.0, 0, 1), 1.8) * 64;   /* faster and faster */
      if (wire < 1) { g.globalAlpha = gone * (1 - wire); vertsFly(g, x, y, k, ease((t - T_VERT - 0.3) / 1.2)); }
      g.globalAlpha = gone;
      if (wire > 0) wireAndPaint(g, x, y, k, wire, step);
      const label = t < T_WIRE ? '頂点変換' : t < T_PAINT ? '裏面除去と隠れた線の消去' : step < 64 ? '塗る' : '完成';
      text(g, label, x + 8, y + 20, '#fff', 'left', body);
      g.restore();
      formula(g, L, [[['画面の座標 = ', C.ink], ['投影 × カメラ', C.a], [' × ', C.ink], ['(w₁·M₁ + w₂·M₂)', C.b], [' × 頂点', C.ink]],
                     [['投影 × カメラ × 混ぜた行列は先に計算 → 頂点ごとに 1 回掛けるだけ', C.muted]]]);
  };
  scenes.push({name: 'ボーン行列（曲げる・混ぜる）', g: 'c', d: T_VERT, size: nw => [lay(nw).W, lay(nw).H],
    anchor: (nw, end) => { const L = lay(nw); return end ? [0, L.ey - 30, L.W, L.HB - L.ey + 30] : [L.gx, L.gy, 21 * L.T, 21 * L.T]; },
    bones: (nw, t) => { const L = lay(nw), P = pose(20).P, map = front(L.sk[0], L.sk[1], L.sk[2], 10.5); return {at: b => map(P, b), legs: 0, col: C.line}; },
    say: SAY_A,
    draw: (g, t, nw) => drawAll(g, t, nw, 'A')});
  scenes.push({name: '頂点変換（行列を1回掛ける）', g: 'd', d: D - B0, size: nw => [lay(nw).W, lay(nw).H],
    anchor: nw => { const L = lay(nw); return [L.sc[0], L.sc[1], SW * L.sc[2], SH * L.sc[2]]; },
    say: t => SAY_A(t + B0),
    draw: (g, t, nw) => drawAll(g, t + B0, nw, 'B')});
}

/* back faces */
{
  const o = FIGS.cull, B = o.sampleBox;
  const small_ = nw => nw ? [180 + (B[0] - 210) * 0.66, 215 + (B[1] - 225) * 0.66, B[2] * 0.66, B[3] * 0.66] : [235 + (B[0] - 210) * 0.85, 232 + (B[1] - 225) * 0.85, B[2] * 0.85, B[3] * 0.85];
  scenes.push({name: '裏面除去', g: 'a', d: 11, size: wideSize(o),
    anchor: (nw, end) => end ? small_(nw) : nw ? [114, 70, 132, 290] : [110, 30, 200, 400],
    say: t => [t < 5.5 || t >= 7.2 ? '裏向きの面は塗りません（外積が負）。正面で判定したまま回してみると、捨てた裏側がごっそり欠けているのが分かります。カメラからは見えないので、これで困りません。'
                       : '赤が捨てた面です。実機は毎フレーム判定し直し、名簿から面を取り出すたびにこの外積の符号を見ます。'],
    draw(g, t, nw) {
      set(o, 0, true); set(o, 1, t >= 5.5 && t < 7.2);   /* red only while it stands still */
      /* front, turn to the back, show the dropped faces, come round to the front */
      const p = t < 1.4 ? 0 : t < 5.2 ? 0.5 * ease((t - 1.4) / 3.8) : t < 7.2 ? 0.5 : 0.5 + 0.5 * ease((t - 7.2) / 3.4);
      o.draw(g, p, figF(nw));
    }});
}

/* one triangle */
{
  const o = FIGS.scan;
  const ZIN = 1.8, ZOUT = 1.6, D = 11.6 + ZIN + ZOUT;   /* zoom in from the whole frame, and back out */
  scenes.push({name: 'ラスタライズ（1枚の三角形とテクスチャ）', g: 'a', d: D,
    size: nw => nw ? [360, 580] : [640, o.h],
    anchor: nw => o.frameBox(nw),
    say: () => ['ここからは三角形1枚の中身です（このフレームに実際にある三角形と、その UV。まわりの面は薄く）。辺の傾きと、1画素右へ進むときのテクスチャ座標の増分を先に計算し、あとは行ごと・画素ごとに足しながら、テクスチャから色を拾います。'],
    draw(g, t, nw) {
      o.real();
      const zoom = t < ZIN ? ease(t / ZIN) : 1 - ease((t - (D - ZOUT)) / ZOUT);
      o.draw(g, warp(t - ZIN, [[0, 0], [2.0, 0.08], [3.2, 0.16], [3.9, 0.24], [4.9, 0.32], [5.1, 0.34], [8.1, 0.433], [10.8, 0.96], [11.2, 0.975]]), {...figF(nw), zoom});
    }});
}

/* the Z buffer */
{
  const o = FIGS.pixel;
  const ZIN = 1.8;   /* zoom in from the whole frame to the piece drawn here */
  scenes.push({name: '隠面消去（Zバッファ）', g: 'a', d: 11.8 + ZIN, size: wideSize(o),
    anchor: (nw, end) => end ? (nw ? [8, 165, 344, 229] : [101, 48, 438, 292]) : o.frameBox(nw),
    say: t => [t < 4.2 + ZIN ? '画素ごとに奥行き（Z）を覚えておき、手前のときだけテクスチャを読んで書きます。実際のフレームの、顔に髪が重なる部分を実機と同じ順に描くと、先に描いた手前の面より奥の画素は捨てられます。'
                     : 'Zバッファの値を高さにして立ち上げると、各画素でいちばん手前のものだけが残る仕組みが見えます。真上から見れば画面です。'],
    draw(g, t, nw) {
      o.draw(g, warp(t - ZIN, [[0, 0], [2.2, 0.18], [4.0, 0.6], [7.2, 0.78], [8.2, 0.87], [10.2, 0.94], [11.4, 0.995]]), {...figF(nw), zoom: ease(t / ZIN)});
    }});
}

/* the bands */
{
  const o = FIGS.frame, D = 9.6;
  scenes.push({name: '帯ごとの描画と続き', g: 'a', d: D, size: wideSize(o),
    anchor: nw => nw ? [7, 46, 346, 461] : [40, 10, 345, 460],
    say: () => ['画面は 40 行ずつの帯 8 本に分けて描きます。線は完成形のワイヤーフレームで、そこへ塗った画素が入っていきます。帯の下へはみ出す三角形は途中の状態を保存し、次の帯で続き（黄色）から塗ります。'],
    draw(g, t, nw) {
      o.period = 8;
      set(o, 0, 'color');
      o.draw(g, warp(t, [[0, 0], [3.5, 0.16], [7.0, 0.9], [9.0, 0.999]]), figF(nw));
    }});
}
/* 12: two cores and the DMA */
{
  /* measured averages per frame (docs/PERFORMANCE.md, 240x320): animation 2.40, vertices 1.52, continuing 1.09,
     new triangles 6.23, floor 0.58, scan + rectangles + queue 1.11 ms. The send time is not measured: it is
     chosen so that the frame comes out at the measured 14.69 ms */
  const AN = 2.40, VE = 1.52, DR = (1.09 + 6.23 + 0.58) / 8, SC = 1.11 / 8 / 2, BU = 1.11 / 8 / 2;
  const plan = dma => {
    const blocks = [], sends = [];
    let c0 = 0, c1 = 0, dmaEnd = 0, frameStart = 0, per = 0;
    const sendEnd = [];
    for (let f = 0; f < 4; f++) {
      const s = Math.max(c0, c1);
      if (f === 2) per = s - frameStart;
      frameStart = s;
      blocks.push({f, lane: 0, a: s, b: s + AN, k: 'anim'}, {f, lane: 1, a: s, b: s + AN, k: 'anim'});
      blocks.push({f, lane: 0, a: s + AN, b: s + AN + VE, k: 'vert'}, {f, lane: 1, a: s + AN, b: s + AN + VE, k: 'vert'});
      c0 = c1 = s + AN + VE;
      for (let b = 0; b < NBAND; b++) {
        const gi = f * NBAND + b, need = gi >= 3 ? sendEnd[gi - 3] : 0;   /* at most 3 sends in flight, 4 buffers */
        const w0 = Math.max(c0, need), w1 = Math.max(c1, need);
        if (w0 > c0) blocks.push({f, lane: 0, a: c0, b: w0, k: 'wait'});
        if (w1 > c1) blocks.push({f, lane: 1, a: c1, b: w1, k: 'wait'});
        blocks.push({f, lane: 0, a: w0, b: w0 + DR, k: 'band', band: b}, {f, lane: 1, a: w1, b: w1 + DR, k: 'band', band: b});
        const sc = Math.max(w0, w1) + DR;
        blocks.push({f, lane: 0, a: sc, b: sc + SC, k: 'scan'}, {f, lane: 1, a: sc, b: sc + SC, k: 'scan'});
        blocks.push({f, lane: 0, a: sc + SC, b: sc + SC + BU, k: 'rect'});
        c0 = sc + SC + BU; c1 = sc + SC;          /* core 1 goes on to the next band at once */
        const ds = Math.max(c0, dmaEnd);
        dmaEnd = ds + dma;
        sendEnd[gi] = dmaEnd;
        sends.push({f, a: ds, b: dmaEnd, band: b, buf: gi % 4, done: sc + SC + BU});
      }
    }
    return {blocks, sends, per};
  };
  let lo = 0.5, hi = 4, P_;
  for (let i = 0; i < 40; i++) { const m = (lo + hi) / 2; if (plan(m).per < 14.69) lo = m; else hi = m; }
  const DMA = (lo + hi) / 2;
  P_ = plan(DMA);
  const f1 = P_.blocks.find(b => b.f === 1 && b.k === 'anim').a, f2s = P_.blocks.find(b => b.f === 2 && b.k === 'anim').a;
  const per = f2s - f1;
  const col = {anim: C.c, vert: C.d, band: C.a, scan: C.b, rect: C.b};
  /* two frames are followed (1 and 2 of the plan). start[f]: its animation, vertices, bands */
  const startOf = f => P_.blocks.find(b => b.f === f && b.k === 'anim').a;
  const part = [1, 2].map(f => ({f, A: startOf(f), V: startOf(f) + AN, B: startOf(f) + AN + VE,
    sends: P_.sends.filter(s => s.f === f), bands: P_.blocks.filter(b => b.f === f && b.k === 'band' && b.lane === 0)}));
  const [one, two] = part;
  /* the scene stops where the CPU would start a third frame, which has no pictures here */
  const T0 = f1 - 1.2, T1 = startOf(3);
  const SPAN = Math.max(...one.sends.map(s => s.b)) + 0.3 - T0;      /* ms of the timeline on screen at a time */
  /* the pictures: the frame already on the LCD and the two being made, a few motion frames apart so that the
     change shows. FIGS.frameData is the pose of clip frame 20 */
  const CLIP = [16, 20, 24];
  let pics = null;
  const pictures = () => pics || (pics = CLIP.map(c => {
    const data = c === 20 ? FIGS.frameData : FIGS.frameFor(skin(pose(c)));
    return {data, cv: c === 20 ? finalCv : data.final()};
  }));
  /* seconds of the scene -> ms of the timeline: slow over the first frame, quicker over the next */
  const KNOT = [[0, T0], [1.0, T0], [1.6, one.A], [4.8, one.V], [8.0, one.B], [12.2, two.A], [14.2, two.V], [16.0, two.B], [19.6, T1]];
  const nowAt = t => warp(t, KNOT);
  const lay = nw => nw ? {W: 360, H: 520, k: 0.72, work: [3, 232], lcd: [184, 232], info: [6, 486]}
                       : {W: 640, H: 520, k: 0.95, work: [64, 214], lcd: [348, 214], info: [270, 166]};
  scenes.push({name: '2コアと DMA の並列（総まとめ）', g: 'b', d: 20.6, size: nw => [lay(nw).W, lay(nw).H],
    anchor: nw => { const L = lay(nw); return [L.lcd[0], L.lcd[1], SW * L.k, SH * L.k]; },
    say: t => {
      const now = nowAt(t);
      return [now < one.A ? '最後に、フレームの作られ方をもう一度通します。上が2つのコアと DMA の時間割、左下が CPU の作っているもの、右下が液晶（いまは前のフレーム）です。'
        : now < one.V ? 'まずキー補間・IK・物理で骨を動かし、骨ごとの行列を作ります。両方のコアで分担します。（違いが見えるように、姿勢は実際の1フレームより大きく動かしています）'
        : now < one.B ? '頂点に行列を掛けて画面の座標にします。裏向きの面と隠れる所を除くと、塗るべき形が決まります。'
        : now < two.A ? `帯ごとに塗り、できた帯から SPI の DMA で液晶へ送ります。CPU は待たずに次の帯へ。送信中のバッファには書きません（灰色が待ち）。時間は実機の平均で、送信時間（1帯 ${DMA.toFixed(2)} ms）は逆算した目安です。`
        : now < two.B ? '塗り終えると、CPU はすぐ次のフレームの骨と頂点に取りかかります。その間も DMA は前のフレームの残りの帯を液晶へ送り続けます。ここが並列化の効きどころです。'
        : '次のフレームも同じように帯ごとに塗って送ります。液晶は上から順に、新しい絵へ入れ替わっていきます。'];
    },
    draw(g, t, nw) {
      const L = lay(nw), now = nowAt(t), X0 = 58, X1 = L.W - 8;
      const from = clamp(now - SPAN * 0.78, T0, Math.max(T0, T1 - SPAN));       /* the timeline scrolls */
      const tx = v => X0 + (v - from) / SPAN * (X1 - X0);
      const lanes = [['コア0', 18], ['コア1', 46], ['SPI DMA', 80]];
      lanes.forEach(([n, y]) => { text(g, n, 6, y + 14, C.ink, 'left', small); line(g, X0, y + 20, X1, y + 20, C.line); });
      g.save(); g.beginPath(); g.rect(X0, 0, X1 - X0, 124); g.clip();
      const shade = f => f === 1 || f === 2;
      for (const b of P_.blocks) {
        if (b.b < from || b.a > from + SPAN || b.f > 2) continue;
        const y = lanes[b.lane][1], x = tx(b.a), w = Math.max(0.8, tx(b.b) - x), fut = b.a > now;
        g.globalAlpha = fut ? 0.25 : 1;
        if (b.k === 'wait') { g.fillStyle = C.line; g.fillRect(x, y + 4, w, 16); }
        else { g.fillStyle = shade(b.f) ? col[b.k] : C.muted; g.fillRect(x, y + 2, w - 0.6, 18); }
        if (b.k === 'band' && w > 10) text(g, String(b.band + 1), x + w / 2, y + 15, '#fff', 'center', small);
        if (b.k === 'anim' && w > 30) text(g, 'アニメ', x + w / 2, y + 15, '#fff', 'center', small);
        if (b.k === 'vert' && w > 18) text(g, '頂点', x + w / 2, y + 15, '#fff', 'center', '10px IBM Plex Sans JP, Hiragino Sans, system-ui, sans-serif');
      }
      for (const s of P_.sends) {
        if (s.b < from || s.a > from + SPAN) continue;
        const x = tx(s.a), w = tx(s.b) - x;
        g.globalAlpha = s.a > now ? 0.25 : 1;
        g.fillStyle = s.f === 1 ? C.b : s.f === 2 ? C.d : C.muted; g.fillRect(x, 82, w - 1, 18);
        if (w > 10) text(g, String(s.band + 1), x + w / 2, 95, '#fff', 'center', small);
      }
      g.globalAlpha = 1;
      for (const [p, name] of [[one, 'このフレーム'], [two, '次のフレーム']]) {
        const x = tx(p.A);
        line(g, x, 4, x, 104, C.muted, 1, [3, 3]);
        text(g, name, x + 4, 13, C.muted, 'left', small);
      }
      for (let ms = 0; ms <= 40; ms += 2) { const x = tx(f1 + ms); if (x >= X0 + 4 && x <= X1 - 6) text(g, ms + '', x, 118, C.muted, 'center', mono10); }
      g.restore();
      line(g, tx(now), 16, tx(now), 110, C.ink, 1.5);
      text(g, 'ms（1枚目のフレームの開始から）', X1, 132, C.muted, 'right', small);
      /* the 4 buffers */
      text(g, '帯バッファ', 6, 144, C.ink, 'left', small);
      for (let i = 0; i < 4; i++) {
        let st = '空き', band = -1, c_ = C.soft;
        for (const b of P_.blocks) if (b.k === 'band' && b.lane === 0 && ((b.f * NBAND + b.band) % 4) === i && b.a <= now && now < b.b + SC + BU) { st = '描画中'; band = b.band; c_ = C.aSoft; }
        for (const s of P_.sends) if (((s.f * NBAND + s.band) % 4) === i && s.done <= now && now < s.b) { st = now < s.a ? '送信待ち' : '送信中'; band = s.band; c_ = now < s.a ? C.soft : C.bSoft; }
        const x = 6 + i * 62;
        g.fillStyle = c_; g.fillRect(x, 150, 56, 38); g.strokeStyle = C.line; g.strokeRect(x, 150, 56, 38);
        text(g, st, x + 28, 166, C.ink, 'center', small);
        if (band >= 0) text(g, '帯' + (band + 1), x + 28, 181, C.muted, 'center', small);
      }
      text(g, '両方のコアで分担', ...L.info, C.muted, 'left', small);
      text(g, `1フレーム ${per.toFixed(2)} ms`, L.info[0] + (nw ? 130 : 0), L.info[1] + (nw ? 0 : 18), C.ink, 'left', small);
      /* what the CPU is making */
      const P3 = pictures(), k = L.k, [wx, wy] = L.work;
      screenBox(g, wx, wy, k);
      const p = now >= two.A ? two : now >= one.A ? one : null;
      let label = '前のフレーム（塗り終わり）';
      if (!p) g.drawImage(P3[0].cv, wx, wy, SW * k, SH * k);
      else {
        const {data} = P3[p.f], head = p === two ? '次 ' : '';
        if (now < p.V) {
          const u = (now - p.A) / (p.V - p.A), at = camXY(CLIP[p.f - 1] + (CLIP[p.f] - CLIP[p.f - 1]) * ease(u / 0.7)), grid = ease((u - 0.65) / 0.2);
          label = head + (u < 0.7 ? '① 骨を動かす（キー・IK・物理）' : '② 骨ごとの行列を作る');
          onScreen(g, wx, wy, k, () => {
            for (let b = 0; b < NB; b++) if (body_(b)) { const a = at(M.parent[b]), q = at(b); line(g, wx + a[0] * k, wy + a[1] * k, wx + q[0] * k, wy + q[1] * k, '#ffd24a', 1.4); }
          });
          for (let i = 0; i < Math.floor(grid * 441); i++) {
            g.fillStyle = i < NB ? ONE : TWO;
            g.fillRect(wx + 5 + (i % 21) * 3.4, wy + 5 + Math.floor(i / 21) * 3.4, 2.6, 2.6);
          }
        } else if (now < p.B) {
          const u = (now - p.V) / (p.B - p.V), wire = ease((u - 0.65) / 0.3);
          label = head + (u < 0.65 ? '③ 頂点に行列を掛ける' : '④ 裏面除去・隠れた線を消す');
          if (wire < 1) { g.globalAlpha = 1 - wire; vertsFly(g, wx, wy, k, ease(u / 0.55), data); g.globalAlpha = 1; }
          if (wire > 0) wireAndPaint(g, wx, wy, k, wire, 0, data);
        } else {
          let step = 0, band = 0;
          p.bands.forEach(b => { if (now >= b.a) { band = b.band; step = b.band * 8 + clamp((now - b.a) / (b.b - b.a), 0, 1) * 8; } });
          wireAndPaint(g, wx, wy, k, 1, step, data);
          label = head + (step < 64 ? `⑤ 帯 ${band + 1} を塗る` : '⑤ 塗り終わり');
          if (step < 64) { g.strokeStyle = C.a; g.lineWidth = 2; g.strokeRect(wx, wy + band * BN * k, SW * k, BN * k); g.lineWidth = 1; }
        }
      }
      text(g, label, wx, wy - 7, C.a, 'left', small);
      /* the LCD: the previous picture stays until new rows arrive; the line is the row being written */
      const [lx, ly] = L.lcd;
      screenBox(g, lx, ly, k);
      g.drawImage(P3[0].cv, lx, ly, SW * k, SH * k);
      let row = '', line_ = -1;
      for (const s of P_.sends) {
        if ((s.f !== 1 && s.f !== 2) || s.a > now) continue;
        const rows = Math.min(BN, Math.floor((now - s.a) / (s.b - s.a) * BN)), top = s.band * BN;
        if (rows <= 0) continue;
        g.fillStyle = '#10141a'; g.fillRect(lx, ly + top * k, SW * k, rows * k);
        g.drawImage(P3[s.f].cv, 0, top, SW, rows, lx, ly + top * k, SW * k, rows * k);
      }
      for (const s of P_.sends) if (s.a <= now && now < s.b) {
        line_ = s.band * BN + Math.floor((now - s.a) / (s.b - s.a) * BN);
        row = `${line_} 行目`;
      }
      const whole = part.filter(q => q.sends.every(s => s.b <= now)).length, sending = line_ >= 0;
      if (sending) {
        const y = ly + line_ * k;
        line(g, lx - 6, y, lx + SW * k + 2, y, '#ffd24a', 2);
        poly(g, [[lx - 1, y], [lx - 8, y - 4], [lx - 8, y + 4]], '#ffd24a');
        text(g, row, lx + SW * k, ly - 7, C.ink, 'right', mono10);
      }
      const done = whole === 2 ? '液晶: 次のフレームも完成' : whole === 1 && now < two.sends[0].a ? '液晶: 完成' : '液晶';
      text(g, done, lx, ly - 7, done === '液晶' ? C.muted : C.b, 'left', small);
    }});
}


/* ---- the motion's camera seen from outside, then the dance through it */
{
  const camAt = c => {
    const i = Math.floor(c), j = Math.min(CF - 1, i + 1);
    let k = c - i, far = 0;
    for (let m = 0; m < 16; m++) far = Math.max(far, Math.abs(CAMS[i * 32 + m] - CAMS[j * 32 + m]));
    if (far > 4) k = k < 0.5 ? 0 : 1;   /* a cut: no blending between the two shots */
    return Array.from({length: 32}, (_, m) => CAMS[i * 32 + m] * (1 - k) + CAMS[j * 32 + m] * k);
  };
  let lastC = -1, posed = null;
  const verts = c => { if (Math.abs(c - lastC) > 0.05 || !posed) { lastC = c; posed = skin(pose(c)); } return posed; };
  const faces = pts => {
    const list = [];
    for (let i = 0; i < NF; i++) {
      if (M.fcol[i] === KEY) continue;
      const a = pts[M.faces[3 * i]], b = pts[M.faces[3 * i + 1]], d = pts[M.faces[3 * i + 2]];
      if (Math.min(a[3], b[3], d[3]) < 0.1 || (b[0] - a[0]) * (d[1] - a[1]) - (b[1] - a[1]) * (d[0] - a[0]) < 0) continue;
      list.push(i);
    }
    return list;
  };
  /* the picture of the motion's camera at clip frame c in the rectangle (x, y, 240 k, 320 k) */
  const shot = (g, c, x, y, k) => {
    const V = verts(c), cam = camAt(c), view = cam.slice(0, 16), proj = cam.slice(16), pts = [];
    for (let v = 0; v < NV; v++) {
      const q = mul(proj, ...mul(view, V[3 * v], V[3 * v + 1], V[3 * v + 2], 1));
      pts.push([x + (q[0] / q[3] * SW + SW / 2) * k, y + (q[1] / q[3] * SH + SH / 2) * k, q[2] / q[3], q[3]]);
    }
    screenBox(g, x, y, k);
    g.save(); g.beginPath(); g.rect(x, y, SW * k, SH * k); g.clip();
    A.paint(g, M.faces, faces(pts), pts, i => rgb(M.fcol[i]));
    g.restore();
  };
  /* camera position and view-space -> world */
  const rig = c => {
    const m = camAt(c), t = [m[12], m[13], m[14]];
    const toWorld = v => [0, 1, 2].map(k => m[k * 4] * (v[0] - t[0]) + m[k * 4 + 1] * (v[1] - t[1]) + m[k * 4 + 2] * (v[2] - t[2]));
    return {eye: toWorld([0, 0, 0]), toWorld, tx: 1 / (2 * m[16]), ty: 1 / (2 * m[21])};
  };
  danceShot = shot;
  const RATE = 7.5, LEN = 8, END = RATE * LEN;       /* half speed: clip frames 0..60, then on from there */
  /* the observer: orthographic, from the side and above, sized to hold the camera's whole path */
  const yaw = 1.15, pitch = 0.42;
  const obs0 = p => {
    const X = p[0] * Math.cos(yaw) - p[2] * Math.sin(yaw), Z = p[0] * Math.sin(yaw) + p[2] * Math.cos(yaw);
    return [X, -(p[1] * Math.cos(pitch) - Z * Math.sin(pitch)), -(p[1] * Math.sin(pitch) + Z * Math.cos(pitch))];
  };
  let box = null;
  const fit = () => {
    if (box) return box;
    const pts = [[0, 0, 0], [0, 21, 0], [-12, 0, 0], [12, 0, 0]].map(obs0);
    for (let c = 0; c <= END; c += 2) pts.push(obs0(rig(c).eye));
    const xs = pts.map(p => p[0]), ys = pts.map(p => p[1]);
    const x0 = Math.min(...xs), x1 = Math.max(...xs), y0 = Math.min(...ys), y1 = Math.max(...ys);
    const s = Math.min(236 / (x1 - x0), 262 / (y1 - y0));   /* the right side belongs to the small window */
    return box = {s, x: 132 - (x0 + x1) / 2 * s, y: 160 - (y0 + y1) / 2 * s};
  };
  const obs = p => { const B = fit(), q = obs0(p); return [B.x + q[0] * B.s, B.y + q[1] * B.s, q[2]]; };
  const seg = (g, a, b, col, w, dash) => { const p = obs(a), q = obs(b); line(g, p[0], p[1], q[0], q[1], col, w, dash); };
  const PIP = [262, 6, 92 / SW];

  scenes.push({name: 'カメラも動く', g: 'd', d: LEN, anchor: () => SCREEN,
    say: () => ['モーションはカメラの位置・向き・画角も持っています。毎フレーム行列を作り直すので、同じ踊りでも見え方が変わります。青い四角すいがカメラの視野、右上がそこに映る画面です。（半分の速さ）'],
    draw(g, t) {
      const c = clamp(t * RATE, 0, END), grow = ease((t - (LEN - 1.8)) / 1.5);
      if (grow < 1) {
        g.save(); g.globalAlpha = 1 - grow;
        for (let i = -20; i <= 20; i += 5) { seg(g, [i, 0, -20], [i, 0, 20], C.line, 1); seg(g, [-20, 0, i], [20, 0, i], C.line, 1); }
        const V = verts(c), pts = [];
        for (let v = 0; v < NV; v++) pts.push(obs([V[3 * v], V[3 * v + 1], V[3 * v + 2]]));
        const all = [];
        for (let i = 0; i < NF; i++) if (M.fcol[i] !== KEY) all.push(i);
        A.paint(g, M.faces, all, pts, i => rgb(M.fcol[i]));
        /* the path so far */
        for (let q = 1.5; q <= c; q += 1.5) {
          const a = rig(q - 1.5).eye, b = rig(q).eye;
          if (Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]) < 8) seg(g, a, b, C.b, 2);
        }
        /* the frustum, cut off about where the model is */
        const R = rig(c), D = Math.max(12, Math.hypot(R.eye[0], R.eye[1] - 10, R.eye[2]));
        const rect = d => [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([a, b]) => R.toWorld([a * R.tx * d, b * R.ty * d, -d]));
        const near = rect(6), far = rect(D);
        const q = far.map(obs);
        g.globalAlpha = 0.1 * (1 - grow); poly(g, q, C.c); g.globalAlpha = 1 - grow;
        for (let i = 0; i < 4; i++) {
          seg(g, R.eye, far[i], C.c, 1.3);
          seg(g, far[i], far[(i + 1) % 4], C.c, 1.3);
          seg(g, near[i], near[(i + 1) % 4], C.c, 2);
        }
        const e = obs(R.eye);
        dot(g, e[0], e[1], 5, C.b); text(g, 'カメラ', e[0], e[1] - 10, C.b, 'center', small);
        g.restore();
      }
      /* what it sees: a small window that grows into the screen of the next scene */
      const x = PIP[0] + (SCREEN[0] - PIP[0]) * grow, y = PIP[1] + (SCREEN[1] - PIP[1]) * grow, k = PIP[2] + (0.88 - PIP[2]) * grow;
      shot(g, c, x, y, k);
      if (grow < 1) { g.strokeStyle = C.c; g.lineWidth = 1.5; g.strokeRect(x, y, SW * k, SH * k); g.lineWidth = 1; }
    }});

  scenes.push({name: '通しで動かす', g: 'b', d: 7.5, anchor: () => SCREEN,
    say: () => ['キー補間 → 骨格・IK → 物理 → スキン行列（カメラ込み）→ 頂点変換 → 帯ごとに（裏面除去 → 走査線と Zバッファ）→ DMA で液晶へ。これを毎秒約 68 回くり返します。（面ごとに1色の略図、半分の速さ）'],
    draw(g, t) { shot(g, clamp(END + t * RATE, 0, CF - 4), SCREEN[0], SCREEN[1], 0.88); }});
}
/* these end by framing what the next scene takes up; the frame travels there across the join */
for (const s of scenes) if (['頂点変換（行列を1回掛ける）', '裏面除去', 'ラスタライズ（1枚の三角形とテクスチャ）', '隠面消去（Zバッファ）', '帯ごとの描画と続き', '2コアと DMA の並列（総まとめ）'].includes(s.name)) s.hand = true;

/* ---------------------------------------------------------------- the figure */
/* the motion's camera is told right after the skeleton is done: before the camera and perspective transform */
{   /* the order of the story */
  const ORDER = ['できあがる1フレーム', 'キーフレームの補間（多チャンネル）', '骨格（親から順に）', 'IK（両脚を目標へ曲げる）', '物理（髪・スカート）',
    'ボーン行列（曲げる・混ぜる）', 'カメラも動く', 'カメラ変換（視点と透視）', '頂点変換（行列を1回掛ける）'];
  const rank = s => { const i = ORDER.indexOf(s.name); return i < 0 ? ORDER.length : i; };
  const sorted = scenes.map((s, i) => [s, i]).sort((a, b) => rank(a[0]) - rank(b[0]) || a[1] - b[1]).map(v => v[0]);
  scenes.length = 0; scenes.push(...sorted);
}
const TOTAL = scenes.reduce((s, c) => s + c.d, 0);
let acc = 0;
for (const s of scenes) { s.t0 = acc; acc += s.d; s.size ||= std; s.anchor ||= () => [0, 0, 360, 300]; }
const groups = [['c', '骨格'], ['d', '頂点'], ['a', '三角形'], ['b', '出力']];
const wrap = (g, s, x, y, w, lh, color, font) => {
  g.save(); g.fillStyle = color; g.font = font;
  let cur = '';
  for (const tok of s.match(/[\w.,:=+\-−×°%/~〜()]*[\w.°%)]|\s+|./gu)) {
    if (cur && g.measureText(cur + tok).width > w && !/^[、。）」・°,)]/.test(tok)) {
      g.fillText(cur, x, y); y += lh; cur = tok.trim() ? tok : '';
    } else cur += tok;
  }
  if (cur) { g.fillText(cur, x, y); y += lh; }
  g.restore();
  return y;
};

/* wide: 640 x 700, narrow: 360 x 796. stage = where the scene's layer goes */
const geom = nw => nw ? {stage: [0, 32, 360, 600], tx: 10, tw: 340, sy0: 752, sx0: 10, sx1: 350}
                      : {stage: [0, 34, 640, 520], tx: 12, tw: 616, sy0: 648, sx0: 10, sx1: 630};
const sceneAt = T => { let i = scenes.length - 1; while (i > 0 && scenes[i].t0 > T) i--; return i; };
const layers = [document.createElement('canvas'), document.createElement('canvas')];
/* a scene's layer fitted into the stage: [x, y, scale] */
const place = (s, nw) => {
  const [sx, sy, sw, sh] = geom(nw).stage, [w, h] = s.size(nw), k = Math.min(sw / w, sh / h, nw ? 1.2 : 2);
  return [sx + (sw - w * k) / 2, sy + (sh - h * k) / 2, k];
};
const render = (cv, s, t, nw) => {
  const [w, h] = s.size(nw), res = place(s, nw)[2] * Math.min(2, devicePixelRatio || 1);
  cv.width = Math.round(w * res); cv.height = Math.round(h * res);
  const g = cv.getContext('2d');
  g.setTransform(res, 0, 0, res, 0, 0);
  g.font = body; g.lineWidth = 1; g.textAlign = 'left'; g.textBaseline = 'alphabetic';
  s.draw(g, t, nw, res);
};
/* a scene's anchor as a rectangle in figure coordinates */
const boxAt = (s, nw, end) => { const [x, y, k] = place(s, nw), [ax, ay, aw, ah] = s.anchor(nw, end); return [x + ax * k, y + ay * k, aw * k, ah * k]; };
const frameBox = (g, [x, y, w, h], alpha) => {
  if (alpha <= 0) return;
  g.save(); g.globalAlpha = alpha; g.strokeStyle = C.b; g.lineWidth = 2.5; g.setLineDash([8, 5]); g.strokeRect(x, y, w, h); g.restore();
};
/* the skeleton on its way from scene P at its end to scene S at time t */
const flight = (g, P, S, t, nw, k) => {
  const a = P.bones(nw, P.d), b = S.bones(nw, t), [ax, ay, ak] = place(P, nw), [bx, by, bk] = place(S, nw);
  const at = i => {
    const p = a.at(i), q = b.at(i);
    return [(ax + p[0] * ak) * (1 - k) + (bx + q[0] * bk) * k, (ay + p[1] * ak) * (1 - k) + (by + q[1] * bk) * k];
  };
  const legs = a.legs * (1 - k) + b.legs * k, w = ak * (1 - k) + bk * k;
  const col = `color-mix(in srgb, ${b.col || C.c} ${k * 100 | 0}%, ${a.col || C.c})`;
  g.save(); g.globalAlpha = 1;
  for (let i = 0; i < NB; i++) if (body_(i)) { const p = at(M.parent[i]), q = at(i); line(g, p[0], p[1], q[0], q[1], col, 1.6 * w); }
  g.restore();
  if (legs > 0) legsOn(g, at, legs, false);
};
/* the anchor of a scene in figure coordinates: centre and size */
const anchorAt = (s, nw, end) => {
  const [x, y, k] = place(s, nw), [ax, ay, aw, ah] = s.anchor(nw, end);
  return {x: x + (ax + aw / 2) * k, y: y + (ay + ah / 2) * k, r: Math.sqrt(aw * ah) * k};
};
const JOIN = JOIN_S;
let held = '';      /* which previous scene the second layer holds */
let lastP = 0, looped = false;

/* the stage: scene i at t seconds into it, joined to scene prev (-1: none) */
const stage = (g, i, t, nw, prev) => {
    const L = geom(nw), S = scenes[i];
    const [sx, sy, sw, sh] = L.stage;
    g.save(); g.beginPath(); g.rect(sx, sy, sw, sh); g.clip();
    const k = prev >= 0 && !S.cut ? ease(t / JOIN) : 1;
    const put = (cv, s, from, alpha) => {
      const [x, y, sc] = place(s, nw), [w, h] = s.size(nw);
      if (!from) { g.globalAlpha = alpha; g.drawImage(cv, x, y, w * sc, h * sc); return; }
      const [own, at] = from;   /* its own anchor, and where that anchor is shown now */
      const z = at.r / own.r;
      g.globalAlpha = alpha;
      g.drawImage(cv, at.x + (x - own.x) * z, at.y + (y - own.y) * z, w * sc * z, h * sc * z);
    };
    const P = prev >= 0 ? scenes[prev] : null, fly = k < 1 && !!(P.bones && S.bones);
    flying = fly; render(layers[0], S, t, nw); flying = false;
    if (k >= 1) put(layers[0], S, null, 1);
    else {
      const key = `${prev}/${nw}/${C.ink}/${fly}`;
      if (held !== key) { flying = fly; render(layers[1], P, P.d, nw); flying = false; held = key; }
      const a = anchorAt(P, nw, true), b = anchorAt(S, nw, false);
      const mid = {x: a.x + (b.x - a.x) * k, y: a.y + (b.y - a.y) * k, r: a.r * Math.pow(b.r / a.r, k)};
      const out = 1 - ease((k - 0.35) / 0.5), inn = ease((k - 0.15) / 0.5);
      if (fly) {                      /* the skeleton moves; the rest only fades */
        put(layers[1], P, null, out); put(layers[0], S, null, inn);
        flight(g, P, S, t, nw, k);
      } else {
        put(layers[1], P, [a, mid], out); put(layers[0], S, [b, mid], inn);
        if (P.hand) {
          const u = boxAt(P, nw, true), v = boxAt(S, nw, false);
          frameBox(g, u.map((q, j) => q + (v[j] - q) * k), 1 - ease((k - 0.7) / 0.3));
        }
      }
    }
    if (S.hand && t > S.d - 0.8) { g.globalAlpha = 1; frameBox(g, boxAt(S, nw, true), ease((t - (S.d - 0.8)) / 0.3)); }
    g.restore(); g.globalAlpha = 1;
};
/* tools/anim_video draws the same scenes frame by frame with its own captions */
if (window.OVMOVIE) window.OVMOVIE.api = {scenes, stage, wrap, set stepped(v) { stepped = v; }, get danceShot() { return danceShot; }};

const root = document.getElementById('overview');
const f = fig('overview', {h: 700, period: TOTAL, narrow: {h: 796},
  point(x, y, down, F) {
    const L = geom(F.narrow);
    if (!down || y < L.sy0 - 14 || y > L.sy0 + 34 || x < L.sx0 || x > L.sx1) return;
    const T = (x - L.sx0) / (L.sx1 - L.sx0) * TOTAL, i = sceneAt(T);
    F.p = (scenes[i].t0 + 0.01) / TOTAL;
    const r = root.querySelector('input[type=range]'); if (r) r.value = F.p * 1000;
  },
  grabs: (x, y, F) => y > geom(F.narrow).sy0 - 14,
  draw(g, p, F) {
    const nw = F.narrow, L = geom(nw), T = p * TOTAL, i = sceneAt(T), S = scenes[i], t = T - S.t0;
    const mmss = v => `${Math.floor(v / 60)}:${String(Math.floor(v % 60)).padStart(2, '0')}`;
    const right = nw ? 350 : 628;
    text(g, `${i + 1}. ${S.name}`, nw ? 8 : 12, 22, C[S.g], 'left', 'bold ' + (nw ? 13 : 15) + 'px IBM Plex Sans JP, Hiragino Sans, system-ui, sans-serif');
    text(g, `${mmss(T)} / ${mmss(TOTAL)}`, right, 22, C.muted, 'right', mono10);
    /* the stage. At a join the last picture of the previous scene and the new one move together: the place
       one ends on travels to the place the other starts on, while one fades into the other */
    if (lastP > 0.97 && p < 0.03) looped = true; else if (i > 0) looped = false;
    lastP = p;
    stage(g, i, t, nw, i > 0 ? i - 1 : looped ? scenes.length - 1 : -1);
    let y = L.stage[1] + L.stage[3] + (nw ? 18 : 20);
    for (const s of S.say(t)) y = wrap(g, s, L.tx, y, L.tw, nw ? 17 : 20, C.ink, (nw ? 12 : 13.5) + 'px IBM Plex Sans JP, Hiragino Sans, system-ui, sans-serif');
    /* the chapters */
    const W_ = L.sx1 - L.sx0, X_ = v => L.sx0 + v / TOTAL * W_;
    scenes.forEach((s, j) => {
      g.fillStyle = j === i ? C[s.g] : C[s.g + 'Soft']; g.fillRect(X_(s.t0) + 1, L.sy0, s.d / TOTAL * W_ - 2, 12);
      if (s.d / TOTAL * W_ > 13) text(g, String(j + 1), X_(s.t0 + s.d / 2), L.sy0 + 10, j === i ? '#fff' : C.muted, 'center', '9px sans-serif');
    });
    line(g, X_(T), L.sy0 - 4, X_(T), L.sy0 + 16, C.ink, 2);
    for (const [key, name] of groups) {
      const ss = scenes.filter((s, j) => s.g === key && j > 0);   /* the opening scene is not a stage */
      const a = X_(ss[0].t0), b = X_(ss[ss.length - 1].t0 + ss[ss.length - 1].d);
      text(g, name, (a + b) / 2, L.sy0 + 30, C[key], 'center', small);
    }
  }});
void f;
})();
