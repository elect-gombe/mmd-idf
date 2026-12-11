/* The scenes of overview.js told one sentence at a time: the frame (shared with tools/anim_video) and the
   player of narrated.html, which plays the voice files in voice/. */
(() => {
const {C} = A, {scenes, stage, wrap} = OVMOVIE.api, N = window.NARRATION;
const F = 'IBM Plex Sans JP, Hiragino Sans, system-ui, sans-serif';
const CREDITS = N.credits || ['音声: VOICEVOX:ずんだもん', 'モデル: 初音ミク（ピッチングP／七葉）', 'モーション: hino　カメラ: doramata'];

/* the scene's time, `el` seconds into a sentence that gets `dur` seconds: the stretch plays at the narration's
   pace and then holds, or runs faster when the sentence is shorter */
const sceneTime = (c, el, dur) => {
  const rate = Math.max(N.pace, (c.to - c.from) / dur);
  return Math.min(c.from + el * rate, c.to, scenes[c.scene - 1].d - 0.001);
};

/* wide: 960 x 540, the scene on the left and the words on the right. narrow: 360 x 800, words underneath.
   done: how much of the whole has passed, 0..1 */
const draw = (g, c, t, done, nw) => {
  const i = c.scene - 1, S = scenes[i], W = nw ? 360 : 960, H = nw ? 800 : 540;
  OVMOVIE.api.stepped = !!c.stepped;
  g.globalAlpha = 1; g.fillStyle = C.panel; g.fillRect(0, 0, W, H);
  g.save(); g.translate(0, nw ? -2 : -24); g.font = '13px ' + F; g.textAlign = 'left'; g.textBaseline = 'alphabetic';
  stage(g, i, t, nw, i - 1);
  g.restore();
  g.textAlign = 'left'; g.textBaseline = 'alphabetic';
  const x = nw ? 12 : 664, w = nw ? 336 : 280;
  g.fillStyle = C.line;
  if (nw) g.fillRect(10, 604, 340, 1); else g.fillRect(646, 20, 1, 490);
  const y = wrap(g, S.name, x, nw ? 628 : 52, w, nw ? 20 : 26, C[S.g], `bold ${nw ? 14 : 19}px ${F}`);
  let ty = wrap(g, c.text, x, y + (nw ? 8 : 30), w, nw ? 24 : 33, C.ink, `${nw ? 15 : 19}px ${F}`);
  /* what the short names stand for */
  for (const [short, full, ja] of c.terms || []) {
    ty = wrap(g, short, x, ty + (nw ? 4 : 18), w, nw ? 20 : 30, C[S.g], `bold ${nw ? 15 : 24}px ${F}`);
    ty = wrap(g, full, x, ty - (nw ? 2 : 4), w, nw ? 17 : 22, C.ink, `${nw ? 12 : 16}px ${F}`);
    ty = wrap(g, ja, x, ty - 2, w, nw ? 16 : 20, C.muted, `${nw ? 11 : 13}px ${F}`);
  }
  g.font = '10px ' + F; g.fillStyle = C.muted;
  CREDITS.forEach((s, j) => g.fillText(s, x, (nw ? 744 : 466) + j * 15));
  g.fillStyle = C.soft; g.fillRect(0, H - 8, W, 8);
  g.fillStyle = C[S.g]; g.fillRect(0, H - 8, W * done, 8);
};
window.NARRATE = {draw, sceneTime};

/* ---------------------------------------------------------------- the player */
const root = document.getElementById('player');
if (!root) return;
const cv = root.querySelector('canvas'), g = cv.getContext('2d');
const $ = id => document.getElementById(id);
const cues = N.cues, durs = window.VOICE.durs;
const starts = durs.reduce((a, d) => a.concat(a[a.length - 1] + d), [0]);
/* one player for all the files: some browsers only let an element that a click has started play again */
const audio = new Audio();
audio.preload = 'auto';
let at = -1, playing = false, last = 0, el = 0, dirty = true, sounding = false, wait = 0;

const load = i => {
  at = i; el = 0; dirty = true; sounding = false;
  audio.src = `${N.voice || 'voice'}/${i}.m4a`;
  if (playing) start();
};
/* without sound (switched off, refused or missing) the picture keeps its own time */
const start = () => {
  sounding = false; wait = 0;
  audio.muted = !$('sound').checked;
  audio.play().then(() => { sounding = true; }, () => { wait = 1; });   /* refused: no need to wait */
};
const label = () => { $('play').textContent = playing ? '一時停止' : '▶ 再生'; };
const setPlaying = v => {
  playing = v; label();
  if (!v) return audio.pause();
  if (at === cues.length - 1 && el >= durs[at]) load(0); else start();
};
$('play').onclick = () => setPlaying(!playing);
$('prev').onclick = () => load(el > 1.5 ? at : Math.max(0, at - 1));
$('next').onclick = () => load(Math.min(cues.length - 1, at + 1));
$('sound').onchange = () => { audio.muted = !$('sound').checked; };
cv.onclick = () => setPlaying(!playing);

const frame = now => {
  const dt = Math.min(0.1, (now - last) / 1000 || 0);
  last = now;
  if (playing) {
    /* the voice is the clock while it plays; each file is as long as its sentence is given */
    /* the picture waits for the voice to start (up to a second: Safari starts late), and its time never runs
       backwards: else the start of the sentence, a join between scenes, would be shown twice */
    if (sounding && !audio.paused && !audio.ended) el = Math.max(el, audio.currentTime);
    else if (!sounding && !audio.error && (wait += dt) < 1) { /* hold */ }
    else el += dt;
    dirty = true;
    if (el >= durs[at] || (sounding && audio.ended)) {
      if (at === cues.length - 1) { el = durs[at]; setPlaying(false); } else load(at + 1);
    }
  }
  const nw = root.clientWidth < 600, W = nw ? 360 : 960, H = nw ? 800 : 540;
  const k = root.clientWidth / W * Math.min(2, devicePixelRatio || 1), w = Math.round(W * k), h = Math.round(H * k);
  if (w && (cv.width !== w || cv.height !== h)) { cv.width = w; cv.height = h; dirty = true; }
  if (dirty && w) {
    const c = cues[at];
    g.setTransform(k, 0, 0, k, 0, 0);
    draw(g, c, sceneTime(c, el, durs[at]), (starts[at] + Math.min(el, durs[at])) / starts[cues.length], nw);
    dirty = false;
  }
  requestAnimationFrame(frame);
};
load(0);
label();
requestAnimationFrame(frame);
})();
