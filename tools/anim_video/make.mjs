// The narrated video of site/notes/anim: the page's own scenes, one stretch per spoken sentence, and the voice
// files that narrated.html plays (site/notes/anim/voice).  The voice is VOICEVOX:ずんだもん; its engine must be
// running (voicevox_engine's `run`, default http://127.0.0.1:50021).
//   node tools/anim_video/make.mjs [out dir = build/anim_video]
//   EP=opt: the sequel (opt_narration.js, opt.html, opt_voice, build/anim_video_opt/mmd_opt.mp4)
//   VOICE_ONLY=1 (voice files only)  STILLS=1 (one picture per sentence)  FPS=30  SPEAKER=<style id>
// Needs Chrome and ffmpeg.
import {spawn, execFileSync} from 'child_process';
import fs from 'fs';
import path from 'path';
import {fileURLToPath} from 'url';

const here = path.dirname(fileURLToPath(import.meta.url)), root = path.resolve(here, '../..');
const EP = process.env.EP || '', pre = EP ? EP + '_' : '';
const out = path.resolve(process.argv[2] || path.join(root, 'build/anim_video' + (EP ? '_' + EP : '')));
const ENGINE = process.env.VOICEVOX_URL || 'http://127.0.0.1:50021', SPEED = 1.1;
const FPS = +(process.env.FPS || 30);
const voiceDir = path.join(root, `site/notes/anim/${pre}voice`);
const CHROME = process.env.CHROME || '/Applications/Google Chrome.app/Contents/MacOS/Google Chrome';
const narration = fs.readFileSync(path.join(root, `site/notes/anim/${pre}narration.js`), 'utf8');
const script = JSON.parse(narration.slice(narration.indexOf('window.NARRATION =') + 18, narration.lastIndexOf(';')));
const PACE = script.pace, LEAD = 0.25 / PACE, TAIL = 0.35 / PACE;
fs.mkdirSync(path.join(out, 'audio'), {recursive: true});
fs.mkdirSync(voiceDir, {recursive: true});

/* ---- speech: one file per sentence for the page, and padded to the length of its stretch for the video */
const engine = async (what, init) => {
  const r = await fetch(ENGINE + what, init);
  if (!r.ok) throw new Error(`VOICEVOX ${what.split('?')[0]}: ${r.status}`);
  return r;
};
const speakers = await (await engine('/speakers')).json();
const speaker = +(process.env.SPEAKER || speakers.find(s => s.name === 'ずんだもん').styles.find(s => s.name === 'ノーマル').id);
const probe = f => +execFileSync('ffprobe', ['-v', 'error', '-show_entries', 'format=duration', '-of', 'csv=p=0', f]);
const list = [], kana = [];
let total = 0;
for (const [i, c] of script.cues.entries()) {
  const said = script.readings.slice().sort((a, b) => b[0].length - a[0].length).reduce((s, [a, b]) => s.replaceAll(a, b), c.text)
    .replace(/\s+/g, '');   /* the voice would pause at the spaces around the latin words */
  const query = await (await engine(`/audio_query?speaker=${speaker}&text=${encodeURIComponent(said)}`, {method: 'POST'})).json();
  query.speedScale = SPEED * PACE;
  kana.push(query.kana);
  const speech = await engine(`/synthesis?speaker=${speaker}`, {method: 'POST', headers: {'content-type': 'application/json'}, body: JSON.stringify(query)});
  /* a new scene is still moving in for a moment: the voice waits for it (the last one starts without a join) */
  const lead = i && c.scene !== script.cues[i - 1].scene && !(script.cutScenes || []).includes(c.scene) ? 0.8 / PACE + 0.1 : LEAD;
  const raw = path.join(out, 'audio', `${i}.raw.wav`), wav = path.join(out, 'audio', `${i}.wav`);
  fs.writeFileSync(raw, Buffer.from(await speech.arrayBuffer()));
  c.speech = probe(raw);
  c.dur = Math.ceil(Math.max(c.speech + lead + TAIL, (c.min || 0) / PACE) * FPS) / FPS;
  execFileSync('ffmpeg', ['-v', 'error', '-y', '-i', raw, '-af', `adelay=${Math.round(lead * 1000)}:all=1,apad`, '-t', String(c.dur), '-ar', '48000', '-ac', '1', wav]);
  execFileSync('ffmpeg', ['-v', 'error', '-y', '-i', wav, '-c:a', 'aac', '-b:a', '64k', '-movflags', '+faststart', path.join(voiceDir, `${i}.m4a`)]);
  c.start = total; total += c.dur;
  list.push(`file '${wav}'`);
}
for (const f of fs.readdirSync(voiceDir)) if (/^\d+\.m4a$/.test(f) && parseInt(f) >= script.cues.length) fs.unlinkSync(path.join(voiceDir, f));
fs.writeFileSync(path.join(voiceDir, 'index.js'),
  '/* written by tools/anim_video/make.mjs: seconds given to each sentence of ' + pre + 'narration.js. Voice: VOICEVOX:ずんだもん */\n' +
  `window.VOICE = ${JSON.stringify({durs: script.cues.map(c => +c.dur.toFixed(4))})};\n`);
fs.writeFileSync(path.join(out, 'kana.txt'), kana.join('\n') + '\n');
fs.writeFileSync(path.join(out, 'audio.txt'), list.join('\n'));
execFileSync('ffmpeg', ['-v', 'error', '-y', '-f', 'concat', '-safe', '0', '-i', path.join(out, 'audio.txt'), '-c', 'copy', path.join(out, 'narration.wav')]);
console.log(`narration ${total.toFixed(1)} s, ${script.cues.length} sentences`);
if (process.env.VOICE_ONLY) process.exit(0);

/* ---- the page in a headless Chrome */
const ch = spawn(CHROME, ['--headless=new', '--allow-file-access-from-files', '--remote-debugging-port=9351', '--user-data-dir=' + path.join(out, 'profile'), 'about:blank'], {stdio: 'ignore'});
process.on('exit', () => ch.kill());
for (let i = 0; i < 60; i++) { try { await fetch('http://127.0.0.1:9351/json/version'); break; } catch { await new Promise(r => setTimeout(r, 500)); } }
const tab = await (await fetch('http://127.0.0.1:9351/json/new?about:blank', {method: 'PUT'})).json();
const ws = new WebSocket(tab.webSocketDebuggerUrl);
await new Promise(r => ws.onopen = r);
let id = 0;
const wait = new Map(), errors = [];
ws.onmessage = e => {
  const m = JSON.parse(e.data);
  if (m.id) wait.get(m.id)(m.result);
  if (m.method === 'Runtime.exceptionThrown') errors.push(m.params.exceptionDetails.exception?.description);
};
const send = (method, params = {}) => new Promise(r => { wait.set(++id, r); ws.send(JSON.stringify({id, method, params})); });
const ev = async expression => {
  const r = await send('Runtime.evaluate', {returnByValue: true, awaitPromise: true, expression});
  if (r.exceptionDetails) throw new Error(r.exceptionDetails.exception?.description || 'evaluate failed');
  return r.result.value;
};
await send('Runtime.enable'); await send('Page.enable');
await send('Emulation.setDeviceMetricsOverride', {width: 1000, height: 800, deviceScaleFactor: 2, mobile: false});
await send('Page.navigate', {url: 'file://' + path.join(root, `site/notes/anim/${EP ? EP + '.html' : 'narrated.html'}`)});
await new Promise(r => setTimeout(r, 3000));
if (errors.length) throw new Error(errors.join('\n'));

/* the page's own frame (narrate.js), 960 x 540 drawn at twice the size */
await ev(`(() => {
  const cv = document.createElement('canvas');
  cv.width = 1920; cv.height = 1080;
  const g = cv.getContext('2d');
  window.shoot = (c, el, done, type) => {
    g.setTransform(2, 0, 0, 2, 0, 0);
    NARRATE.draw(g, c, NARRATE.sceneTime(c, el, c.dur), done, false);
    return cv.toDataURL(type, 0.93);
  };
})()`);

const cueAt = T => { let i = script.cues.length - 1; while (i > 0 && script.cues[i].start > T + 1e-6) i--; return script.cues[i]; };
const frameAt = async (T, type) => {
  const c = cueAt(T);
  const url = await ev(`shoot(${JSON.stringify(c)}, ${T - c.start}, ${T / total}, '${type}')`);
  return Buffer.from(url.split(',')[1], 'base64');
};

if (process.env.STILLS) {
  fs.mkdirSync(path.join(out, 'stills'), {recursive: true});
  for (const [i, c] of script.cues.entries())
    fs.writeFileSync(path.join(out, 'stills', `${String(i).padStart(2, '0')}.jpg`), await frameAt(c.start + c.dur * 0.75, 'image/jpeg'));
} else {
  const mp4 = path.join(out, EP ? `mmd_${EP}.mp4` : 'mmd_explainer.mp4');
  const ff = spawn('ffmpeg', ['-v', 'error', '-y', '-f', 'image2pipe', '-framerate', String(FPS), '-c:v', 'mjpeg', '-i', '-',
    '-i', path.join(out, 'narration.wav'), '-c:v', 'libx264', '-preset', 'medium', '-crf', '20', '-pix_fmt', 'yuv420p',
    '-c:a', 'aac', '-b:a', '128k', '-movflags', '+faststart', '-shortest', mp4], {stdio: ['pipe', 'inherit', 'inherit']});
  const done = new Promise((res, rej) => ff.on('close', code => code ? rej(new Error('ffmpeg ' + code)) : res()));
  const n = Math.round(total * FPS);
  for (let k = 0; k < n; k++) {
    if (!ff.stdin.write(await frameAt(k / FPS, 'image/jpeg'))) await new Promise(r => ff.stdin.once('drain', r));
    if (k % 300 === 0) console.log(`frame ${k}/${n}`);
  }
  ff.stdin.end();
  await done;
  console.log(mp4);
}
if (errors.length) console.log('page errors', errors.slice(0, 5));
ch.kill();
process.exit(0);
