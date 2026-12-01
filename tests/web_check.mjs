// Web build vs. PC build: the browser module (tools/web_build.sh) must draw the frames the PC front end
// draws from the same start time with one worker. The two link different libm (sinf, atan2f, powf ...),
// so a frame may differ in a few pixels (1-11 of 76800 seen); more than MAX_DIFF in any frame means the
// web build renders something else.
//   node tests/web_check.mjs WEB_JS PPM_DIR START FRAMES [MAX_DIFF=64]
// PPM_DIR holds `mmd_host render PPM_DIR START FRAMES -j 1`. Exit 1 if a frame differs in more than MAX_DIFF pixels.
import { createRequire } from 'node:module';
import { readFileSync } from 'node:fs';
import path from 'node:path';

const [webJs, ppmDir, start, nFrames, maxArg] = process.argv.slice(2);
const maxDiff = maxArg === undefined ? 64 : +maxArg;
const frames = +nFrames;
if (!webJs || !ppmDir || !(frames > 0)) { console.error('usage: web_check.mjs WEB_JS PPM_DIR START FRAMES'); process.exit(2); }

function readPpm(file) {
  const b = readFileSync(file);
  let p = 0;
  const tok = () => { while (/\s/.test(String.fromCharCode(b[p]))) p++; let s = ''; while (!/\s/.test(String.fromCharCode(b[p]))) s += String.fromCharCode(b[p++]); return s; };
  if (tok() !== 'P6') throw new Error(file + ': not P6');
  const w = +tok(), h = +tok(); tok(); p++;
  return { w, h, rgb: b.subarray(p, p + w * h * 3) };
}

const createMMD = createRequire(import.meta.url)(path.resolve(webJs));
let n = 0, bad = 0, worst = 0, total = 0;
const done = new Promise(resolve => {
  const cfg = {
    print: () => {}, printErr: e => console.error(e),
    preRun: [m => { m.ENV.MMD_START = String(start); }],
    onFrame(ptr, w, h) {
      if (n >= frames) return;
      const ref = readPpm(path.join(ppmDir, `frame_${String(n).padStart(4, '0')}.ppm`));
      if (ref.w !== w || ref.h !== h) throw new Error(`frame ${n}: ${w}x${h} vs ${ref.w}x${ref.h}`);
      const px = cfg.HEAPU16, o = ptr >> 1;
      let diff = 0;
      for (let i = 0; i < w * h; i++) {   /* the same conversion as write_ppm in host_main.cpp */
        const v = px[o + i], c = ((v >> 8) | (v << 8)) & 0xffff;
        const r = (((c >> 11) & 31) * 255 / 31) | 0, g = (((c >> 5) & 63) * 255 / 63) | 0, bl = ((c & 31) * 255 / 31) | 0;
        if (r !== ref.rgb[i * 3] || g !== ref.rgb[i * 3 + 1] || bl !== ref.rgb[i * 3 + 2]) diff++;
      }
      total += diff; worst = Math.max(worst, diff);
      if (diff > maxDiff) { bad++; console.log(`frame ${n}: ${diff} pixels differ (limit ${maxDiff})`); }
      if (++n === frames) resolve();
    },
    waitMs: () => (n >= frames ? -1 : 0),
  };
  createMMD(cfg).catch(e => { console.error('module failed:', e); process.exit(1); });
});
await done;
console.log(`web vs PC: ${frames} frames from ${start}s, ${total} differing pixels in all, worst frame ${worst}` + (bad ? `, ${bad} frames over ${maxDiff}: FAIL` : ', ok'));
process.exit(bad ? 1 : 0);
