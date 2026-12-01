/*
 * Browser front end of the portable core (Emscripten, built by tools/web_build.sh). Runs the same frame
 * as the PC build (host/frame.hpp) on one thread with fixed 1/30 s steps. Against `mmd_host render ... -j 1`
 * from the same start time a frame differs in a few pixels at most (sinf, atan2f, powf ... come from
 * Emscripten's libm instead of the host's); tests/web_check.mjs checks that bound.
 *
 * Interface with the page (the same one the pre-refactor web build had, so older pages still load it):
 *   createMMD({ preRun: [m => { m.ENV.MMD_START = "20"; }],   start time in seconds of the dance
 *               onFrame(ptr, w, h, t, ms) {...},              each frame: HEAPU16 at ptr, w x h pixels in
 *                                                             draw-buffer order (bytes swapped RGB565),
 *                                                             dance time t, ms spent on the frame
 *               waitMs() {...} })                             ms to wait before the next frame, < 0 = hold
 */
#include <emscripten.h>
#include <stdio.h>
#include <stdlib.h>
#include "frame.hpp"

using namespace mmd;

EM_JS(void, web_frame, (const uint16_t *px, int w, int h, float t, float ms), { Module.onFrame(px, w, h, t, ms); });
EM_JS(int, web_wait_ms, (), { return Module.waitMs ? Module.waitMs() : 0; });

int main() {
  static Workers workers(1);
  static HostFrame frame(workers);
  static uint16_t fb[HostFrame::W * HostFrame::H];
  const char *s = getenv("MMD_START");
  if (!frame.init(s ? (float)atof(s) : 0.f, false)) { fprintf(stderr, "init failed\n"); return 1; }
  for (;;) {
    const double t0 = emscripten_get_now();
    const FrameTimes t = frame.render(fb, 1.f / 30.f);
    web_frame(fb, HostFrame::W, HostFrame::H, t.time_s, (float)(emscripten_get_now() - t0));
    int w;
    while ((w = web_wait_ms()) < 0) emscripten_sleep(30);   /* paused: the page holds the next frame */
    emscripten_sleep(w);                                      /* yields to the page even when w is 0 */
  }
}
