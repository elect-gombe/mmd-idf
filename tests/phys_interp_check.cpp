/*
 * Physics interpolation check (host only): how smoothly the swinging parts move when the display rate
 * is not a multiple of the physics rate.
 *
 *   tests/phys_interp_check.sh             builds and runs both parts below
 *
 * Part 1, "model": the accumulator of Runtime::physics() replayed with a stand-in for the physics state
 *   (its time). For each display frame it prints the time the rendered pose belongs to (tau) against the
 *   display time t, for three interpolation formulas:
 *     old    alpha = 1 - acc/PH on frames that stepped, 1 on frames that did not (before the fix)
 *     lag    alpha = acc/PH: always between the last two steps, one step behind (the fix)
 *     ahead  step until the physics is at or past t, alpha = 1 + acc/PH, acc in (-PH, 0]
 *   Ideal: tau - t constant (lag std 0), tau advancing at the display rate (speed std 0), no frozen frame.
 *
 * Part 2, "runtime": the real Scene + Runtime (model1052.h, its motion) at a display rate. For the 13
 *   mode-1 bodies (hair, skirt...) it finds per frame the time on the run's own step states whose pose
 *   matches the rendered pose, and reports the same lag / speed / frozen numbers. It checks that the
 *   runtime does what part 1 assumes (on frames without a step too). Built against runtime.hpp as is.
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <vector>

#ifdef PHYS_CHECK_RUNTIME
#include "core/anim/scene.cpp"
#endif

namespace {

struct Stats {
  int frames = 0, frozen = 0;
  double lag_sum = 0, lag_sq = 0, lag_min = 1e9, lag_max = -1e9, sp_sq = 0;
  int sp_n = 0;
  void add(double lag_ms) {
    frames++; lag_sum += lag_ms; lag_sq += lag_ms * lag_ms;
    if (lag_ms < lag_min) lag_min = lag_ms;
    if (lag_ms > lag_max) lag_max = lag_ms;
  }
  void speed(double r) { sp_sq += (r - 1) * (r - 1); sp_n++; if (fabs(r) < 1e-3) frozen++; }
  double mean() const { return lag_sum / frames; }
  double sd() const { double m = mean(); return sqrt(fmax(0, lag_sq / frames - m * m)); }
  void print(const char *name) const {
    printf("  %-6s lag %6.2f ms (sd %5.2f, %5.2f..%5.2f)  speed sd %5.3f  frozen %5.1f%%\n", name, mean(), sd(), lag_min,
           lag_max, sqrt(sp_sq / sp_n), 100.0 * frozen / sp_n);
  }
};

/* display frame times: fps, +-jitter (fraction of the frame), deterministic */
std::vector<float> frame_dts(float fps, float jitter, int n, unsigned seed) {
  std::vector<float> d(n);
  for (int i = 0; i < n; i++) {
    seed = seed * 1103515245u + 12345u;
    const float u = ((seed >> 8) & 0xFFFF) / 65535.f * 2.f - 1.f;
    d[i] = (1.f + jitter * u) / fps;
  }
  return d;
}

/* ---------------------------------------------------------------- part 1 */
void model_case(float fps, float jitter) {
  const float PH = 1.f / 60.f;
  const int max_steps = 2;   /* Scene::update in real time */
  const std::vector<float> dts = frame_dts(fps, jitter, 3000, 1);
  printf("%g fps%s\n", fps, jitter > 0 ? " (jittered)" : "");
  for (int v = 0; v < 3; v++) {
    Stats s;
    float acc = 0;
    double T = 0;      /* time of the latest step (physics clock) */
    double prev_tau = 0, prev_t = 0;
    for (size_t i = 0; i < dts.size(); i++) {
      const float dt = dts[i];
      acc += dt;
      int n = 0;
      if (v < 2) {
        while (acc >= PH && n < max_steps) { acc -= PH; n++; T += PH; }
        if (acc > PH) acc = PH;
      } else {
        while (acc > 1e-6f && n < max_steps) { acc -= PH; n++; T += PH; }
        if (acc > 0) acc = 0;
      }
      const double t = T + acc;   /* display time on the physics clock (dropped time removed) */
      float alpha = v == 0 ? (n > 0 ? 1.f - acc / PH : 1.f) : v == 1 ? acc / PH : 1.f + acc / PH;
      const double tau = T - PH + alpha * PH;
      if (i > 50) {
        s.add((t - tau) * 1e3);
        s.speed((tau - prev_tau) / (t - prev_t));
      }
      prev_tau = tau; prev_t = t;
    }
    s.print(v == 0 ? "old" : v == 1 ? "lag" : "ahead");
  }
}

#ifdef PHYS_CHECK_RUNTIME
/* ---------------------------------------------------------------- part 2 */
using namespace mmd;
using namespace mmdrt;

/* positions of the mode-1 bodies (hair, skirt...): v = 0 rendered (from their bones, what the skinning
   sees), 1 latest step state, 2 the step state before it */
void sample(std::vector<double> &out, int v) {
  for (int r = 0; r < MMD_NRB; r++) {
    const mmd_rigid_t &rb = mmd_rigids[r];
    if (rb.mode != 1) continue;
    V3 p;
    if (v == 0) {
      const int b = rb.bone;
      p = g_rt.wpos[b] + rot(g_rt.wrot[b], v3(rb.pos) - v3(mmd_bones[b].pos));
    } else p = v == 1 ? g_rt.bp[r] : g_rt.sp0[r];
    out.push_back(p.x); out.push_back(p.y); out.push_back(p.z);
  }
}

/* one run at a display rate. The ground truth is the run's own step states: the state after step k
   belongs to physics time k*PH, the display time is the latest step's time + acc. Per frame the rendered
   pose is matched to the piecewise linear path through those states (0.05 ms grid), which gives the time
   it shows. */
void runtime_case(float fps, float jitter, float start, double secs) {
  const double PH = Runtime::PH;
  const int n = int(secs * fps);
  const std::vector<float> dts = frame_dts(fps, jitter, n, 7);
  Scene sc;
  if (!sc.init(start)) { fprintf(stderr, "init failed\n"); exit(1); }
  Mat4 vp{};
  std::vector<std::vector<double>> st;   /* step states by step index */
  std::vector<char> have;
  long k = 0;
  Stats s;
  double prev_tau = 0, prev_t = 0;
  for (int i = 0; i < n; i++) {
    sc.update(vp, dts[i]);   /* fixed_dt only feeds the clock; the physics path is the real-time one */
    if (i == 0) continue;    /* warmup */
    k += g_rt.nsteps_frame;
    const double T = k * PH, t = T + g_rt.acc;
    if ((long)st.size() <= k) { st.resize(k + 1); have.resize(k + 1, 0); }
    if (g_rt.nsteps_frame > 0) {
      st[k].clear(); sample(st[k], 1); have[k] = 1;
      st[k - 1].clear(); sample(st[k - 1], 2); have[k - 1] = 1;
    }
    std::vector<double> x;
    sample(x, 0);
    double best = 1e30, btau = t;
    for (long j = k - 3; j < k + 1; j++) {
      if (j < 0 || !have[j] || j + 1 >= (long)have.size() || !have[j + 1]) continue;
      for (int g = 0; g <= 333; g++) {
        const double a = g / 333.0;
        double e = 0;
        for (size_t c = 0; c < x.size(); c++) {
          const double d = x[c] - (st[j][c] + (st[j + 1][c] - st[j][c]) * a);
          e += d * d;
        }
        if (e < best) { best = e; btau = (j + a) * PH; }
      }
    }
    if (t > 0.5) {
      s.add((t - btau) * 1e3);
      s.speed((btau - prev_tau) / (t - prev_t));
    }
    prev_tau = btau; prev_t = t;
  }
  printf("  %3g fps%-9s", fps, jitter > 0 ? " jittered" : "");
  s.print("");
}
#endif

}  // namespace

int main(int argc, char **argv) {
  const bool runtime = argc > 1 && !strcmp(argv[1], "runtime");
  if (!runtime) {
    printf("== accumulator model (max 2 steps, PH = 1/60 s)\n");
    for (float fps : {30.f, 60.f, 70.f, 75.f, 90.f, 120.f}) model_case(fps, 0);
    for (float fps : {60.f, 75.f}) model_case(fps, 0.15f);
    return 0;
  }
#ifdef PHYS_CHECK_RUNTIME
  const float start = argc > 2 ? atof(argv[2]) : 20.f;
  const double secs = argc > 3 ? atof(argv[3]) : 8.0;
  printf("== runtime, model1052, motion from %.0f s, %.0f s per case\n", start, secs);
  for (float fps : {60.f, 70.f, 75.f, 90.f, 120.f}) runtime_case(fps, 0, start, secs);
  for (float fps : {60.f, 75.f}) runtime_case(fps, 0.15f, start, secs);
  return 0;
#else
  fprintf(stderr, "built without PHYS_CHECK_RUNTIME\n");
  return 1;
#endif
}
