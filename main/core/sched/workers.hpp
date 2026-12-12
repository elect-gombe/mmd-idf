/*
 * Fork-join over a fixed set of spinning helper workers (one per extra core).
 *
 *   Workers w(2);                        // the caller is part 0, one helper is part 1
 *   w.run([&](int part) { ... });        // every part runs the lambda, run() returns when all are done
 *   w.post(fn); ...; w.join();           // asynchronous: helpers start now, the caller joins later
 *
 * The helpers are started by the platform (a FreeRTOS task pinned to core 1 on the ESP32, std::thread on
 * the host) and call helper_loop(id). They spin instead of blocking: a band is ~1 ms of work and an RTOS
 * wake-up would cost more than the work it hands over. This replaces the old vtaskstate switch (one enum
 * value and one case per job); any function can now be handed to the other core.
 */
#pragma once
#include <stdint.h>
#ifdef ESP_PLATFORM
#include "core/config_defs.h"
#endif
#if defined(ESP_PLATFORM) && defined(FTRACE) && FTRACE
extern "C" void ftrace_job(int begin);   /* frame trace: a helper job starts / ends (platform/esp32/ftrace.c) */
#define MMD_JOB_TRACE(begin) ftrace_job(begin)
#else
#define MMD_JOB_TRACE(begin) ((void)0)
#endif

namespace mmd {

class Workers {
public:
  using Fn = void (*)(void *ctx, int part);
  static constexpr int kMax = 4;

  explicit Workers(int parts = 1) : parts_(parts < 1 ? 1 : (parts > kMax ? kMax : parts)) {}
  int parts() const { return parts_; }

  /* helpers start fn(ctx, 1..parts-1) and return at once; a post must be joined before the next one */
  void post(Fn fn, void *ctx) {
    for (int i = 1; i < parts_; i++) {
      Slot &s = slot_[i];
      s.fn = fn; s.ctx = ctx;
      __atomic_store_n(&s.seq, s.seq + 1, __ATOMIC_RELEASE);
    }
  }
  /* waits until every helper has finished its last posted job */
  void join() const {
    for (int i = 1; i < parts_; i++)
      while (__atomic_load_n(&slot_[i].done, __ATOMIC_ACQUIRE) != slot_[i].seq) relax();
  }
  bool busy() const {
    for (int i = 1; i < parts_; i++) if (__atomic_load_n(&slot_[i].done, __ATOMIC_ACQUIRE) != slot_[i].seq) return true;
    return false;
  }
  void run(Fn fn, void *ctx) { post(fn, ctx); fn(ctx, 0); join(); }

  /* lambda forms: the closure must outlive the job (it does for run(); for post(), keep it until join()) */
  template <class F> void run(F &f) { run(&tramp<F>, &f); }
  template <class F> void run(F &&f) { run(&tramp<F>, &f); }
  template <class F> void post(F &f) { post(&tramp<F>, &f); }

  /* body of helper `id` (1..parts-1); returns after stop() */
  void helper_loop(int id) {
    Slot &s = slot_[id];
    /* start from the last job done, not the last posted: a job posted before this helper started must
       still run (reading seq here lost it and the poster waited forever) */
    uint32_t seen = __atomic_load_n(&s.done, __ATOMIC_ACQUIRE);
    for (;;) {
      uint32_t q;
      while ((q = __atomic_load_n(&s.seq, __ATOMIC_ACQUIRE)) == seen) relax();
      seen = q;
      if (!s.fn) { __atomic_store_n(&s.done, seen, __ATOMIC_RELEASE); return; }
      MMD_JOB_TRACE(1);
      s.fn(s.ctx, id);
      MMD_JOB_TRACE(0);
      __atomic_store_n(&s.done, seen, __ATOMIC_RELEASE);
    }
  }
  void stop() { join(); post(nullptr, nullptr); join(); }

private:
  struct alignas(32) Slot {   /* one cache line each: the helpers spin on their own */
    Fn fn = nullptr;
    void *ctx = nullptr;
    uint32_t seq = 0;
    uint32_t done = 0;
  };
  template <class F> static void tramp(void *ctx, int part) { (*static_cast<F *>(ctx))(part); }
  static inline void relax() {
#if defined(__x86_64__) || defined(__i386__)
    __builtin_ia32_pause();
#endif
  }
  int parts_;
  Slot slot_[kMax];
};

}  // namespace mmd
