/*
 * SendPool: the memory bands are drawn in and sent from, as a ring over one or more chunks.
 *
 * A band is drawn in a whole area (W x DRAW_NLINES pixels) at the head. BandPresenter packs the rectangles it
 * sends to the start of that area, and commit() moves the head on by just those bytes: the rest of the area
 * is the next band's. Bands that send little (sky, a still camera) leave room for more bands in flight.
 *   reserve(done)  the area for the next band, and the transfer count it must wait for before writing it
 *                  (every earlier send that overlaps it); wraps to the next chunk when the rest of this one
 *                  is shorter than an area
 *   commit(bytes)  the band drawn in the reserved area sends `bytes` from its start (0: nothing, the area
 *                  stays the head)
 *   sent(seq)      the transfer count at which that send is done (lcd_queued_seq() after queueing it)
 * Chunks of exactly one area each make the old ring of band buffers (one band per buffer).
 * Portable (host unit tests); transfer counts compare as int32 differences, like lcd_done_seq.
 */
#pragma once
#include <stdint.h>
#include <stddef.h>

namespace mmd {

class SendPool {
public:
  static constexpr int kMaxChunks = 8, kMaxRegions = 32;

  /* area: bytes of one band (multiple of 4); chunks must hold at least one area each */
  void set_area(int area) { area_ = area; }
  bool add_chunk(void *p, int bytes) {
    bytes &= ~3;
    if (nchunks_ == kMaxChunks || bytes < area_ || !p) return false;
    base_[nchunks_] = (uint8_t *)p;
    size_[nchunks_++] = bytes;
    return true;
  }
  int chunks() const { return nchunks_; }
  int bytes() const { int s = 0; for (int i = 0; i < nchunks_; i++) s += size_[i]; return s; }
  int chunk_bytes(int i) const { return size_[i]; }
  /* call once after the chunks: the area reserved right after a commit must not overlap that send (its
     transfer count is not known yet). It can't when a wrap goes to another chunk, nor in one chunk of three
     areas or more (a send starting below one area ends below two); one chunk of two to three areas is cut
     in two. False: less than two areas in all. */
  bool finish() {
    if (nchunks_ == 1 && size_[0] < 3 * area_ && size_[0] >= 2 * area_) {
      const int h = (size_[0] / 2) & ~15;   /* both halves 16-byte aligned (see commit) */
      base_[1] = base_[0] + h;
      size_[1] = size_[0] - h;
      size_[0] = h;
      nchunks_ = 2;
    }
    return nchunks_ >= 2 || (nchunks_ == 1 && size_[0] >= 3 * area_);
  }

  uint16_t *reserve(uint32_t done, uint32_t *need) {
    if (!reserved_) {
      if (off_ + area_ > size_[hc_]) { hc_ = (hc_ + 1) % nchunks_; off_ = 0; }
      reserved_ = true;
    }
    /* forget sends that are done, oldest first (they finish in order) */
    while (nreg_ > 0 && reg_[first_].pending == 0 && (int32_t)(done - reg_[first_].seq) >= 0) {
      first_ = (first_ + 1) % kMaxRegions;
      nreg_--;
    }
    uint32_t n = done;
    for (int k = 0; k < nreg_; k++) {
      const Region &r = reg_[(first_ + k) % kMaxRegions];
      if (!r.pending && r.chunk == hc_ && r.off < off_ + area_ && off_ < r.end && (int32_t)(r.seq - n) > 0) n = r.seq;
    }
    *need = n;
    return (uint16_t *)(base_[hc_] + off_);
  }

  /* false when kMaxRegions sends are tracked (the caller keeps fewer bands in flight than that) */
  bool commit(int bytes) {
    reserved_ = false;
    if (bytes <= 0) return true;
    if (nreg_ == kMaxRegions) return false;
    Region &r = reg_[(first_ + nreg_++) % kMaxRegions];
    r.chunk = hc_;
    r.off = off_;
    /* 16-byte steps: clear_color()'s PIE stores (ee.vst.128) drop the low 4 address bits, so an area that
       starts off 16 would clear 4-12 bytes of the previous send and leave its own last pixels stale */
    r.end = off_ + ((bytes + 15) & ~15);
    r.seq = 0;
    r.pending = 1;
    off_ = r.end;
    return true;
  }
  void sent(uint32_t seq) {
    if (nreg_ == 0) return;
    Region &r = reg_[(first_ + nreg_ - 1) % kMaxRegions];
    r.seq = seq;
    r.pending = 0;
  }
  int tracked() const { return nreg_; }

private:
  struct Region { int chunk, off, end; uint32_t seq; int pending; };
  uint8_t *base_[kMaxChunks] = {};
  int size_[kMaxChunks] = {};
  int nchunks_ = 0, area_ = 0;
  int hc_ = 0, off_ = 0;   /* head: chunk and byte offset */
  bool reserved_ = false;
  Region reg_[kMaxRegions] = {};
  int first_ = 0, nreg_ = 0;
};

}  // namespace mmd
