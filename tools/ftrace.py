#!/usr/bin/env python3
"""Frame trace of the ESP32-S3 build (FTRACE=1, see main/platform/esp32/ftrace.h).

  tools/ftrace.py capture --port /dev/cu.usbserial-110 --out raw.log [--timeout 400]
      resets the board and saves the whole console until FTRACE END
  tools/ftrace.py analyze raw.log --out frames.json [--summary summary.md]
      decodes the events into frames: core 0 phase spans, core 1 job spans, SPI transactions, per band
"""
import argparse, base64, collections, json, statistics, struct, sys, time

C0 = {1: 'bl', 2: 'transform', 14: 'bin', 3: 'clear+continuing', 4: 'gen', 5: 'floor', 9: 'hud', 6: 'scan',
      10: 'build rects', 11: 'queue to SPI', 12: 'queued', 7: 'frame tail', 8: 'buffer wait', 13: 'frame'}
TAG1 = {0: 'none', 1: 'transform', 2: 'bin', 3: 'early band', 4: 'continuing', 5: 'gen', 6: 'floor', 7: 'scan',
        8: 'animation (motion/IK/physics/skin)'}


def capture(a):
    import serial
    s = serial.Serial(a.port, 115200, timeout=0.5)
    s.setDTR(False); s.setRTS(True); time.sleep(0.1); s.setRTS(False)   # reset: t=0 of the dance
    out, buf, t_end, done = open(a.out, 'wb'), b'', time.time() + a.timeout, False
    while time.time() < t_end and not done:
        chunk = s.read(65536)
        out.write(chunk); buf += chunk
        *lines, buf = buf.split(b'\n')
        for l in lines:
            if l.startswith(b'FTRACE '): print(l.decode('ascii', 'replace').strip(), flush=True)
            if l.startswith(b'FTRACE END'): done = True
    # a few more seconds of PROF/FT lines after the dump (the trace's own frames are in the dump)
    t2 = time.time() + a.after
    while time.time() < t2: out.write(s.read(65536))
    out.close()
    if not done: sys.exit('no FTRACE END within the timeout')


def load(raw):
    ev, meta, srcinfo = {0: [], 1: [], 2: []}, {}, {}
    for l in open(raw, errors='replace'):
        l = l.strip()
        if l.startswith('FTRACE BEGIN'):
            meta = {k: float(v) if '.' in v else int(v) for k, v in (w.split('=') for w in l.split()[2:])}
        elif l.startswith('FTRACE SRC'):
            p = l.split(); srcinfo[int(p[2])] = {k: int(v) for k, v in (w.split('=') for w in p[3:])}
        elif l.startswith('FTE '):
            p = l.split(); src, i = int(p[1]), int(p[2])
            d = base64.b64decode(p[3])
            if i != len(ev[src]): raise SystemExit('gap in recorder %d at %d' % (src, i))
            ev[src] += list(struct.iter_unpack('<II', d))
    for s, info in srcinfo.items():
        if len(ev[s]) != info['n']: raise SystemExit('recorder %d: %d events, header says %d' % (s, len(ev[s]), info['n']))
    return meta, srcinfo, ev


def unwrap(ev):
    """u32 microseconds -> int, relative to the first frame event"""
    t0 = ev[0][0][0]
    return {s: [(((t - t0 + 2 ** 31) % 2 ** 32) - 2 ** 31, c & 0xff, c >> 8 & 0xff, c >> 16) for t, c in e]
            for s, e in ev.items()}


def analyze(a):
    meta, srcinfo, raw = load(a.raw)
    ev = unwrap(raw)
    c0, c1, isr = ev[0], ev[1], ev[2]
    fstarts = [(t, aux) for t, ty, b, aux in c0 if ty == 13]
    # core 0 spans: each event starts a phase that lasts until the next event
    spans0 = [(t, c0[i + 1][0], C0.get(ty, str(ty)), b) for i, (t, ty, b, _) in enumerate(c0[:-1]) if ty != 13]
    # core 1: job spans (aux = tag), early-band waits
    jobs, open_job, ewaits, open_w = [], None, [], {}
    for t, ty, b, aux in c1:
        if ty == 20: open_job = (t, aux)
        elif ty == 21 and open_job: jobs.append((open_job[0], t, TAG1.get(open_job[1], str(open_job[1])))); open_job = None
        elif ty == 22: open_w[b] = t
        elif ty == 23 and b in open_w: ewaits.append((open_w.pop(b), t, b))
    # SPI pixel transactions: start/end pairs in order
    dma, open_d = [], None
    for t, ty, b, aux in isr:
        if ty == 30: open_d = (t, b, aux)
        elif ty == 31 and open_d: dma.append((open_d[0], t, open_d[1], open_d[2])); open_d = None
    NB = meta.get('bands', 8)
    frames = []
    for k in range(len(fstarts) - 1):
        f0, f1 = fstarts[k][0], fstarts[k + 1][0]
        s0 = [s for s in spans0 if f0 <= s[0] < f1]
        bands = []
        for b in range(NB):
            bs = [s for s in s0 if s[3] == b and s[2] not in ('bl', 'transform', 'bin', 'frame tail')]
            if not bs: continue
            ph = collections.defaultdict(int)
            for s in bs: ph[s[2]] += s[1] - s[0]
            wait = [s for s in bs if s[2] == 'buffer wait']
            start = wait[-1][1] if wait else bs[0][0]          # drawing starts when the buffer is free
            q = [s for s in bs if s[2] == 'queued']
            end = q[-1][0] if q else bs[-1][1]
            bands.append({'band': b, 'wait_start_us': wait[-1][0] - f0 if wait else None, 'draw_start_us': start - f0,
                          'queued_us': end - f0, 'core0_us': dict(ph)})
        frames.append({'frame': fstarts[k][1], 'start_us': f0, 'ms': (f1 - f0) / 1000,
                       'core0': [[s[0] - f0, s[1] - f0, s[2], s[3]] for s in s0],
                       'core1_jobs': [[j[0] - f0, j[1] - f0, j[2]] for j in jobs if f0 <= j[0] < f1],
                       'core1_buffer_waits': [[w[0] - f0, w[1] - f0, w[2]] for w in ewaits if f0 <= w[0] < f1],
                       'bands': bands})
    # SPI transactions grouped into one band's send: consecutive transactions of the same band
    queues = [(t, b) for t, ty, b, _ in c0 if ty == 11]
    groups, cur = [], None
    for d in dma:
        if cur is None or d[2] != cur['band'] or d[0] - cur['end'] > 5000:
            cur = {'band': d[2], 'start': d[0], 'end': d[1], 'bytes': d[3], 'n': 1, 'busy': d[1] - d[0]}; groups.append(cur)
        else:
            cur['end'] = d[1]; cur['bytes'] += d[3]; cur['n'] += 1; cur['busy'] += d[1] - d[0]
    # attach each group to the latest queue event of that band at or before its start
    for g in groups:
        cand = [t for t, b in queues if b == g['band'] and t <= g['start']]
        g['queued_at'] = cand[-1] if cand else None
    for fr in frames:
        f0, f1 = fr['start_us'], fr['start_us'] + fr['ms'] * 1000
        for bd in fr['bands']:
            g = next((g for g in groups if g['queued_at'] is not None and f0 <= g['queued_at'] < f1 and g['band'] == bd['band']), None)
            if g:
                bd['dma'] = {'start_us': g['start'] - f0, 'end_us': g['end'] - f0, 'bytes': g['bytes'], 'transactions': g['n'],
                             'wire_busy_us': g['busy']}
    # the SPI line over the whole trace: busy / idle per frame, idle gaps by the bands around them, and the
    # buffer waits (core 0's 'buffer wait' phase, core 1's early-band wait) longer than 0.1 ms
    T0, T1, nf = fstarts[0][0], fstarts[-1][0], max(1, len(fstarts) - 1)
    busy = sum(max(0, min(e, T1) - max(s, T0)) for s, e, _, _ in dma)
    gaps = collections.defaultdict(int)
    ds = sorted(dma)
    for x, y in zip(ds, ds[1:]):
        if y[0] - x[1] > 50 and x[1] >= T0 and y[0] <= T1: gaps['%d->%d' % (x[2], y[2])] += y[0] - x[1]
    w0 = [(s[1] - s[0], s[3]) for s in spans0 if s[2] == 'buffer wait' and T0 <= s[0] < T1]
    w1 = [(e - s, b) for s, e, b in ewaits if T0 <= s < T1]
    wire = {'frames': nf, 'span_ms_per_frame': (T1 - T0) / nf / 1000, 'busy_ms_per_frame': busy / nf / 1000,
            'idle_ms_per_frame': (T1 - T0 - busy) / nf / 1000,
            'idle_gaps_over_50us_ms_per_frame': {k: v / nf / 1000 for k, v in sorted(gaps.items(), key=lambda kv: -kv[1])},
            'core0_buffer_waits_over_100us': {'n': sum(1 for d, _ in w0 if d > 100), 'ms_per_frame': sum(d for d, _ in w0 if d > 100) / nf / 1000,
                                              'by_band': dict(collections.Counter(b for d, b in w0 if d > 100))},
            'core1_early_waits_over_100us': {'n': sum(1 for d, _ in w1 if d > 100), 'ms_per_frame': sum(d for d, _ in w1 if d > 100) / nf / 1000,
                                             'by_band': dict(collections.Counter(b for d, b in w1 if d > 100))}}
    out = {'meta': meta, 'recorders': srcinfo, 'frames': frames, 'wire': wire,
           'note': 'esp_timer microseconds; times are relative to each frame start (core 0 entering the frame loop)'}
    json.dump(out, open(a.out, 'w'), indent=1)
    if a.summary: open(a.summary, 'w').write(summary(out))
    print(summary(out))


def stats(v):
    v = [x for x in v if x is not None]
    if not v: return '—'
    v = sorted(v)
    return '%.2f / %.2f / %.2f' % (statistics.mean(v), v[len(v) // 2], v[int(len(v) * 0.99) - 1 if len(v) > 1 else 0])


def summary(o):
    F = o['frames']; NB = o['meta'].get('bands', 8)
    L = ['frames: %d, mean %.2f ms (%.1f fps), median %.2f ms, max %.2f ms' % (
        len(F), statistics.mean(f['ms'] for f in F), 1000 / statistics.mean(f['ms'] for f in F),
        statistics.median(f['ms'] for f in F), max(f['ms'] for f in F)),
        'recorders: ' + ', '.join('%s n=%d lost=%d' % (k, v['n'], v['lost']) for k, v in o['recorders'].items()), '',
        'per frame, core 0 (ms, mean / median / p99):']
    tot = collections.defaultdict(list)
    for f in F:
        acc = collections.defaultdict(int)
        for s, e, name, b in f['core0']: acc[name] += e - s
        for k in C0.values():
            if k != 'frame': tot[k].append(acc.get(k, 0) / 1000)
    for k, v in tot.items(): L.append('  %-18s %s' % (k, stats(v)))
    c1 = collections.defaultdict(list)
    for f in F:
        acc = collections.defaultdict(int)
        for s, e, name in f['core1_jobs']: acc[name] += e - s
        for k in TAG1.values(): c1[k].append(acc.get(k, 0) / 1000)
    L += ['', 'per frame, core 1 jobs (ms, mean / median / p99; the rest is idle):']
    for k, v in c1.items():
        if any(v): L.append('  %-34s %s' % (k, stats(v)))
    L += ['', 'per band (ms, mean / median / p99):',
          '  band  buffer wait        draw (free -> queued)  DMA (first start -> last end)  wire busy']
    for b in range(NB):
        bw, dr, dm, wb = [], [], [], []
        for f in F:
            bd = next((x for x in f['bands'] if x['band'] == b), None)
            if not bd: continue
            bw.append(bd['core0_us'].get('buffer wait', 0) / 1000)
            dr.append((bd['queued_us'] - bd['draw_start_us']) / 1000)
            if 'dma' in bd: dm.append((bd['dma']['end_us'] - bd['dma']['start_us']) / 1000); wb.append(bd['dma']['wire_busy_us'] / 1000)
        L.append('  %4d  %-18s %-22s %-30s %s' % (b, stats(bw), stats(dr), stats(dm), stats(wb)))
    w = o.get('wire')
    if w:
        L += ['', 'SPI line over the trace (ms per frame): busy %.3f, idle %.3f (frames start to start: %.3f)' % (
            w['busy_ms_per_frame'], w['idle_ms_per_frame'], w['span_ms_per_frame']),
              '  idle gaps > 50 us, by the bands sent before -> after: ' +
              ', '.join('%s %.3f' % (k, v) for k, v in list(w['idle_gaps_over_50us_ms_per_frame'].items())[:6])]
        for k, name in (('core0_buffer_waits_over_100us', 'core 0 buffer waits'), ('core1_early_waits_over_100us', 'core 1 early-band waits')):
            x = w[k]
            L.append('  %s > 0.1 ms: %d, %.3f ms per frame, by band %s' % (name, x['n'], x['ms_per_frame'],
                     ' '.join('%s:%d' % kv for kv in sorted(x['by_band'].items()))))
    return '\n'.join(L) + '\n'


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); sp = ap.add_subparsers(dest='cmd', required=True)
    c = sp.add_parser('capture'); c.add_argument('--port', required=True); c.add_argument('--out', required=True)
    c.add_argument('--timeout', type=float, default=400); c.add_argument('--after', type=float, default=3)
    n = sp.add_parser('analyze'); n.add_argument('raw'); n.add_argument('--out', required=True); n.add_argument('--summary')
    a = ap.parse_args()
    {'capture': capture, 'analyze': analyze}[a.cmd](a)
