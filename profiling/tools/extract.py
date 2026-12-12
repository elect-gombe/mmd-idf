#!/usr/bin/env python3
"""Turns the raw device logs in ../raw into tables for drawing (../derived). Nothing is smoothed or filled in:
every number is a count of samples or a value printed by the device.

  python3 profiling/tools/extract.py

pcprof_phys.txt (1 s, both cores sampled every 100 us):
  derived/pcprof_frames.json   per frame: start/end, the 8 bands (from core 0's phase tag), core 0 phase runs,
                               core 1 category runs
  derived/pcprof_bands.csv     one row per band
  derived/pcprof_frames.csv    one row per frame
console_*.log (one dance loop each):
  derived/ft_frames.csv        every frame time the device printed (FT lines, 10 us units -> ms)
  derived/prof_windows.csv     PROF / PROF2 / MMD_PROF lines (averages over 60 frames)
"""
import csv, itertools, json, os, re

HERE = os.path.dirname(os.path.abspath(__file__))
RAW, OUT = os.path.join(HERE, '..', 'raw'), os.path.join(HERE, '..', 'derived')

# tools/pcprof.py: core 0 writes its main-loop phase into the sample; core 1 carries the last job tag
PHASE0 = {0: 'other', 1: 'bl(motion/IK/phys/skin)', 2: 'vert+bin', 3: 'clear+continuing', 4: 'gen',
          5: 'floor+hud', 6: 'scan+send', 7: 'frame tail', 8: 'dma wait (buffer reuse)'}
TAG1 = {0: 'none yet', 1: 'TRANSFORM', 2: 'BIN', 3: 'EARLY(next band)', 4: 'DRAW_CONTINUING', 5: 'GENERATE',
        6: 'FLOOR', 7: 'SCAN'}


def runs(seq, t0, period):
    """[[start_us, end_us, value]] for each run of equal values"""
    out, i = [], 0
    for v, g in itertools.groupby(seq):
        n = len(list(g)); out.append([t0 + i * period, t0 + (i + n) * period, v]); i += n
    return out


def pcprof(name):
    tl = json.load(open(os.path.join(RAW, name + '.timeline.json')))
    period, cats, funcs = tl['period_us'], tl['cats'], tl['funcs']
    tags1 = []
    for l in open(os.path.join(RAW, name)):
        if l.startswith('PCP 1 '): tags1 += [int(w[:2], 16) for w in l.split()[3:]]
    c0, c1 = tl['cores']
    ph = c0['phase']
    # core 1: the physics step runs in its own task, so its samples carry a stale job tag and tools/pcprof.py
    # files many of them under the tag's category; go by the function (namespace mmdbt = phys_world.cpp)
    cat1 = []
    for k, f in zip(c1['cat'], c1['fn']):
        fn = funcs[f]
        cat1.append('physics' if ('mmdbt' in fn or 'phys_world.cpp' in fn) and cats[k] != 'wait' else cats[k])
    starts = [i for i in range(1, len(ph)) if ph[i] == 1 and ph[i - 1] != 1]   # entering bl = a frame starts
    frames = []
    for n, (a, b) in enumerate(zip(starts, starts[1:])):
        t = lambda i, core: (c0 if core == 0 else c1)['t0_us'] + i * period
        r0 = runs(ph[a:b], t(a, 0), period)
        # bands: core 0 ends each band with scan+send; a band runs from the previous band's end (the first one
        # from the end of vert+bin) to the end of its scan+send run
        vb_end = next((e for s, e, v in r0 if v == 2), r0[0][0])
        bands, s0, acc = [], vb_end, {}
        for s, e, v in r0:
            if e <= vb_end: continue
            acc[PHASE0[v]] = acc.get(PHASE0[v], 0) + (e - max(s, vb_end)) // period
            if v == 6:
                bands.append({'band': len(bands), 'start_us': s0, 'end_us': e, 'ms': (e - s0) / 1000,
                              'samples': acc}); s0, acc = e, {}
        tail = {k: v for k, v in acc.items()}
        i1a, i1b = (a * period + c0['t0_us'] - c1['t0_us']) // period, (b * period + c0['t0_us'] - c1['t0_us']) // period
        frames.append({
            'frame': n, 'start_us': t(a, 0), 'end_us': t(b, 0), 'ms': (b - a) * period / 1000,
            'bands_found': len(bands), 'bands': bands, 'after_last_band_samples': tail,
            'core0_phase_runs': [[s, e, PHASE0[v]] for s, e, v in r0],
            'core1_category_runs': runs(cat1[i1a:i1b], c1['t0_us'] + i1a * period, period),
            'core1_tag_runs': [[s, e, TAG1.get(v, str(v))] for s, e, v in
                               runs(tags1[i1a:i1b], c1['t0_us'] + i1a * period, period)],
            'core0_samples': {PHASE0[k]: ph[a:b].count(k) for k in sorted(set(ph[a:b]))},
            'core1_samples': {k: cat1[i1a:i1b].count(k) for k in sorted(set(cat1[i1a:i1b]))}})
    meta = {'source': 'raw/' + name, 'period_us': period, 'samples_per_core': len(ph),
            'note': 'sampled, not timestamped: every boundary is good to one sample (100 us). Frames are the '
                    'whole frames inside the 1 s window (the part before the first and after the last bl is left out).',
            'frames': frames}
    json.dump(meta, open(os.path.join(OUT, 'pcprof_frames.json'), 'w'), ensure_ascii=False, indent=1)
    with open(os.path.join(OUT, 'pcprof_bands.csv'), 'w', newline='') as f:
        w = csv.writer(f); keys = [PHASE0[k] for k in (3, 4, 5, 6, 8)]
        w.writerow(['frame', 'band', 'start_us', 'end_us', 'ms'] + ['samples ' + k for k in keys])
        for fr in frames:
            for bd in fr['bands']:
                w.writerow([fr['frame'], bd['band'], bd['start_us'], bd['end_us'], bd['ms']] +
                           [bd['samples'].get(k, 0) for k in keys])
    with open(os.path.join(OUT, 'pcprof_frames.csv'), 'w', newline='') as f:
        w = csv.writer(f); k0 = list(PHASE0.values()); k1 = cats
        w.writerow(['frame', 'start_us', 'end_us', 'ms', 'bands_found'] + ['core0 ' + k for k in k0] + ['core1 ' + k for k in k1])
        for fr in frames:
            w.writerow([fr['frame'], fr['start_us'], fr['end_us'], fr['ms'], fr['bands_found']] +
                       [fr['core0_samples'].get(k, 0) for k in k0] + [fr['core1_samples'].get(k, 0) for k in k1])
    return frames


def consoles():
    runs_ = [('plain', 'console_plain.log'), ('phys_coop', 'console_phys.log'),
             ('phys_dedicated', 'console_phys_dedicated.log'), ('bullet_quick', 'console_quick.log')]
    with open(os.path.join(OUT, 'ft_frames.csv'), 'w', newline='') as f1, \
         open(os.path.join(OUT, 'prof_windows.csv'), 'w', newline='') as f2:
        w1, w2 = csv.writer(f1), csv.writer(f2)
        w1.writerow(['run', 'ft_line', 't_first_s', 't_last_s', 'index', 'ms'])
        w2.writerow(['run', 'window', 'line', 'key', 'value'])
        for run, fn in runs_:
            nft, win = 0, -1
            for l in open(os.path.join(RAW, fn), errors='replace'):
                l = l.strip()
                if l.startswith('FT '):
                    p = l.split()
                    for i, v in enumerate(p[3:]): w1.writerow([run, nft, p[1], p[2], i, int(v) / 100])
                    nft += 1
                elif re.match(r'(PROF|PROF2|MMD_PROF|MMD_PROF2) ', l):
                    tag = l.split()[0]
                    if tag == 'PROF': win += 1
                    for kv in l.split()[1:]:
                        if '=' in kv and kv.split('=')[1]: w2.writerow([run, win, tag] + kv.split('='))


if __name__ == '__main__':
    os.makedirs(OUT, exist_ok=True)
    fr = pcprof('pcprof_phys.txt')
    consoles()
    print('pcprof frames', len(fr), 'bands per frame', sorted({f['bands_found'] for f in fr}))
