#!/usr/bin/env python3
"""data.json for the two-run viewer: the 12/12 trace (profiling/ftrace) and the fix/physics-interp lean5 trace, decoded as recorded."""
import json, os, sys
R = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(R, '../../../tools'))
import ftrace
RUNS = [('1212', '12/12（772009b 系、バッファ 4）', 'profiling/ftrace/trace_raw.log'), ('fix', 'fix/physics-interp lean5（バッファ 5）', 'profiling/physinterp/lean5/trace_raw.log')]
out = []
for key, name, rel in RUNS:
    raw = os.path.join(R, '../../..', rel)
    meta, info, ev = ftrace.load(raw)
    ev = ftrace.unwrap(ev)
    c0all, c1, isr = ev[0], ev[1], ev[2]
    a0 = ev[3] if len(ev) > 3 else []; a1 = ev[4] if len(ev) > 4 else []
    c0 = [e for e in c0all if e[1] not in (15, 16, 17)]
    fs = [t for t, ty, b, aux in c0 if ty == 13]
    T0 = fs[0]; T1 = fs[-1]
    K0 = [[t - T0, c0[i + 1][0] - T0, ty, b] for i, (t, ty, b, _) in enumerate(c0[:-1]) if ty != 13 and t < T1]
    def pairs(e, a, z, keyf=lambda x: x):
        o, op = [], None
        for t, ty, b, aux in e:
            if ty == a: op = (t, b, aux)
            elif ty == z and op: o.append([op[0] - T0, t - T0] + list(keyf(op))); op = None
        return [x for x in o if x[0] < T1 - T0]
    S0 = pairs(c0all, 15, 16, lambda o: (o[2],))          # core 0 asleep: why (0 SPI, 1 animation)
    S1 = pairs(c1, 15, 16, lambda o: (o[2],))             # core 1 helper asleep: 0 SPI, 2 idle
    J1 = pairs(c1, 20, 21, lambda o: (o[2],))             # core 1 jobs: tag
    EW = pairs(c1, 22, 23, lambda o: (o[1],))             # early band: wait for its buffer, band
    AN = pairs(a0, 40, 41, lambda o: ())                  # animation task, core 0
    A1 = pairs(a1, 20, 21, lambda o: ())                  # animation helper jobs, core 1
    TX = pairs(isr, 30, 31, lambda o: (o[1], o[2]))       # SPI transactions: band, bytes
    # buffers (derived: every sent band takes the next buffer of the ring, so band b of traced frame k is buffer
    # (k * bands + b) % nbuf counted from the first traced band; with 4 buffers that is b % 4): in use from the end of its
    # wait (core 0's, or core 1's for an early band) until its last transaction of that send ends
    import bisect
    BI = []
    fsr = [t - T0 for t in fs]
    txs = sorted(TX)
    for k in range(len(fsr) - 1):
        f0, f1 = fsr[k], fsr[k + 1]
        ks = [x for x in K0 if f0 <= x[0] < f1]
        for b in range(meta.get('bands', 8)):
            w = [x for x in ks if x[2] == 8 and x[3] == b]
            q = [x for x in ks if x[2] == 11 and x[3] == b]
            if not w: continue
            use = w[-1][1]
            ew = [x for x in EW if x[2] == b and f0 - 30000 <= x[1] <= use]
            if ew: use = min(use, ew[-1][1])
            if not q: BI.append([k, b, use, None, None, None, (k * meta.get('bands', 8) + b) % meta.get('nbuf', 4)]); continue
            qt = q[-1][0]
            i = bisect.bisect_left(txs, [qt])
            mine = []
            while i < len(txs) and (not mine or txs[i][0] - mine[-1][1] < 5000):
                if txs[i][2] == b: mine.append(txs[i])
                elif mine: break
                i += 1
            BI.append([k, b, use, qt, mine[0][0] if mine else None, mine[-1][1] if mine else None, (k * meta.get('bands', 8) + b) % meta.get('nbuf', 4)])
    out.append({'BI': BI, 'nos': True, 'nbuf': meta.get('nbuf', 4), 'key': key, 'name': name, 'FS': [t - T0 for t in fs], 'K0': K0, 'S0': S0, 'S1': S1, 'J1': J1, 'EW': EW,
                'AN': AN, 'A1': A1, 'TX': TX, 'lost': {k: v['lost'] for k, v in info.items()},
                'src': rel})
json.dump({'runs': out, 'note': 'esp_timer us from each run\'s first traced frame start'}, open(os.path.join(R, 'data.json'), 'w'), separators=(',', ':'))
print({r['key']: (len(r['FS']), len(r['K0']), len(r['TX'])) for r in out}, os.path.getsize(os.path.join(R, 'data.json')))
