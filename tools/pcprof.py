#!/usr/bin/env python3
"""Dual-core PC sampling profile for the ESP32-S3 build (see main/pcprof.h).

  tools/pcprof.py capture [--port /dev/cu.usbserial-110] [--out pcprof_raw.txt]
      resets the board, waits for the PCPROF dump and saves it
  tools/pcprof.py analyze pcprof_raw.txt [--elf build/mmd_idf.elf] [--top 25]
      symbolizes with addr2line (inline chains) and prints per-core / per-phase hot spots
"""
import argparse, collections, glob, os, re, shutil, subprocess, sys, time

# core 0: PC_PHASE() in app/esp32/player.cpp; core 1: g_core1_tag, the last job Player handed to the helper
# (core 1 also runs Scene's jobs during animation without a tag of their own: classify() goes by function)
PHASE0 = {0: 'other', 1: 'bl(motion/IK/phys/skin)', 2: 'vert+bin', 3: 'clear+continuing', 4: 'gen',
          5: 'floor+hud', 6: 'scan+send', 7: 'frame tail', 8: 'dma wait (buffer reuse)'}
PHASE1 = {0: 'none yet', 1: 'TRANSFORM', 2: 'BIN', 3: 'EARLY(next band)', 4: 'DRAW_CONTINUING', 5: 'GENERATE',
          6: 'FLOOR', 7: 'SCAN'}


def capture(a):
    import serial
    s = serial.Serial(a.port, 115200, timeout=0.5)
    s.setDTR(False); s.setRTS(True); time.sleep(0.1); s.setRTS(False)   # reset
    lines, started, t_end = [], False, time.time() + a.timeout
    buf = b''
    while time.time() < t_end:
        buf += s.read(65536)
        *done, buf = buf.split(b'\n')
        for raw in done:
            l = raw.decode('ascii', 'replace').strip()
            if l.startswith('PCPROF:'): print(l)
            if l.startswith('PCPROF BEGIN'): started = True; print(l, '... receiving')
            if started or l.startswith(('PROF ', 'PROF2 ', 'MMD_PROF', 'FRECIP', 'heap', 'stage buf', 'MEM ', 'textures', 'model data')): lines.append(l)
            if l.startswith('PCPROF END'):
                open(a.out, 'w').write('\n'.join(lines) + '\n')
                print('saved', a.out, len(lines), 'lines')
                return
    sys.exit('timeout: no complete PCPROF dump (started=%s)' % started)


def find_addr2line():
    p = shutil.which('xtensa-esp32s3-elf-addr2line')
    if p: return p
    c = sorted(glob.glob(os.path.expanduser('~/.espressif/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin/xtensa-esp32s3-elf-addr2line')))
    if c: return c[-1]
    sys.exit('xtensa-esp32s3-elf-addr2line not found (source esp-idf/export.sh)')


def symbolize(elf, addrs):
    """addr -> list of (function, file:line), innermost first"""
    out = subprocess.run([find_addr2line(), '-e', elf, '-a', '-f', '-i', '-C'],
                         input='\n'.join('0x%08x' % x for x in addrs), capture_output=True, text=True).stdout.splitlines()
    res, cur, i = {}, None, 0
    while i < len(out):
        l = out[i]
        if re.fullmatch(r'0x[0-9a-f]{8}', l):
            cur = int(l, 16); res[cur] = []; i += 1; continue
        fn = l; loc = out[i + 1] if i + 1 < len(out) else '??:0'
        loc = re.sub(r' \(discriminator \d+\)', '', loc)
        loc = os.path.basename(loc.split(':')[0]) + ':' + loc.split(':')[-1] if ':' in loc else loc
        res[cur].append((fn, loc)); i += 2
    return res


def rom_symbols():
    """ESP32-S3 ROM functions from esp-idf's linker scripts (addr2line knows nothing about ROM)"""
    idf = os.environ.get('IDF_PATH', os.path.expanduser('~/esp/esp-idf'))
    syms = {}
    for f in glob.glob(os.path.join(idf, 'components/esp_rom/esp32s3/ld/esp32s3.rom*.ld')):
        for m in re.finditer(r'^\s*(?:PROVIDE\s*\(\s*)?(\w+)\s*=\s*(0x[0-9a-fA-F]+)\s*\)?\s*;', open(f).read(), re.M):
            syms.setdefault(int(m[2], 16), m[1])
    return sorted(syms.items())


def rom_lookup(table, pc):
    import bisect
    i = bisect.bisect_right(table, (pc, '\uffff')) - 1
    if i >= 0 and pc - table[i][0] < 12:          # libgcc/libc entries are 12-byte jump slots
        return 'ROM:' + table[i][1]
    if 0x40056000 <= pc < 0x40057000:              # bodies behind the slots (__divsf3 lands here)
        return 'ROM@%08x[libgcc body: __divsf3?]' % (pc & ~0xff)
    return 'ROM@%08x' % (pc & ~0xff)


def short(fn, n=60):
    fn = re.sub(r'\(.*\)', '()', fn)
    return fn if len(fn) <= n else fn[:n - 3] + '...'


def analyze(a):
    samples = {0: [], 1: []}
    n = period = 0
    for l in open(a.raw):
        if l.startswith('PCPROF BEGIN'):
            m = re.search(r'n=(\d+) period_us=(\d+)', l); n, period = int(m[1]), int(m[2])
        elif l.startswith('PCP '):
            f = l.split(); c = int(f[1])
            for w in f[3:]: samples[c].append((int(w[:2], 16), int(w[2:], 16)))
    addrs = sorted({pc for c in samples for _, pc in samples[c]})
    sym = symbolize(a.elf, addrs)
    rom = rom_symbols()
    for pc in addrs:
        if not sym.get(pc) or sym[pc][0][0] == '??':
            r = rom_lookup(rom, pc) if 0x40000000 <= pc < 0x40060000 else None
            if r: sym[pc] = [(r, 'rom:0')]
    print('samples: core0=%d core1=%d, period %d us (%.1f s)\n' % (len(samples[0]), len(samples[1]), period, n * period / 1e6))
    for c, names in ((0, PHASE0), (1, PHASE1)):
        S = samples[c]; tot = len(S)
        if not tot: continue
        print('=' * 100)
        print('CORE %d   %d samples' % (c, tot))
        ph = collections.Counter(t for t, _ in S)
        print('\n  by %s:' % ('main-loop phase' if c == 0 else 'helper job tag'))
        for t, k in ph.most_common():
            print('    %5.1f%%  %6d  %s' % (100 * k / tot, k, names.get(t, '?%d' % t)))
        inner = collections.Counter(); outer = collections.Counter(); line = collections.Counter()
        byphase = collections.defaultdict(collections.Counter)
        for t, pc in S:
            ch = sym.get(pc) or [('??', '??:0')]
            fi = short(ch[0][0]); fo = short(ch[-1][0])
            inner[fi] += 1; outer[fo] += 1; line[(fi, ch[0][1])] += 1; byphase[t][fi] += 1
        print('\n  top functions (innermost, after inlining):')
        for f, k in inner.most_common(a.top):
            print('    %5.1f%%  %6d  %s' % (100 * k / tot, k, f))
        print('\n  top containing (non-inlined) functions:')
        for f, k in outer.most_common(a.top // 2):
            print('    %5.1f%%  %6d  %s' % (100 * k / tot, k, f))
        print('\n  top source lines:')
        for (f, loc), k in line.most_common(a.top):
            print('    %5.1f%%  %6d  %-28s %s' % (100 * k / tot, k, loc, f))
        print('\n  per phase, top 5:')
        for t, _ in ph.most_common():
            sub = byphase[t]; st = sum(sub.values())
            print('    [%s] %.1f%%' % (names.get(t, '?%d' % t), 100 * st / tot))
            for f, k in sub.most_common(5):
                print('        %5.1f%% of phase  %s' % (100 * k / st, f))
        print()


CATS = ['physics', 'motion/IK/skin', 'vert', 'draw', 'gen', 'floor', 'merge/overlay',
        'spi (CPU)', 'spi wait', 'wait', 'other']
PHYS_FN = ('step_part', 'apply_row', 'add_row', 'physics', 'capsule', 'set_split', 'body_from_bone', 'm3v')


ANIM_FN = ('Scene::', 'mmdrt::', 'Runtime', 'par_', 'demo_morphs', 'update_skeleton', 'apply_morphs', 'solve_ik',
           'write_skin', 'eval_', 'camera')
WAIT_FN = ('helper_loop', 'Workers::join', 'Workers::relax', 'esp_cpu_wait_for_intr', 'vTask', 'prvIdleTask')
SPIW_FN = ('lcd_keep_inflight', 'lcd_wait', 'spi_device_get_trans_result', 'xQueueReceive')


def classify(core, tag, inner, outer):
    either = lambda keys: any(k in inner or k in outer for k in keys)
    if core == 0 and (tag == 8 or any(k in inner for k in SPIW_FN)): return 'spi wait'   # incl. sleeping in the driver
    if any(k in inner for k in WAIT_FN): return 'wait'
    if core == 1:
        if either(PHYS_FN): return 'physics'
        if either(ANIM_FN): return 'motion/IK/skin'
        if tag == 3:   # next band started early: clear, continuing triangles, then generate
            return 'draw' if either(('clear_', 'draw_continuing', 'fill128')) else 'gen'
        return {1: 'vert', 2: 'vert', 4: 'draw', 5: 'gen', 6: 'floor', 7: 'spi (CPU)'}.get(tag, 'other')
    if tag == 1: return 'physics' if either(PHYS_FN) else 'motion/IK/skin'
    if tag == 5: return 'floor' if 'floor' in inner.lower() or 'floor' in outer.lower() or 'Floor' in outer else 'merge/overlay'
    return {2: 'vert', 3: 'draw', 4: 'gen', 6: 'spi (CPU)'}.get(tag, 'other')


def timeline(a):
    import json
    samples = {0: [], 1: []}; t0 = [0, 0]; period = 0; frame = None
    for l in open(a.raw):
        if l.startswith('PCPROF FRAME'):
            f = l.split(); frame = (int(f[2]), int(f[3]), int(f[4].split('=')[1]))
        if l.startswith('PCPROF BEGIN'): period = int(re.search(r'period_us=(\d+)', l)[1])
        elif l.startswith('PCPROF T0'): t0 = [int(x) for x in l.split()[2:4]]
        elif l.startswith('PCP '):
            f = l.split(); c = int(f[1])
            for w in f[3:]: samples[c].append((int(w[:2], 16), int(w[2:], 16)))
    addrs = sorted({pc for c in samples for _, pc in samples[c]})
    sym = symbolize(a.elf, addrs); rom = rom_symbols()
    for pc in addrs:
        if not sym.get(pc) or sym[pc][0][0] == '??':
            r = rom_lookup(rom, pc) if 0x40000000 <= pc < 0x40060000 else None
            if r: sym[pc] = [(r, 'rom:0')]
    funcs, fidx = [], {}
    base = frame[0] if frame else min(t0)
    out = {'period_us': period, 'cats': CATS, 'funcs': funcs, 'cores': []}
    if frame: out['frame'] = {'start_us': 0, 'end_us': frame[1] - base, 'prev_us': frame[2]}
    for c in (0, 1):
        cats, fns = [], []
        for tag, pc in samples[c]:
            ch = sym.get(pc) or [('??', '??:0')]
            inner, outer = short(ch[0][0]), short(ch[-1][0])
            key = inner + '  ' + ch[0][1]
            if key not in fidx: fidx[key] = len(funcs); funcs.append(key)
            cats.append(CATS.index(classify(c, tag, inner, outer))); fns.append(fidx[key])
        out['cores'].append({'t0_us': t0[c] - base, 'cat': cats, 'fn': fns,
                             'phase': [t for t, _ in samples[c]] if c == 0 else None})
    json.dump(out, open(a.out, 'w'), separators=(',', ':'))
    for c in (0, 1):
        cnt = collections.Counter(out['cores'][c]['cat']); n = len(out['cores'][c]['cat'])
        print('core%d: ' % c + '  '.join('%s %.1f%%' % (CATS[k], 100 * v / n) for k, v in sorted(cnt.items())))
    print('saved', a.out)


def summary_of(raw, elf):
    """normal-run timings (PROF lines before the capture, first window skipped) + the captured frame"""
    import statistics as st
    prof, mmd = [], []
    for l in open(raw):
        if l.startswith('PROF2 '):
            if prof: prof[-1].update({k: float(v) for k, v in re.findall(r'(\w+)=([\d.]+)', l)})
        elif l.startswith('PROF '):
            prof.append({k: float(v) for k, v in re.findall(r'(\w+)=([\d.]+)', l)})
        elif l.startswith('MMD_PROF'):
            mmd.append({k: float(v) for k, v in re.findall(r'([\w+]+)=([\d.]+)', l)})
    prof, mmd = prof[1:], mmd[1:]
    out = {'windows': len(prof)}
    for k in ('total', 'bl', 'vert', 'draw', 'gen', 'spi', 'dma', 'dmawait'):
        v = [p[k] for p in prof if k in p]
        out[k] = st.mean(v) if v else None
    out['fps'] = 1000.0 / out['total'] if prof else None
    out['fps_min'] = min(p['fps'] for p in prof) if prof else None
    out['fps_max'] = max(p['fps'] for p in prof) if prof else None
    for k in ('phys', 'floor', 'motion', 'morph+skin', 'skel+ik'):
        v = [m[k] for m in mmd if k in m] or [p[k] for p in prof if k in p]   # floor: PROF2 since the refactor
        out[k] = st.mean(v) if v else None
    # captured frame by category
    class A: pass
    a = A(); a.raw = raw; a.elf = elf; a.out = raw + '.timeline.json'
    import contextlib, io
    with contextlib.redirect_stdout(io.StringIO()):
        timeline(a)
    import json
    d = json.load(open(a.out))
    out['frame_ms'] = d['frame']['end_us'] / 1000 if 'frame' in d else None
    out['frame_prev_ms'] = d['frame']['prev_us'] / 1000 if 'frame' in d else None
    for c in (0, 1):
        cnt = collections.Counter(d['cores'][c]['cat'])
        out['core%d' % c] = {d['cats'][k]: v * d['period_us'] / 1000 for k, v in cnt.items()}
    return out, a.out


def summary(a):
    import json
    out, tl = summary_of(a.raw, a.elf)
    json.dump(out, open(a.out, 'w'), indent=1)
    print(json.dumps(out, indent=1, ensure_ascii=False)); print('timeline:', tl, '\nsummary:', a.out)


def diff(a):
    import json
    A, B = json.load(open(a.a)), json.load(open(a.b))
    print('%-22s %10s %10s %9s' % ('', 'before', 'after', 'change'))
    for k in ('fps', 'total', 'bl', 'vert', 'draw', 'gen', 'spi', 'dma', 'dmawait', 'phys', 'floor', 'frame_prev_ms'):
        x, y = A.get(k), B.get(k)
        if x is None or y is None: continue
        print('%-22s %10.2f %10.2f %+8.1f%%' % (k, x, y, 100 * (y / x - 1) if x else 0))
    for c in (0, 1):
        ka = A['core%d' % c]; kb = B['core%d' % c]
        print('core%d (captured frame, ms):' % c)
        for k in sorted(set(ka) | set(kb), key=lambda k: -(ka.get(k, 0) + kb.get(k, 0))):
            print('   %-18s %8.2f %8.2f %+8.2f' % (k, ka.get(k, 0), kb.get(k, 0), kb.get(k, 0) - ka.get(k, 0)))


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest='cmd', required=True)
    c = sp.add_parser('capture'); c.add_argument('--port', default='/dev/cu.usbserial-110')
    c.add_argument('--out', default='pcprof_raw.txt'); c.add_argument('--timeout', type=float, default=90)
    z = sp.add_parser('analyze'); z.add_argument('raw'); z.add_argument('--elf', default='build/mmd_idf.elf')
    z.add_argument('--top', type=int, default=25)
    t = sp.add_parser('timeline'); t.add_argument('raw'); t.add_argument('--elf', default='build/mmd_idf.elf')
    t.add_argument('--out', default='timeline.json')
    m = sp.add_parser('summary'); m.add_argument('raw'); m.add_argument('--elf', default='build/mmd_idf.elf')
    m.add_argument('--out', default='summary.json')
    df = sp.add_parser('diff'); df.add_argument('a'); df.add_argument('b')
    a = ap.parse_args()
    {'capture': capture, 'analyze': analyze, 'timeline': timeline, 'summary': summary, 'diff': diff}[a.cmd](a)


if __name__ == '__main__':
    main()
