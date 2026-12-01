#!/usr/bin/env python3
"""Device fps: read the player's console for a while and summarise it.

  tools/device_fps.py --port /dev/cu.usbserial-110 [--seconds 90] [--skip 10] [--min-fps 0] [--summary FILE]
  tools/device_fps.py --log captured.txt ...        (summarise a saved console log instead)

Flash first (idf.py -p PORT flash; the model blob with tools/flash_blob.sh when it changed). The board is
reset through DTR/RTS so the run starts at t=0 of the dance; the first --skip seconds (start-up, physics
warmup) are left out. Reads the lines main/app/esp32/player.cpp prints:
  FPS: <fps> worst=<ms>ms slow=<frames over 33 ms> t=<animation s>     once a second
  FT <t first> <t last> <frame times in 10 us units>                    once a second: avg, 1% low, p99
  PROF bl=.. vert=.. draw=.. gen=.. spi=.. total=.. fps=.. dma=..       every 60 frames
  PROF2 dmawait=.. floor=..
With --loop the capture instead runs from the first frame that leaves the start pose until the dance wraps
(one whole loop, ~94 s; build with MMD_FIXED_DT=(1.f/30.f) in main/variant.h so every run times the same
2817 frames, as the earlier per-commit measurements did). 1% low = 1000 * k / (sum of the slowest k frame
times), k = 1% of the frames. --frames FILE keeps every frame time (ms, one per line).
Exit 1 if the mean fps is below --min-fps (0: no limit).
"""
import argparse, re, statistics, sys, time


def ft_parse(l):
    p = l.split()
    return float(p[1]), float(p[2]), [int(x) / 100.0 for x in p[3:]]


class LoopStop:
    """--loop: True once the FT lines have covered one whole dance loop"""
    def __init__(self):
        self.started, self.last = False, -1.0
    def __call__(self, l):
        if not l.startswith('FT '):
            return False
        ta, tb, _ = ft_parse(l)
        if not self.started:
            if ta < 1.0 and tb > ta:
                self.started, self.last = True, tb
            return False
        if tb < self.last:
            return True
        self.last = tb
        return False


def capture(port, seconds, baud, stop=None):
    import serial  # pyserial (in the ESP-IDF Python environment)
    s = serial.Serial(port, baud, timeout=0.5)
    s.dtr = False; s.rts = True; time.sleep(0.1); s.rts = False   # EN low pulse: reset into the app
    lines, end = [], time.time() + seconds
    buf = b''
    while time.time() < end:
        buf += s.read(4096)
        *done, buf = buf.split(b'\n')
        for l in done:
            t = l.decode('utf-8', 'replace').rstrip()
            lines.append((time.time(), t))
            print(t, file=sys.stderr)
            if stop and stop(t):
                return lines
    return lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port')
    ap.add_argument('--log')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--seconds', type=float, default=90)
    ap.add_argument('--skip', type=float, default=10, help='leading seconds left out')
    ap.add_argument('--min-fps', type=float, default=0)
    ap.add_argument('--summary')
    ap.add_argument('--loop', action='store_true', help='one whole dance loop (see above); --seconds is the timeout')
    ap.add_argument('--frames', help='write every frame time (ms) here')
    ap.add_argument('--skip-ft', type=int, default=0, help='FT lines left out at the start (the earlier real-time runs: 2, with --skip 0)')
    a = ap.parse_args()
    if a.log:
        lines = [(i, l.rstrip()) for i, l in enumerate(open(a.log, errors='replace'))]
        t0, skip_until = 0, None
    else:
        if not a.port:
            ap.error('--port or --log')
        lines = capture(a.port, 150 if a.loop and a.seconds == 90 else a.seconds, a.baud, LoopStop() if a.loop else None)
        t0 = lines[0][0] if lines else 0
        skip_until = None if a.loop else t0 + a.skip
    fps, worst, slow, prof, ft = [], [], 0, [], []
    nft_seen = 0
    loop = LoopStop() if a.loop else None
    for ts, l in lines:
        if loop is not None:   # --loop: only the FT batches of the loop itself
            if l.startswith('FT '):
                if loop(l):
                    break
                if loop.started and ft_parse(l)[0] >= 0 and not (ft_parse(l)[0] < 1.0 and not ft):
                    ft += ft_parse(l)[2]
                continue
            if not loop.started:
                continue
        elif skip_until is not None and ts < skip_until:
            continue
        if l.startswith('FT '):
            nft_seen += 1
            if nft_seen > a.skip_ft:
                ft += ft_parse(l)[2]
            continue
        m = re.match(r'FPS: ([\d.]+) worst=([\d.]+)ms slow=(\d+)', l)
        if m:
            fps.append(float(m.group(1))); worst.append(float(m.group(2))); slow += int(m.group(3))
        elif l.startswith('PROF '):
            prof.append({k: float(v) for k, v in re.findall(r'(\w+)=([\d.]+)', l)})
        elif l.startswith('PROF2 ') and prof:
            prof[-1].update({k: float(v) for k, v in re.findall(r'(\w+)=([\d.]+)', l)})
    if skip_until is None and not a.loop and len(fps) > a.skip:   # saved log: drop the first --skip FPS lines
        fps, worst = fps[int(a.skip):], worst[int(a.skip):]
    if not fps and not ft:
        print('no FPS lines (wrong port / baud, or the board did not start)')
        return 1
    if a.loop and not loop.started:
        print('no loop seen (no FT lines from the start of the dance)')
        return 1
    out = ['### Device fps (ESP32-S3 + ILI9341)', '']
    if fps:
        out += [f'{len(fps)} s measured: mean **{statistics.mean(fps):.1f} fps**, min {min(fps):.1f}, max {max(fps):.1f}; '
                f'worst frame {max(worst):.1f} ms, {slow} frames over 33 ms', '']
    if ft:
        v = sorted(ft); n = len(v); k = max(1, n // 100)
        q = lambda f: v[min(n - 1, int(f * n))]
        out += [f'{n} frames{" (one dance loop)" if a.loop else ""}: avg **{sum(v) / n:.2f} ms ({1000 * n / sum(v):.1f} fps)**, '
                f'**1% low {1000 * k / sum(v[-k:]):.1f} fps**, p50 {q(.5):.2f} / p99 {q(.99):.2f} / max {v[-1]:.2f} ms, '
                f'{sum(1 for x in v if x > 33.33)} frames over 33.3 ms', '']
        if a.frames:
            open(a.frames, 'w').write(''.join('%.2f\n' % x for x in ft))
    if prof:
        keys = [k for k in ('total', 'bl', 'vert', 'draw', 'gen', 'spi', 'dmawait', 'floor', 'dma') if k in prof[0]]
        out += ['| ' + ' | '.join(keys) + ' |', '|' + '---|' * len(keys),
                '| ' + ' | '.join('%.2f' % statistics.mean(p.get(k, 0) for p in prof) for k in keys) + ' |', '',
                'ms per frame (PROF windows of 60 frames; dma = wire time of the sent pixels)']
    text = '\n'.join(out) + '\n'
    print(text)
    if a.summary:
        open(a.summary, 'a').write(text)
    return 1 if a.min_fps and statistics.mean(fps) < a.min_fps else 0


if __name__ == '__main__':
    sys.exit(main())
