#!/usr/bin/env python3
"""Device fps: read the player's console for a while and summarise it.

  tools/device_fps.py --port /dev/cu.usbserial-110 [--seconds 90] [--skip 10] [--min-fps 0] [--summary FILE]
  tools/device_fps.py --log captured.txt ...        (summarise a saved console log instead)

Flash first (idf.py -p PORT flash; the model blob with tools/flash_blob.sh when it changed). The board is
reset through DTR/RTS so the run starts at t=0 of the dance; the first --skip seconds (start-up, physics
warmup) are left out. Reads the lines main/app/esp32/player.cpp prints:
  FPS: <fps> worst=<ms>ms slow=<frames over 33 ms> t=<animation s>     once a second
  PROF bl=.. vert=.. draw=.. gen=.. spi=.. total=.. fps=.. dma=..       every 60 frames
  PROF2 dmawait=.. floor=..
Exit 1 if the mean fps is below --min-fps (0: no limit).
"""
import argparse, re, statistics, sys, time


def capture(port, seconds, baud):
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
    a = ap.parse_args()
    if a.log:
        lines = [(i, l.rstrip()) for i, l in enumerate(open(a.log, errors='replace'))]
        t0, skip_until = 0, None
    else:
        if not a.port:
            ap.error('--port or --log')
        lines = capture(a.port, a.seconds, a.baud)
        t0 = lines[0][0] if lines else 0
        skip_until = t0 + a.skip
    fps, worst, slow, prof = [], [], 0, []
    for ts, l in lines:
        if skip_until is not None and ts < skip_until:
            continue
        m = re.match(r'FPS: ([\d.]+) worst=([\d.]+)ms slow=(\d+)', l)
        if m:
            fps.append(float(m.group(1))); worst.append(float(m.group(2))); slow += int(m.group(3))
        elif l.startswith('PROF '):
            prof.append({k: float(v) for k, v in re.findall(r'(\w+)=([\d.]+)', l)})
        elif l.startswith('PROF2 ') and prof:
            prof[-1].update({k: float(v) for k, v in re.findall(r'(\w+)=([\d.]+)', l)})
    if skip_until is None and len(fps) > a.skip:   # saved log: drop the first --skip FPS lines
        fps, worst = fps[int(a.skip):], worst[int(a.skip):]
    if not fps:
        print('no FPS lines (wrong port / baud, or the board did not start)')
        return 1
    out = ['### Device fps (ESP32-S3 + ILI9341)', '',
           f'{len(fps)} s measured: mean **{statistics.mean(fps):.1f} fps**, min {min(fps):.1f}, max {max(fps):.1f}; '
           f'worst frame {max(worst):.1f} ms, {slow} frames over 33 ms', '']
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
