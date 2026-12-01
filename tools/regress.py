#!/usr/bin/env python3
"""PC image regression for the shared render path.

  tools/regress.py render OUTDIR [--bin PATH] [-j N]   render the fixed frame set to OUTDIR/t<sec>.png
      PATH: the host build (tools/host_build.sh, default build/host/mmd_host)
  tools/regress.py compare BASE NEW [--sheet out.png]
      per frame: mean abs diff, share of pixels changed by > 24/255, PSNR; exit 1 on a large change

Each frame is its own process started at t, so the physics warmup makes it deterministic. With -j 1 the
output is bit-exact run to run; with -j 2 a few pixels of equal depth may differ (both workers write the
shared band buffer, as on the device).
"""
import argparse, os, subprocess, sys, tempfile, shutil

TIMES = [3, 12, 20, 33, 40, 55, 70, 85]
LARGE_PCT = 1.0      # % of pixels changed by more than 24/255 in any channel
LARGE_PSNR = 30.0    # dB


def render(a):
    os.makedirs(a.out, exist_ok=True)
    for t in TIMES:
        tmp = tempfile.mkdtemp()
        subprocess.run([a.bin, 'render', tmp, str(t), '1', '-j', str(a.j)], stdout=subprocess.DEVNULL,
                       stderr=subprocess.DEVNULL, check=True)
        from PIL import Image
        Image.open(os.path.join(tmp, 'frame_0000.ppm')).save(os.path.join(a.out, 't%02d.png' % t))
        shutil.rmtree(tmp, ignore_errors=True)
    print('rendered', len(TIMES), 'frames to', a.out)


def compare(a):
    import numpy as np
    from PIL import Image
    worst, rows = False, []
    tiles = []
    for t in TIMES:
        A = np.asarray(Image.open(os.path.join(a.base, 't%02d.png' % t)).convert('RGB')).astype(np.int16)
        B = np.asarray(Image.open(os.path.join(a.new, 't%02d.png' % t)).convert('RGB')).astype(np.int16)
        d = np.abs(A - B)
        mad = d.mean()
        pct = 100.0 * (d.max(axis=2) > 24).mean()
        mse = (d.astype(np.float64) ** 2).mean()
        psnr = 99.0 if mse == 0 else 10 * np.log10(255 ** 2 / mse)
        large = pct > LARGE_PCT or psnr < LARGE_PSNR
        worst |= large
        rows.append((t, mad, pct, psnr, large))
        heat = np.clip(d.max(axis=2) * 4, 0, 255).astype(np.uint8)
        tiles.append(np.concatenate([A.astype(np.uint8), B.astype(np.uint8), np.stack([heat] * 3, axis=2)], axis=1))
    print('  t[s]   mean|d|   changed>24   PSNR')
    for t, mad, pct, psnr, large in rows:
        print('  %4d   %7.3f   %8.3f%%   %5.1f dB %s' % (t, mad, pct, psnr, '  <-- LARGE' if large else ''))
    if a.sheet:
        Image.fromarray(np.concatenate(tiles, axis=0)).save(a.sheet)
        print('sheet (base | new | diff x4):', a.sheet)
    print('RESULT:', 'LARGE CHANGE' if worst else 'ok')
    sys.exit(1 if worst else 0)


def main():
    ap = argparse.ArgumentParser()
    sp = ap.add_subparsers(dest='cmd', required=True)
    r = sp.add_parser('render'); r.add_argument('out'); r.add_argument('--bin', default=os.environ.get('MMD_HOST_BIN', 'build/host/mmd_host'))
    r.add_argument('-j', type=int, default=1)
    c = sp.add_parser('compare'); c.add_argument('base'); c.add_argument('new'); c.add_argument('--sheet')
    a = ap.parse_args()
    render(a) if a.cmd == 'render' else compare(a)


if __name__ == '__main__':
    main()
