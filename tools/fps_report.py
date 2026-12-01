#!/usr/bin/env python3
"""FPS / speed report of the host build against the pre-refactor renderer (for CI and local runs).

  tools/fps_report.py [--frames 1500] [--reps 5] [--summary FILE] [--max-instr-ratio 1.05]

Builds (through tools/bench_compare.sh's layout under build/bench):
  legacy   the d11ce94 renderer (bench/legacy_host)
  new -j1  this tree, one worker
  new -j2  this tree, two workers
For each: the median of REPS runs of FRAMES frames (ms per stage and fps). With valgrind installed it
also counts instructions per frame (callgrind, 150 frames): deterministic, so it is the number CI gates
on (wall-clock fps on shared runners varies by 10-20 %). Exit 1 if new -j1 needs more than
--max-instr-ratio x the legacy instructions.

These are PC numbers: the frame on the ESP32-S3 is ~16.5 ms, not ~0.6 ms. Device fps: tools/device_fps.py.
"""
import argparse, os, re, shutil, statistics, subprocess, sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
W = os.path.join(ROOT, 'build', 'bench')


def sh(cmd, **kw):
    return subprocess.run(cmd, shell=True, check=True, cwd=ROOT, text=True, capture_output=True, **kw).stdout


def build():
    base = os.environ.get('BASE', 'd11ce94')
    os.makedirs(W, exist_ok=True)
    if not os.path.isdir(os.path.join(W, 'base')):
        sh(f'git worktree add -q --detach "{W}/base" {base}')
    sh(f'cd "{W}/base/main" && ${{CXX:-g++}} -O2 -std=c++17 -ffp-contract=off -DMMD_NEW -I. '
       f'"{ROOT}/bench/legacy_host/legacy_host.cpp" texturepoly.cpp matrix4.cpp fvector2.cpp fvector3.cpp -o "{W}/legacy_host"')
    sh(f'tools/host_build.sh "{W}/mmd_host"')


def run(binary, frames, extra=''):
    pin = 'taskset -c 1 ' if shutil.which('taskset') and '-j' not in extra else ''
    out = sh(f'{pin}"{binary}" bench 0 {frames} {extra}')
    m = re.search(r'STAGES (.*)', out)
    return {k: float(v) for k, v in re.findall(r'(\w+)=([\d.]+)', m.group(1))}


def instr(binary, extra=''):
    if not shutil.which('valgrind'):
        return None
    out = os.path.join(W, 'cg.out')
    subprocess.run(f'valgrind --tool=callgrind --callgrind-out-file={out} "{binary}" bench 0 150 {extra}',
                   shell=True, check=True, cwd=ROOT, capture_output=True)
    total = 0
    for l in open(out):
        if l.startswith('summary:') or l.startswith('totals:'):
            total = int(l.split()[1])
    return total / 150 / 1e6   # M instructions per frame (start-up spread over the frames)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--frames', type=int, default=1500)
    ap.add_argument('--reps', type=int, default=5)
    ap.add_argument('--summary', default=os.environ.get('GITHUB_STEP_SUMMARY'))
    ap.add_argument('--max-instr-ratio', type=float, default=1.05)
    a = ap.parse_args()
    build()
    cases = [('legacy (d11ce94)', f'{W}/legacy_host', ''), ('new, 1 worker', f'{W}/mmd_host', ''),
             ('new, 2 workers', f'{W}/mmd_host', '-j 2')]
    rows = []
    for name, b, extra in cases:
        runs = [run(b, a.frames, extra) for _ in range(a.reps)]
        med = {k: statistics.median(r[k] for r in runs) for k in runs[0]}
        rows.append((name, med, instr(b, extra) if extra == '' else None))
    base_ms = rows[0][1]['total']
    lines = ['### Renderer speed on the CI host (PC build, 240x320)', '',
             f'median of {a.reps} runs x {a.frames} frames; Minstr = callgrind instructions per frame (deterministic)', '',
             '| build | fps | total ms | anim | vert | raster | floor | vs legacy | Minstr/frame |',
             '|---|---|---|---|---|---|---|---|---|']
    for name, m, ins in rows:
        lines.append(f"| {name} | {1000 / m['total']:.0f} | {m['total']:.3f} | {m['bl']:.3f} | {m['vert']:.3f} | "
                     f"{m['raster']:.3f} | {m['floor']:.3f} | {base_ms / m['total']:.2f}x | {'%.2f' % ins if ins else '-'} |")
    ok = True
    if rows[0][2] and rows[1][2]:
        ratio = rows[1][2] / rows[0][2]
        ok = ratio <= a.max_instr_ratio
        lines += ['', f"instructions new/legacy: **{ratio:.3f}** (limit {a.max_instr_ratio}) {'ok' if ok else 'REGRESSION'}"]
    lines += ['', 'Device fps (ESP32-S3 + ILI9341) is measured by the `device-fps` job on a self-hosted runner.']
    text = '\n'.join(lines) + '\n'
    print(text)
    if a.summary:
        with open(a.summary, 'a') as f:
            f.write(text)
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
