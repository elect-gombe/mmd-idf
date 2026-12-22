# profiles

Recordings and logs only (no code). Never merge into code branches.
Layout: `profiling/<date>/<what>/`.

## profiling/2026-12-12
- `ftrace/` — 400-frame FTRACE time-axis trace, 4 send buffers, old physics interpolation (opt/gen era). Comparison baseline.

## profiling/2026-12-14
- `physinterp/lean5/` — fix/physics-interp 8a32d76, MEM_LEAN=1 LCD_NBUF=5: 100 s base run (base_*.txt/log) and 400-frame FTRACE trace from anim time 20.0 s (trace_raw.log, decoded frames.json, summary.txt).
- `physinterp/viewer/` — timeline viewer comparing it with 2026-12-12/ftrace (data.json, index.html, build.py).
- `physinterp/physics_steps_split.{py,txt}` — frames split by physics-step count (core1 animation jobs >= 1.0 ms), both traces.
- `send_pool_af50670/{pool96,pool48,lean5}/` — feat/send-pool af50670: 100 s runs + traces. pool96 = MEM_LEAN=1 LCD_NBUF=5 LCD_POOL_PACK=1; pool48 = same with LCD_POOL_BYTES=48000; lean5 = no pool. Includes the failed esp32-target build log.
- `send_pool_75a5637/pool96/` — feat/send-pool 75a5637 (16-byte aligned bands), pool96 re-run.

Per run: build_*.log, flash_*.log, elf_*.sha256, base_console.log (100 s), base_fps.txt, base_frames.txt, trace_raw.log, frames.json, summary.txt, photo*.jpg (camera faced the wall).
- `send_pool_75a5637_hud/` — feat/send-pool 75a5637 + hud_fps30-80.patch (fps graph 30..80, from fix/physics-interp working tree), pool96 settings. first60s_* = first flash + 60 s console; base_* = 100 s run; trace_raw.log / frames.json / summary.txt = 400-frame FTRACE from anim 20.0 s; physics_steps_split.txt; flash_final.log = normal build flashed back for viewing.
- `hud_box_024c92a/` — feat/hud-box 024c92a (HUD in its own z-masked 80x80 box, sends only changed parts), pool96 settings (MEM_LEAN=1 LCD_NBUF=5 LCD_POOL_PACK=1). base_* = 100 s run (photos: camera not facing the LCD), trace_raw.log / frames.json / summary.txt = 400-frame FTRACE from anim 20.0 s, physics_steps_split.txt; flash_final.log = normal build flashed back. saved_*.patch = the uncommitted 30..80 graph diff stashed before checkout.
- `hud_box_024c92a_px80/` — same as hud_box_024c92a but pixel SPI at 80 MHz (variant LCD_PX_HZ=80000000, commands 40 MHz); base_* 100 s + photos, 400-frame trace from anim 20.0 s (covers only 20.0-25.6 s: shorter frames), final_* = 40 MHz build flashed back.

## 2026-12-22 tiny-gpu (simulation, not the board)

`profiling/2026-12-22/tiny-gpu/` — elect-gombe/tiny-gpu branch speed 50b5645, Verilator, 63 MHz time scale. Open the .json.gz in https://ui.perfetto.dev.
- `vertex`, `setup400`: whole kernels; `mmd_setup_60k`: first 60,000 cycles of the MMD setup kernel.
- `mmd_render_frame`: the whole MMD render without the warps; `mmd_render_band1`, `mmd_render_band11`: 20,000 cycles of a light and of the heaviest band with every instruction.
- `summary_*.txt`: cycle breakdowns over the whole runs (mmds = MMD setup, mmdr = MMD render). Explained in tiny-gpu docs/speed.md §18.
