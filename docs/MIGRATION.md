# 移行表（d11ce94 → refactor/architecture）

## ファイル

| 旧 | 新 |
|---|---|
| `main/3dmain.cpp`（`main3d`, `vTask`, オーバーレイ, 差分矩形, メモリ確保） | `app/esp32/player.cpp`（Player）, `band_presenter.*`, `hud.*` |
| `main/esp32.c`（SPI/LCD, `app_main`） | `platform/esp32/lcd_ili9341.*`（ドライバ）, `app_main` は `player.cpp` |
| `main/render_core.hpp` | `core/render/renderer.*`, `mesh.*` |
| `main/texturepoly.*`, `triangle.hpp` | `core/render/raster.*`（`RasterTri`） |
| `main/mmd_glue.hpp`（床以外） | `core/anim/scene.*`（`Scene`） |
| `main/mmd_glue.hpp`（床） | `core/render/floor.*`（`FloorPass`） |
| `main/mmd_runtime.hpp` | `core/anim/runtime.hpp`（中身は同じ。`Matrix4` → `mmd::Mat4`） |
| `main/fvector{2,3,4}.*`, `matrix4.*` | `core/math/vec.hpp`, `mat4.hpp` |
| `main/fastrecip.hpp` | `core/math/fastmath.hpp` |
| `main/3dconfig.hpp` | `core/config_defs.h`（マクロ）, `core/config.hpp`（constexpr） |
| `main/mmd_types.h`, `mmd_blob.h` | `core/model/mmd_types.h`, `core/model/blob.hpp` |
| `main/model1052.h`, `model_blob_id.h`, `model_blob.bin` | `main/model/` |
| `main/pcprof.h` | `app/esp32/pcprof.h`（コア 1 のタグは `g_core1_tag`） |
| `tools/pc_build.sh` + `../esp32_mmd_src`（リポジトリ外の PC ミラー） | `tools/host_build.sh` + `host/host_main.cpp` |
| `tools/pc_build.sh web`（`PC_WEB`、Emscripten） | `tools/web_build.sh` + `host/web_main.cpp` + `host/web/index.html`（ページとの受け渡し `onFrame` / `waitMs` / `ENV.MMD_START` は同じ） |
| `main/poly.h`, `motion.h`, `texture-*`, `skeletal-animation.hpp`, `quaternion.hpp`, `vdb.h`, `kbhit.c`, `lcd.h` | 削除（旧パス・未使用） |

## 関数・グローバル

| 旧 | 新 |
|---|---|
| `calc_vertices(begin, end)` | `Renderer::transform(pos, skin, part, nparts)` |
| `bin_triangles` / `bin_offsets` / `bin_scatter` | `Renderer::bin_count` / `bin_offsets` / `bin_scatter` |
| `rc_gen_reset(band)` | `Renderer::begin_band(band)` |
| `draw_polygons(split, num, z, c)` | `Renderer::draw_continuing(band, part, nparts, target)` |
| `generate_polygons_and_draw(split, num, z, c)` | `Renderer::generate(band, part, target)` |
| `texturetriangle::triangle_set / draw / draw_flat` | `RasterTri::setup / draw / draw_flat` |
| `rc_faces_init()` | `Renderer::init(model, options)` |
| `mmd_glue_init`, `mmd_frame_update`, `mmd_key`, `g_rt`, `boneworld`, `g_vpos` | `Scene::init`, `Scene::update`, `Scene::key`, `Scene::skin()`, `Scene::positions()` |
| `mmd_floor_prepare` / `mmd_floor_draw` | `FloorPass::prepare(vp, shadow)` / `FloorPass::draw` |
| `clientps[].vtaskstate` + `barrier_sync()` | `Workers::run` / `post` + `join` |
| `initialize_g_draw_buffer`, `fill128` | `clear_z` / `clear_color`（`core/render/band_clear.hpp`） |
| `send_rects`, `spi_keep_inflight`, `g_spi_done_seq`, `spi_queued_seq` | `lcd_send_rects`, `lcd_keep_inflight`, `lcd_done_seq`, `lcd_queued_seq` |
| `mmd_blob_load` | `load_blob()`（player.cpp）→ `Scene::bind_blob` |

## コンソール出力

`PROF` / `PROF2` / `MMD_PROF` / `MMD_PROF2` / `FPS:` の形式は維持（`tools/pcprof.py` が読む）。変更点：

* `floor=` は `MMD_PROF` から `PROF2` に移動（`pcprof.py summary` は両方を読む）
* 常に 0 だった `CHUNK` 行と、毎秒の `FT`（フレーム時間の列挙）行を削除
