# ESP32-S3 MMD player (port of elect-gombe/esp32_mmd)

PMX モデルを VMD モーション・IK・モーフ・物理演算付きで動かし、ILI9341 にバンド単位のスキャンラインで描画します。
描画とアニメーションのコード（`main/core/`）は ESP-IDF に依存せず、PC でもそのまま動きます。

- [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md) — レイヤー構成、クラス構成、フレームの流れ、ESP32 のスケジュール、メモリ
- [docs/CONFIG.md](docs/CONFIG.md) — コンパイル時設定の一覧（と廃止した実験スイッチ）
- [docs/PERFORMANCE.md](docs/PERFORMANCE.md) — 性能テストの方法と結果
- [docs/MIGRATION.md](docs/MIGRATION.md) — リファクタ前のファイル・関数がどこへ移ったか
- [docs/TESTING.md](docs/TESTING.md) — テスト、ベンチマーク、CI

## Hardware
- ESP32-S3-DevKitC-1 (N8R8, 8MB octal PSRAM), CPU 240MHz
- ILI9341 320x240 (MSP2807), SPI2, commands / pixels at 40 MHz

| LCD | ESP32 |
|---|---|
| 1 VCC | 5V / 3V3 |
| 2 GND | GND |
| 3 CS | GPIO14 |
| 4 RST | GPIO13 |
| 5 DC | GPIO10 |
| 6 MOSI | GPIO11 |
| 7 SCK | GPIO12 |
| 8 LED | GPIO9 |

BOOT ボタン（GPIO0）でアニメーション速度 1 / 0.5 / 0.2 を切り替えます。
基板の RGB LED（WS2812、DevKitC-1 v1.1 の GPIO38）は起動時に消灯します（`platform/esp32/board_led.c`。v1.0 の基板は `BOARD_LED_GPIOS={48}`）。

## Build (device)
```bash
cd ~/esp/esp-idf && source export.sh
cd <this dir>
idf.py set-target esp32s3      # first time only
tools/mkblob.sh                # model blob from main/model/model1052.h (after regenerating it)
tools/flash_blob.sh PORT       # write the blob to the "model" partition (only when it changed)
idf.py -p PORT flash monitor
```
Console: `PROF bl=… vert=… draw=… gen=… spi=… total=… fps=…`, `PROF2 dmawait=… floor=…`, `MMD_PROF …`, `FPS: …` once a second.

## Build (PC)
```bash
tools/host_build.sh                                  # -> build/host/mmd_host
build/host/mmd_host render OUT 20 30 -j 2            # 30 frames from t=20 s as PPM
build/host/mmd_host bench 0 2000 -j 2                # ms per frame and stage
python3 tools/regress.py render OUT && python3 tools/regress.py compare BASE OUT   # image regression
tools/bench_compare.sh                               # pixel equality + speed vs. the pre-refactor code
```
`DEFS="-DTALL480=1"` などで設定を変えてビルドできます（docs/CONFIG.md）。

## Build (browser)
**▶ ブラウザで再生: https://elect-gombe.github.io/mmd-idf/** ・ **高速化のノート: https://elect-gombe.github.io/mmd-idf/notes/**
（図解アニメーション、しくみの解説、FPS の推移、Web 版での見比べ。ソースは `site/notes/`）
図解アニメーション: https://elect-gombe.github.io/mmd-idf/notes/anim/ （データは `tools/anim_data.cpp` で生成）

同じコア（`main/core/`）を Emscripten で WebAssembly にして、ブラウザで再生します（1 スレッド、1/30 秒刻み）。
```bash
tools/web_build.sh                                   # -> build/web/index.html + mmd_web.js（wasm 埋め込み、約 2 MB）
python3 -m http.server -d build/web 8000             # http://localhost:8000/ を開く
tests/web_test.sh                                    # PC 版（-j 1）と 60 フレーム比べる（数学関数の実装差で数画素まで）
```
ページでは再生・一時停止・1 コマ送り・開始位置・速さ・拡大を切り替えられます。
`tools/site_build.sh` が再生ページとノート（`site/notes/` と、その比較用の 320×480 のビルド）を `build/site` に組み立てます。
CI の `web-build` ジョブが毎回これをビルドして `mmd-web` artifact に残し、
`refactor/architecture` と既定ブランチへの push では `pages` ジョブが上の GitHub Pages に公開します。
`EMXX`（既定 `em++`）、`DEFS` は `tools/host_build.sh` と同じです。

## Model
`tools/pmx2h.py MODEL.pmx main/model/model1052.h --vmd dance.vmd --camera cam.vmd` で変換します
（モデル・モーションの配布元の readme は `model_src/` にあります）。

- モデル：初音ミク＠七葉1052式 物理演算仕様 ver1.031（ピッチングP。元モデル：三次元CG@七葉）
- モーション：WAVEFILE（hino）、カメラ：doramata（Takahiro 改変）
- 楽曲：WAVEFILE（ラマーズP）。音声は含みません

いずれも改変・再配布が許可されています。モーションの商用利用には作者への連絡が必要です。
