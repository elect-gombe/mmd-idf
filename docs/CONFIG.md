# 設定一覧

すべてコンパイル時設定です。`-DNAME=値`、または `main/variant.h`（`tools/loop_iter.sh NAME` の `VARIANT="A=1 B=2"` が書き込む）で上書きします。
コードからは `mmd::cfg::k*`（`core/config.hpp`）として参照され、`if constexpr` で分岐するので、使わない側はバイナリに残りません。

## 画面・バンド（core/config_defs.h）

| 名前 | 既定 | 内容 |
|---|---|---|
| `TALL480` | 0 | 1: 320×480 で描画（LCD は横向き 320×240 で上半分を表示）。下記の既定値も TALL480 用に変わる |
| `DRAW_NLINES` | 40（TALL480: 30） | バンドの行数。画面の高さを割り切れること |
| `LCD_NBUF` | 4 | 転送用バンドバッファの枚数（1 枚描画中、最大 N-1 枚が送信待ち） |
| `LCD_POOL_PACK` | 0 | 1: バンドごとのバッファをやめ、1 つの送信プールにする（`main/app/esp32/send_pool.hpp`）。バンドはプール先頭の全幅の領域（画面幅 × 帯の行数 × 2 B）に描き、送る矩形をその先頭に詰め、次のバンドは詰めた直後から始まる。送信待ちにできる帯の数は、描かれて送られるバイト数で決まる（最大 `LCD_NBUF_MAX`、既定 12） |
| `LCD_POOL_BYTES` | `LCD_NBUF` 枚分 | `LCD_POOL_PACK` のプールの大きさ。0: 内部 RAM の空きが `LCD_POOL_KEEP`（既定: `MEM_TRI_RESERVE` + 三角形プール全体）を下回らない範囲で全部 |
| `LCD_NSCR` | TALL480: 1 | LCD に送らないバンド用のスクラッチバッファ |
| `LCD_ROWS_SENT` | TALL480: 240 | この行より下のバンドは描くが送らない |
| `BL_AHEAD_BAND` / `BL_AHEAD_US` / `BL_AHEAD_PREV_US` | 最終バンド / 6000 / なし | 転送律速時に次フレームのアニメーションを前倒しする位置と閾値 |

## レンダラ（core/config_defs.h）

| 名前 | 既定 | 内容（実機計測の経緯は git 履歴） |
|---|---|---|
| `UNIQ_VERTS` | 1 | UV だけが違う頂点を 1 回だけ変換（5036→2314） |
| `X_INSIDE` | 1 | 画面端から 2px 内側に収まる三角形は行ごとの x クリップを省略 |
| `NOKEY_SPANS` | 1 | 透過色を含まないテクスチャはアルファテストを省略 |
| `TEX_HALF_MASK` | 7 | ビットが立ったテクスチャを 128×128 相当に（UV を半分にし、平均テクスチャを 2×2 タイル）。絵が変わる |
| `RC_GEN_CHUNK` | 8 | 生成ループで共有カウンタから 1 回に取る面数 |
| `MAXPROC_POLYNUM` | 512 | バンドをまたいで続く三角形の最大数（プールのスロット数） |
| `SPAN_ASM` | Xtensa: 1 | 手書き LOOPGTZ のスパンループ |
| `FLOOR_SPAN` | 32 | 床のホモグラフィを厳密に解く間隔（px）。16 で旧来の市松の縁 |

## 内部 RAM の使い回し（core/config_defs.h、docs/MEMORY.md）

| 名前 | 既定 | 内容 |
|---|---|---|
| `MEM_LEAN` | 0 | 1: 下の 2 つを 1 にし、`LCD_MAXTRANS` を 8 に。浮いた内部 RAM で `LCD_NBUF` を 5〜6 にできる。`ANIM_BG` とは併用不可 |
| `PHYS_ROWS_SHARED` | `MEM_LEAN` | 物理の行（26624 B）を実行時状態の外に出し、z バッファと同じ領域に置く |
| `VERT_SCRATCH_SHARED` | `MEM_LEAN` | 頂点 / 面の帯配列（5036 + 4784 B）を z バッファと同じ領域に置く |
| `LCD_MAXTRANS` | 64（`MEM_LEAN`: 8） | 帯バッファ 1 枚あたりの SPI トランザクション数。1 バンドで使うのは最大 2 本 |

## ESP32 アプリ（app/esp32）

| 名前 | 既定 | 内容 |
|---|---|---|
| `MEM_TRI_RESERVE` | 24576 | 三角形プールを内部 RAM に置く際に残す空き（ドライバ用） |
| `VERT_PRELOAD` | 1 | 頂点変換の前に出力配列を D キャッシュへプリロード |
| `RECT_SUB` / `RECT_MERGE_PX` | 20 / 600 | 差分矩形の縦単位、結合を許す余分画素数 |
| `BBOX_DEBUG` | 1 | 送信矩形の左右端に赤い縦線（0 で消える） |
| `FULL_SEND` / `FULL_SEND_ROWS` | なし | 毎バンド全体を送る（パラレルバス向け、スキャンなし） |
| `LCD_CMD_HZ` / `LCD_PX_HZ` | 40 MHz | SPI クロック（コマンド / 画素） |
| `SPI_STATS` | 0 | SPI ISR の時間計測 |
| `PCPROF` | 0 | 2 コアの PC サンプリングプロファイラ（`tools/pcprof.py`） |
| `FTRACE` | 0 | 時刻つきのフレーム記録：コア 0 のフェーズ、コア 1 のジョブ、SPI 転送の開始・終了（`tools/ftrace.py`、`FTRACE_AT_S` から `FTRACE_FRAMES` フレーム） |
| `MMD_FIXED_DT` | 0 | >0 で固定ステップ（物理の決定性確認用） |

## アニメーション（core/anim/runtime.hpp）

| 名前 | 既定 | 内容 |
|---|---|---|
| `MMD_PHYS_HZ` | 60 | 物理の固定ステップ |
| `MMD_SOLVER_ITERS` / `MMD_SPLIT_ITERS` | 10 / 5 | ソルバ反復回数 |
| `MMD_IK_MAXLOOP` | 255 | IK の反復上限 |
| `MMD_MODEL_HEADER` | `"model1052.h"` | 使う生成モデル（main/model/ 内） |
| `MMD_BLOB` | ESP32: 定義 | 大きい配列をフラッシュの model パーティションから読む |

## 廃止した設定

リファクタ前に既定オフ（または常に同じ値）だった実験スイッチは、コードごと削除しました。
必要なら d11ce94 の実装を参照してください。

| 名前 | 理由 |
|---|---|
| `MMD_NEW`（未定義時の旧パス）, `DISABLE_ANIMATION`, `poly.h`/`motion.h`/`skeletal-animation.hpp` | CMake が常に `MMD_NEW` を定義しており、旧パスは使われていなかった |
| `ROW_SLOPES`（`TRI_GRAD` 以外） | 実機で 4.5% 遅く、既定オフ |
| `GEN_NOCOPY=0`, `FLOOR_FAST=0`, `FAST_Z`, `TEX_HALF`（全テクスチャ） | 既定の逆側／実験。`TEX_HALF` は `TEX_HALF_MASK=0xF` で同じ見た目 |
| `OMIT_ZBUFFER_CONFLICT` 以外（ワーカー別 Z バッファ + merge） | ESP32 では常に定義、PC は 1 ワーカーだった |
| `MEM_BUF_PSRAM`, `MEM_TEX_FLASH`, `MEM_MODEL_FLASH`, `MEM_FACES_INTERNAL`, `TRI_BOTH_ENDS=0` | 配置実験。既定値（内部 RAM / PSRAM / 両端確保）に固定 |
| `VERT_PRELOAD=1/3` の旧意味 | 既定（出力配列のプリロード）だけを残し、`VERT_PRELOAD=0` で無効 |
| `PC`, `USE_SDL`, `OUTPUTTERMINAL`, `VISUALDEBUG` | PC 版は `host/` に置き換え |
