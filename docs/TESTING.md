# テストとベンチマーク

すべて PC（Linux / macOS、g++ または clang++、Python 3 + numpy + Pillow）で動きます。

```sh
tests/run_tests.sh            # 全部（数分）
QUICK=1 tests/run_tests.sh    # 単体 + パイプラインテストだけ（数秒）
```

## tests/run_tests.sh の内容

| 段 | 何を確かめるか |
|---|---|
| 単体 + パイプライン（`tests/unit_tests.cpp`） | 下の表 |
| AddressSanitizer + UBSan | 範囲外アクセス、未定義動作（float→int の範囲外変換は Xtensa の飽和動作に任せているので除外。起動時に一度だけ確保する領域は解放しない設計なのでリーク検出は無効） |
| ThreadSanitizer（2 ワーカー） | ワーカーの受け渡しの競合。バンドバッファへの同時書き込み（`span<>`、仕様・下記）以外の報告が 1 件でもあれば失敗 |
| 設定バリエーション | `TALL480`、`DRAW_NLINES=20/80`、`TEX_HALF_MASK=0`、最適化スイッチ全オフ、`RC_GEN_CHUNK=1`+小さいプールがビルドでき、動くこと |
| 画像回帰 | 絵を変えないはずの設定（最適化スイッチ全オフ、バンド高さ違い、チャンク・プール違い）と 2 ワーカーが、既定の画像と `tools/regress.py` の閾値内（変化画素 1% 未満かつ PSNR 30 dB 以上）で一致 |
| 旧実装との比較（`tools/bench_compare.sh`） | d11ce94 の描画系と 600 フレームがバイト単位で一致し、速度が同等 |
| Web 版（`tests/web_test.sh`、em++ と node があるときだけ） | ブラウザ版（`tools/web_build.sh`）を node で動かし、PC 版（1 ワーカー）と同じ開始時刻から 60 フレーム比較。数学関数（`sinf`・`atan2f`・`powf` など）は Emscripten の libm になるため数画素の差は出る（macOS で 1 フレーム最大 11 画素 / 76,800）。1 フレームでも 64 画素を超えたら失敗 |

### tests/unit_tests.cpp

| グループ | 内容 |
|---|---|
| workers | 1〜3 ワーカーで 2 万回の `run` の合計、`post`/`join` 後に全ワーカーの書き込みが見えること、`stop` |
| math | 単位行列との積、平行移動、透視投影の係数、`look_at` で視点が原点に移ること |
| raster | 大きな三角形の塗り画素数 ≒ 面積、Z テスト（奥は描かれず手前は上書き）、キー色テクセルは色も Z も書かない、画面外 4 方向・画面を覆う巨大三角形・点・1 行・1 列・画面より横長でバンドの外（ガード行）に書かない、`draw_flat` |
| pipeline | 1 ワーカーで同じ開始時刻から 2 回描いた 20 フレームのハッシュが一致。2 ワーカーでダンス全編 + ループ（2900 フレーム）を通し、プールがあふれない・最終バンド後に生きた三角形が残らない・モデルが常に画面内・ループで時刻が戻る |

## 見つかった問題（このテストで修正済み）

* `Workers::helper_loop` が開始時に「最後に投げられた仕事」を既読扱いしていたため、ヘルパーより先に仕事を投げると
  永久に待つ競合があった（ESP32 はヘルパーを先に起動するので顕在化していなかった）。「最後に終わった仕事」から始めるよう修正。
* 床の市松座標（16.16 固定小数）が地平線付近で符号付きオーバーフロー（未定義動作、旧実装から）。
  符号なしの折り返し演算にした（出力ビットは同じ）。
* 骨パス完了フラグ（`g_skel_pass_done`、反対側の IK がその骨を読む合図）が `volatile` だけで、メモリ順序の保証がなかった
  （旧実装から。TSan が IK の `world1` で 30 件報告）。release / acquire の原子操作にした。

## 2 ワーカー時の既知の差

2 つのワーカー（実機では 2 コア）は同じバンドの Z / カラーバッファに同期なしで書きます（旧実装の `OMIT_ZBUFFER_CONFLICT` と同じ設計。
ロックや 2 枚の Z バッファの合成より速い）。そのため奥行きが同じ画素はどちらが後に書くかで色が変わり、
TSan はこれをデータ競合として報告します。画像回帰はこの差を許容する閾値で比べています。

## ベンチマーク

| コマンド | 内容 |
|---|---|
| `build/host/mmd_host bench START FRAMES [-j N]` | フレーム全体の工程別時間（`tools/host_build.sh`） |
| `tools/bench_compare.sh [FRAMES] [REPS]` | 旧実装との画像一致 + 工程別時間の交互計測 |
| `build/micro_bench [FRAMES] [REPS]` | 部品ごとの最良値（ns/頂点、ns/面、ns/三角形など）。`tools/host_build.sh` と同じソースで `bench/micro_bench.cpp` をビルド（`tests/run_tests.sh` の最後の段） |
| `valgrind --tool=callgrind build/host/mmd_host bench 0 150` | 命令数（時間より再現性が高い。関数別の比較に） |
| `tools/device_fps.py --port PORT [--seconds 100 --skip 0 --skip-ft 2 \| --loop]` | 実機：FT 行（1 フレームごとの時間）から平均・1% low・p99、PROF の内訳。`--loop` は `MMD_FIXED_DT` のビルドでダンス 1 周ちょうど |
| `PCPROF=1` のビルド + `tools/pcprof.py capture / analyze / timeline` | 実機：2 コアの PC サンプリング（既定は 20 秒時点の 1 フレームを 20 µs ごと、`PCPROF_FRAME=0` で 1 秒を 100 µs ごと）。`timeline` の JSON はノートの「2コアのプロファイル」（`site/notes/profile/`）がそのまま読む |
| `tools/loop_iter.sh NAME [BASE]` | 実機：PC 回帰 + ビルド/書き込み + PROF とプロファイル（手元の基板が必要） |

結果は [PERFORMANCE.md](PERFORMANCE.md)。

## CI（.github/workflows/ci.yml）

| ジョブ | いつ | 内容 |
|---|---|---|
| `host-tests` | push / PR | `tests/run_tests.sh` 一式 → `tools/fps_report.py`（PC 版の fps を旧実装・1/2 ワーカーで比較し、ジョブの Summary に表を出す。Valgrind の命令数/フレームが旧実装の 1.05 倍を超えたら失敗）。回帰画像とログを artifact に |
| `esp32-build` | push / PR | `espressif/idf:v5.5.1` で既定・`TALL480+FULL_SEND`・`PCPROF+SPI_STATS` をビルド。自前ソースの警告で失敗、サイズを Summary に、既定のファームウェアを artifact に |
| `web-build` | push / PR | Emscripten（`mymindstorm/setup-emsdk`）で `tests/web_test.sh`。`tools/site_build.sh` で再生ページ + ノート（`build/site`）を組み立て、artifact `mmd-web` に |
| `pages` | `refactor/architecture` と既定ブランチへの push | `mmd-web` を GitHub Pages（https://elect-gombe.github.io/mmd-idf/）に公開 |
| `device-fps` | 手動（Actions → CI → Run workflow で `device` にチェック） | 基板をつないだセルフホストランナーでビルド・書き込みし、`tools/device_fps.py` で実機 fps（平均・最小・最悪フレーム・PROF の内訳）を Summary に |

PC の fps は CI ランナーの混み具合で 10〜20% 揺れるので、合否は命令数（決定的）で判定し、fps は参考値として表示します。

### 実機 fps ジョブの準備（1 回だけ）

1. 基板をつなぐ Mac / PC に GitHub のセルフホストランナーを入れ、ラベル `esp32s3` を付ける
   （リポジトリの Settings → Actions → Runners → New self-hosted runner）
2. そのマシンに ESP-IDF v5.5 を入れる（既定の場所は `~/esp/esp-idf`。違う場合はリポジトリ変数 `IDF_EXPORT` に export.sh のパス）
3. リポジトリ変数 `ESP32_PORT` にシリアルポート（例 `/dev/cu.usbserial-110`）
4. モデルブロブが未書き込みなら、初回だけ `flash_blob` にもチェック

手元で同じことをするなら：

```sh
idf.py -p PORT flash && python tools/device_fps.py --port PORT --seconds 90
```
