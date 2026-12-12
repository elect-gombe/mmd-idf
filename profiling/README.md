# 実機プロファイリングの生データ（解説動画のタイムライン用）

実機は ESP32-S3 N8R8 と ILI9341（240×320、SPI 40 MHz）です。2026-12-07〜08 に
`mmd-work`（実験用 worktree `exp`、`v50fps-gen2-116-g6afc163-dirty`）で測った記録を、そのまま `raw/` に入れてあります。
`derived/` は `tools/extract.py` が `raw/` から作った表です。値をならしたり、補ったりはしていません。

```
python3 profiling/tools/extract.py     # derived/ を作り直す
```

## 結論を先に

| 欲しいもの | あるか | どこ |
|---|---|---|
| フレーム全体の時間（1 フレームずつ） | **ある**（4 構成、各約 90 秒） | `derived/ft_frames.csv`（元は console の `FT` 行） |
| コアごとの処理の開始と終了 | **ある**。ただし**サンプリング**（100 µs ごと、1 秒分、42 フレーム）。時刻を記録したものではない | `derived/pcprof_frames.json` |
| 帯ごとの描画時間 | **時刻を記録したものは無い**。上のサンプリングから、コア 0 の区切り（scan+send）で帯を切り出した推定だけがある（±100 µs） | `derived/pcprof_bands.csv` |
| 帯ごとの DMA 転送待ち | **時刻を記録したものは無い**。コア 0 が「バッファ待ち」の状態にいたサンプル数だけ（1 帯あたりほぼ 0〜1 サンプル） | `pcprof_bands.csv` の `dma wait` 列 |
| DMA の転送そのもの（SPI に流れている時間） | **帯ごとの記録は無い**。60 フレーム平均の `dma=`（送った画素の線上の時間）だけ | `derived/prof_windows.csv` |
| 動画の「毎秒 67〜68 コマ」の計測 | **生データはこのフォルダに無い**（下記） | `docs/PERFORMANCE.md` §3 の表だけ |

**注意：** タイムラインが取れているのは、物理エンジンを `phys_world.cpp` に替え、物理を専用タスクとしてコア 1 で回した構成だけです。
しかもプロファイラ入りのビルドで、約 43 fps でした。動画の 67 fps の構成ではありません。
67 fps の構成の 1 フレームを描くなら、使える実測は次の 2 つだけです。

- フレーム時間（`plain` の FT 行）
- 60 フレーム平均の内訳（`plain` の PROF 行）

帯やコアの開始・終了時刻はありません。

## 計測ごとの構成

各計測を、ビルドの区別と各コアの役目で特定しました。根拠は、各 console ログの ELF SHA256、ビルドスクリプト、`exp/main/CMakeLists.txt` です。

| run（derived での名前） | 生データ | 物理 | コアの分担 | 結果（90 秒前後、全フレーム） |
|---|---|---|---|---|
| `plain` | `fps_plain.txt`, `console_plain.log` | 既定のソルバ（Bullet も `phys_world.cpp` も入れない `build_plain`） | 既定（2 コアで帯を分担） | **14.95 ms（66.9 fps）**、1% low 39.1、6062 フレーム |
| `phys_coop` | `fps_phys.txt`, `console_phys.log` | `phys_world.cpp`（Bullet API の自作物理、`MMD_PHYS=1`） | `MMD_PHYS_COOP=1`（既定）：コア 1 が描画の合間に物理を進める | 19.75 ms（50.6 fps）、1% low 35.2 |
| `phys_dedicated` | `fps_phys_dedicated.txt`, `console_phys_dedicated.log` | 同上 | 物理専用タスク `mmd_phys` をコア 1 に固定（`MMD_PHYS_COOP=0` の経路） | 23.58 ms（42.4 fps）、1% low 33.8 |
| `bullet_quick` | `fps_quick.txt`, `console_quick.log` | Bullet ライブラリ（`MMD_BULLET`） | 物理タスクをコア 1 に固定 | 25.20 ms（39.7 fps） |
| （失敗） | `fps_bullet.txt`（空）, `console_bullet.log` | Bullet | — | 起動のたびに例外でリセット（44 回）。数値なし |
| **タイムライン** | `pcprof_phys.txt`（+ `.timeline.json`, `_report.txt`） | `phys_world.cpp` | 物理はコア 1 の専用タスク（下の注） | 1 秒、42 フレーム、平均 23.1 ms（約 43 fps）。`PCPROF=1 PCPROF_FRAME=0` のビルド |
| 参考 | `pcprof_bullet.txt`（+ `.timeline.json`, `_report.txt`） | Bullet ライブラリ | 物理はコア 1 | `derived` には展開していない |

- `phys_coop` と `phys_dedicated` の対応は推定です。
  - ELF が違う別ビルドです（fac92e85… と 4bd264bb…）。
  - `mmd-work/workers.hpp.bak`（idle フックが入る前の `workers.hpp`）と `console_phys_dedicated.log` は、同じ 19:09 に保存されています。
  - `console_phys.log` は 19:11、`CMakeLists.txt` の既定は `MMD_PHYS_COOP=1` です。
  - ここから「dedicated が先に測った専用タスク版、phys が協調版」と読みました。ログ自体に構成名は出ていません。
- タイムライン（`pcprof_phys.txt`）の取得は 12/08 17:56 で、COOP の切り替えが入ったファイル（19:09 保存）より前です。
  - 1 秒間の PROF 行は 37〜51 fps で、`phys_dedicated` に近い値です。
  - コア 1 では、物理の関数（`mmdbt::`）が描画ジョブのタグと無関係に出ています。
  - このため、専用タスク構成と判断しました。ただし、キャプチャ自体には構成名がありません。
- `mmd-work` にある `pcprof_phys_dedicated.txt` と `pcprof_phys_report_dedicated.txt` は、それぞれ `pcprof_phys.txt` と `pcprof_phys_report.txt` とバイト単位で同じです（md5 63409ed7…）。
  - 別の計測ではないので、ここには入れていません。
  - 12/09 09:42 に `build_prof_phys` は作り直されていますが、そのときのキャプチャは残っていません。

## 動画の「毎秒 67 コマ」はどれか

- 動画では、冒頭が「1フレーム平均 14.7 ms（約 68 fps）」、ナレーションが「毎秒70回近く」、続編が「67.6 fps」と言っています。
  - どれも出どころは `docs/PERFORMANCE.md` §3 の 2026-12-01 の計測です。
  - その計測は、240×320 既定、新版、6537 フレーム、**14.79 ms（67.6 fps）**、1% low 41.6 fps でした。
- **その計測の console ログ（FT 行・PROF 行）は、`mmd-work` にもワークスペースのどこにも見つかりませんでした。** 残っているのは PERFORMANCE.md の表だけです。
  - PROF の内訳（ms/フレーム）は bl 2.40、vert 1.52、draw 1.09、floor 0.58、gen 6.23、spi 1.11、dmawait 1.45 です。
- 生データのある計測でいちばん近いのは `plain`（12/07、66.9 fps、14.95 ms）です。
  - ただし実験用 worktree のビルドで、12/01 の計測と同じビルドではありません。
  - PROF の内訳もほぼ同じです（bl 2.41、vert 1.53、draw 1.10、gen 6.41、spi 1.11、dmawait 1.48、floor 0.59、dma 12.46）。

## ファイルの読み方

### `raw/console_*.log`

- `FT <t first> <t last> <フレーム時間…>`：1 秒ごとに出ます。
  - フレーム時間の単位は **10 µs** です（`2494` は 24.94 ms）。
  - `t` はダンス上の時刻（秒）です。
- `PROF bl= vert= draw= gen= spi= total= fps= dma=`：60 フレームの平均（ms）です。`dma` は送った画素の線上の時間です。
- `PROF2 dmawait= floor=`、`MMD_PROF motion= skel+ik= phys= morph+skin=`、`MMD_PROF2 …` も同じ 60 フレームの窓です。
- 測り方は `raw/scripts/measure_*.sh` → `tools/device_fps.py` です。リセットから約 100 秒、ダンス 1 周分です。

### `raw/pcprof_phys.txt`

- 2 コアそれぞれを 100 µs ごとに 10000 回（1.0 秒）サンプリングしたものです（`tools/pcprof.py capture`）。
- `PCP <core> <index> <tag 2桁hex><PC 8桁hex> …` の形式です。
  - コア 0 の tag は、メインループが自分で書いたフェーズです（`PHASE0`：bl / vert+bin / clear+continuing / gen / floor+hud / scan+send / frame tail / dma wait）。
  - コア 1 の tag は、最後に渡されたジョブです（TRANSFORM / BIN / EARLY / DRAW_CONTINUING / GENERATE / FLOOR / SCAN）。
- `PCPROF T0 15715563 15715558` は、両コアの開始時刻（µs）です。コア 0 はコア 1 より 5 µs 遅れて始まります。

### `derived/pcprof_frames.json`

1 フレームごとに次を入れてあります。`start_us` / `end_us` は 1 秒窓の先頭からの µs です。

- `start_us` / `end_us` / `ms`：コア 0 が bl（モーション・IK・物理・スキン）に入った時刻から、次に入るまでです。窓の最初と最後の途中フレームは除きました。
- `bands`：コア 0 の scan+send の終わりで区切った帯です。
  - 最初の帯は vert+bin の終わりから始まります。
  - 各帯の `samples` は、その間のコア 0 のフェーズごとのサンプル数です。
  - 42 フレーム中 41 フレームで 8 帯（40 行 × 8 = 320 行と一致）です。
  - **frame 29 だけ 7 帯**です。scan+send が 1 サンプルにも当たらなかったためで、帯番号がずれるので使わないでください。
- `core0_phase_runs`：コア 0 のフェーズが続いた区間 `[start_us, end_us, phase]` です。
- `core1_category_runs`：コア 1 の区間です。分類は `tools/pcprof.py` の関数による分類で、**`mmdbt::` / `phys_world.cpp` の関数だけ physics に付け直しています**。
  - 物理は専用タスクで動くので、元の分類では古いジョブタグの描画カテゴリに入ってしまうためです。
- `core1_tag_runs`：コア 1 のジョブタグそのままの区間です。

1 フレームの平均は 23.1 ms です（42 フレーム、範囲 20.8〜27.6 ms）。
例として frame 10（21.8 ms）のサンプル数を挙げます。

- コア 0：bl 18、vert+bin 30、clear+continuing 10、gen 117、floor+hud 22、scan+send 20、frame tail 1
- コア 1：physics 105、wait 84、gen 19、spi (CPU) 5、vert 3、draw 1、floor 1

### 精度について

- 区間の端は ±1 サンプル（100 µs）です。100 µs より短い処理は、写らないか、1 サンプルとして写ります。
- プロファイラの割り込みはコア 0 のサンプルの約 0.6 % です（`pcprof_isr`）。
- このビルドは 67 fps の構成とは物理も違います。帯の時間などの絶対値を、67 fps の絵にそのまま当てはめることはできません。
