# アーキテクチャ

ESP32-S3（2 コア、240 MHz、内部 SRAM 約 300 KB、PSRAM 8 MB）で PMX モデルを VMD モーション・物理演算付きで動かし、
ILI9341（SPI）にバンド単位で描画するプレイヤーです。同じ描画・アニメーションのコードが PC でも動きます。

## レイヤー構成

```
main/
├── core/                    ポータブル層（ESP-IDF に依存しない。PC でもそのままビルド）
│   ├── platform.hpp           MMD_HOT(IRAM配置) / メモリ領域別確保 mem::alloc(Region) / now_us()
│   ├── config_defs.h          設定マクロ（C からも読める部分。-D や variant.h で上書き可）
│   ├── config.hpp             mmd::cfg の constexpr 定数（コードはこちらを参照）
│   ├── math/                  Vec2/Vec3/Vec4, Mat4, frecip/frsqrt（Xtensa の近似命令）
│   ├── model/                 ModelData（レンダラが見るモデルの読み取り専用ビュー）, mmd_types.h, blob.hpp
│   ├── sched/workers.hpp      フォーク・ジョイン（スピンするヘルパーワーカー）
│   ├── anim/                  Scene（モデル + モーション + IK + モーフ + 物理 + カメラ）, runtime.hpp
│   └── render/                Renderer, RasterTri, RenderMesh/TextureSet, FloorPass, band_clear
├── platform/esp32/          デバイスドライバ（ILI9341 SPI）
├── app/esp32/               ESP32 のフロントエンド（Player, BandPresenter, Hud, pcprof）
└── model/                   生成されたモデル（tools/pmx2h.py）とブロブ ID
host/                        PC のフロントエンド（host_main.cpp：PPM 出力・ベンチマーク）とブラウザ版
                             （web_main.cpp + web/index.html）。1 フレームの組み立ては共通の frame.hpp
bench/legacy_host/           リファクタ前の描画系を PC で動かす比較用ハーネス
```

依存の向きは `app → core ← host`、`app → platform` のみです。core は app/platform を知りません。

## クラス構成（継承の見直し）

旧構成で継承が使われていたのは `texturetriangle : public triangle` だけでした。基底クラス `triangle` はフィールド置き場で、
宣言されたメソッド（`draw`, `triangle_set`, `cymin`…）は定義すらなく、派生クラスが別シグネチャで全て隠していました。
仮想関数もなく、多態としての意味がない一方、使わないフィールド（`col`, `isexisting`, `pdz[0]` など）と、
空きフィールドへのフラグの詰め込み（`uvdelta[1][0].y` に「画面内」「キー色なし」）が残っていました。

新構成では継承を使わず、**役割ごとの値型 + 合成** にしています。

| 新 | 役割 | 旧 |
|---|---|---|
| `RasterTri` | 三角形 1 枚の辺ウォーク状態（ESP32 で 84 B、旧 108 B。64 ビットの PC では 88 B / 112 B）。`setup()` / `draw()` / `draw_flat()` | `triangle` + `texturetriangle` |
| `TrianglePool` | 次のバンドに続く三角形の置き場（内部 RAM 優先、両端から確保）と live ミラー | `tri[][]`, `g_tri_live` |
| `Renderer` | 頂点変換、バンド振り分け（計数ソート）、バンド毎の生成・描画、ニアクリップ | `render_core.hpp` の関数群 + グローバル |
| `RenderMesh` | 面の 8 バイト詰め直し、UV 分割頂点の統合（5036→2314 スロット）、テクセル UV | `rc_faces_init`, `rc_uniq_init`, `rc_puv_prepare` |
| `TextureSet` | LCD バイト順・反転済みテクスチャ、半解像度マスク、キー色なし判定 | `rc_tex_prepare`, `rc_half_mask` |
| `FloorPass` | 床（市松・縁・丸影）。テーブルは構築時に 1 回 | `mmd_floor_*` + 遅延初期化の static |
| `Scene` | 生成モデルを include する唯一の翻訳単位。モーション→骨→IK/モーフ→物理→カメラ→スキン行列 | `mmd_glue.hpp`（グローバル + 関数内 static） |
| `Workers` | 任意の関数をもう一方のコアで実行（`run` / `post` + `join`） | `vtaskstate` の enum + switch（仕事ごとに case 追加） |
| `Player` | ESP32 のフレームループ（先行バンド、bl 前倒し、バッファリング） | `main3d()`（約 700 行の関数） |
| `BandPresenter` | 差分矩形（背景スキャン、タイルハッシュ、結合、詰め直し） | `scan_subs` ほか `main3d` 内 |
| `Hud` | fps・時刻・グラフ | `overlay_*` |

### 汎用性と速度の両立のしかた

* **設定は constexpr**：`if constexpr` と非型テンプレートで分岐するので、使わない組み合わせはコードに残りません。
  値は従来通り `-DNAME=値`（`tools/loop_iter.sh` の `VARIANT`）で変えられます。
* **スパンループはテンプレート**：`span<CLIP, KEY>` の 4 通りを `draw()` 内で選択（旧来の lambda 手法を維持）。
  Xtensa では手書き `LOOPGTZ` 版、それ以外は同じ処理の C 版。
* **モデル非依存のレンダラ**：配列サイズはすべて `init()` 時に `ModelData` の個数から確保。
  モデルの静的配列（4 MB）を見るのは `scene.cpp` だけになり、レンダラは別モデルでも再コンパイル不要な構造です
  （アニメーション実行部 `runtime.hpp` は表のサイズを生成ヘッダの `MMD_N*` で決めているため、ここは従来通りコンパイル時）。
* **プラットフォーム境界を 1 か所に**：IRAM 配置・メモリ領域・時刻は `core/platform.hpp` だけ。
  PC 版は同じコアを `std::thread` で 2 ワーカー動作させられ、並列化部分の検証にも使えます。

## 1 フレームの流れ

```
Scene::update(vp)          モーション評価（2分割）→ 骨パス + モーフ（並列）→ 片脚ずつの IK（並列）
                           → 物理（ジョイント島ごとに 2 分割）→ VMD カメラ → スキン行列（2分割）
FloorPass::prepare(vp)     床のホモグラフィ逆行列
Renderer::transform        変換スロットごとに スキン×位置 → 画面座標 + 所属バンド（2分割）
Renderer::bin_count/offsets/scatter   面ごとのバンド（最上頂点のバンド）→ バンド別インデックス
for band:
    clear_z / clear_color  128bit PIE ストア
    draw_continuing        前のバンドから続く三角形（スロットを偶奇で2分割）
    generate               共有カウンタから 8 面ずつ取り、裏面/画面外除去 → ニアクリップ → setup → draw
                           バンド内で終わらない三角形だけプールへコピー
    FloorPass::draw        モデルが描かなかった画素（z==0xFFFF）だけ床を描く（行の偶奇で2分割）
    Hud::draw → BandPresenter::scan/build → lcd_send_rects（DMA）
```

## ESP32 のフレームスケジュール（Player）

旧 `main3d()` で実機計測により詰めたタイミングは、すべて同じ順序で残しています。

* **先行バンド**：バンド n のスキャン直後、コア 1 がバンド n+1 を始めます（そのバッファの DMA 完了を待ち、
  クリアし、続き三角形と新規三角形の自分の分を描く）。その間コア 0 はバンド n の矩形を組み立てて送り、
  次のループで自分の分を描いてから合流します。`Workers::post` で投げて `join` で合流する形になりました。
* **bl 前倒し**：そのフレームが DMA 待ちをした（転送律速）なら、次フレームのアニメーションを最終バンドの前に実行し、
  転送キューが空にならないようにします（`BL_AHEAD_*`）。
* **バッファリング**：`LCD_NBUF` 枚のバンドバッファを回し、各バッファの最後の送信完了（`lcd_done_seq`）を待ってから再利用。
  TALL480 では LCD に送らない下半分のバンドに専用スクラッチ（`LCD_NSCR`）。
* **メモリ配置の順序**：レンダラのフレーム毎配列 → バンドバッファ / Z → 三角形プール（`MEM_TRI_RESERVE` を残して内部 RAM）
  の順に確保します（内部 RAM の断片化対策。旧実装のコメントの経緯を継承）。内部 RAM の内訳と `MEM_LEAN` の共用は [MEMORY.md](MEMORY.md)。

## 並列実行モデル（Workers）

```cpp
Workers w(2);                     // 呼び出し側 = part 0、ヘルパー = part 1
w.run([&](int p){ ... });         // 両方で実行して合流
w.post(job); ...; w.join();       // 非同期（先行バンドなど）
```

ヘルパーはスピン待ち（バンド 1 本が約 1 ms で、RTOS の起床コストの方が高いため旧実装と同じ方針）。
物理など「必ず 2 分割」の処理は `Scene` が `parts()==2` のときだけ並列に、それ以外は 0→1 の順に直列実行します。

2 ワーカーが同じバンドの Z/カラーバッファに書くのは旧実装と同じ（`OMIT_ZBUFFER_CONFLICT`）です。
奥行きが同じ画素はワーカーの進み具合で結果が変わることがあり、PC の 2 ワーカー描画でも数画素の差が出ます。
1 ワーカーなら旧実装と画素単位で一致します（`tools/bench_compare.sh` で検証）。

## メモリ（ESP32-S3、`idf.py size-components` の libmain）

| | 旧 (d11ce94) | 新 |
|---|---|---|
| 静的 DIRAM（.bss + .data + IRAM .text） | 161.3 KB | 120.6 KB |
| うち IRAM コード | 22.5 KB | 12.6 KB |
| libstdc++（iostream 由来） | 5.8 KB DIRAM / 128 KB flash | ほぼ 0 |
| アプリイメージ全体 | 788 KB | 598 KB |

旧実装の静的配列のうち約 30 KB（頂点/面のバンド、ビン、頂点→スロット表）は、新実装では `init()` で内部 RAM から動的確保します。
IRAM が減ったのは、旧実装ではコア別に複製されていた `generate` / `floor_draw` の constprop コピーが 1 つになったためで、
ホット関数（`RasterTri::draw/setup/draw_flat`, `Renderer::generate/transform/bin_*`, `FloorPass::draw`, `BandPresenter::scan`）は
すべて IRAM に載っています。実行時の空き内部 RAM は起動ログの `heap: internal free` で確認できます。
