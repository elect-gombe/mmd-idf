/* The narration, shared by narrated.html and tools/anim_video. One entry per sentence: scene (1-based, as on
   index.html), the stretch of that scene shown while it is spoken, the sentence, and optionally min (seconds)
   stepped (keys without interpolation)
   and terms ([short, what it stands for, in Japanese]). readings: how the voice should say what is written. pace: how fast
   the whole goes (voice, pauses and pictures). JSON after "=". */
window.NARRATION =
{
 "pace": 1.25, "cutScenes": [],
 "readings": [["辺の傾き","へんの傾き"],["MMD","エムエムディー"],["FK","エフケー"],["CCD","シーシーディー"],["IK","アイケー"],["DMA","ディーエムエー"],["CPU","シーピーユー"],["3D","スリーディー"],["Zバッファ","ゼットバッファ"],["奥行き Z","奥行きゼット"],["ESP32","イーエスピーサンジュウニ"],["GPU","ジーピーユー"]],
 "cues": [
  {"scene":1,"from":0,"to":9.8,"min":8,"text":"GPU のない、3ドルほどのマイコン ESP32 で 3D アニメーションを動かすには、どうすればいいのだ？","terms":[["GPU","Graphics Processing Unit","3D を描く専用の回路"]]},
  {"scene":1,"from":9.8,"to":14.6,"min":4,"text":"まずは骨格の計算から。"},
  {"scene":2,"from":0,"to":6.5,"stepped":true,"min":6,"text":"ポーズにキーフレームをつけるのだ。でも、そのままだとカクカクなのだ。"},
  {"scene":2,"from":1.2,"to":11,"min":6,"text":"そこで、ベジェ曲線でなめらかに補間するのだ。","terms":[["ベジェ曲線","Bézier curve","制御点で形を決める曲線"]]},
  {"scene":3,"from":0,"to":6.8,"text":"骨格は、親から順に位置を計算していくのだ。これを FK、フォワードキネマティクスと呼ぶのだ。","terms":[["FK","Forward Kinematics","順運動学"]]},
  {"scene":3,"from":6.8,"to":12.4,"min":5,"text":"でも FK だけで足を狙った場所に置くには、ももとひざの角度を何度も合わせ直すことになって、大変なのだ。"},
  {"scene":4,"from":0,"to":8.75,"text":"そこで CCD 法の IK、インバースキネマティクスを使うのだ。ひざ、ももの順に少しずつ回して、目標に近づけるのだ。","terms":[["IK","Inverse Kinematics","逆運動学"],["CCD","Cyclic Coordinate Descent","1関節ずつ回して近づける方法"]]},
  {"scene":4,"from":8.8,"to":18,"text":"これで目標を動かすだけで、足も簡単にアニメーションできるのだ。","min":6},
  {"scene":5,"from":0,"to":8,"text":"髪やスカートに物理エンジンを加えれば、骨格の完成なのだ。","min":6},
  {"scene":6,"from":0,"to":4.85,"text":"こうして決まったポーズは、骨ごとに、回転と移動をまとめた行列で表すのだ。"},
  {"scene":6,"from":4.9,"to":9.8,"text":"関節のまわりの頂点には、2本の骨の行列を混ぜて使うのだ。"},
  {"scene":6,"from":9.8,"to":15.4,"min":7,"text":"混ぜないと、関節が破綻するのだ。混ぜた行列は、あらかじめ計算しておくのだ。"},
  {"scene":7,"from":0,"to":8,"min":5,"text":"骨が決まったら、世界の中のカメラも計算するのだ。カメラもモーションに合わせて動くのだ。"},
  {"scene":8,"from":0,"to":5.5,"text":"ここからは座標の変換なのだ。ワールド座標のモデルを、カメラが原点に来るように世界ごと動かして、カメラ座標にするのだ。"},
  {"scene":8,"from":5.5,"to":13,"min":5.5,"text":"そして奥行きで割る透視投影で、遠くほど小さくすると、スクリーン座標になるのだ。"},
  {"scene":9,"from":0,"to":5.4,"min":6,"text":"骨の行列に、カメラと投影の行列も掛けておけば、頂点には1回掛けるだけで、スクリーンの上の三角形になるのだ。"},
  {"scene":10,"from":0,"to":11,"text":"裏を向いた面は画面から見えないので、すべて捨てるのだ。","min":7,"terms":[["裏面除去","Back-face Culling","裏を向いた面を捨てる"]]},
  {"scene":11,"from":0,"to":6.4,"text":"三角形は1行ずつ塗るのだ。辺の傾きと、テクスチャの増分を先に計算しておけば、"},
  {"scene":11,"from":6.4,"to":15,"text":"あとは足し算だけで進めるのだ。","min":4.5},
  {"scene":12,"from":0,"to":6,"text":"同時に奥行き Z も足し算で求めて、Zバッファより手前のときだけ描くのだ。","terms":[["Zバッファ","Depth Buffer","画素ごとの奥行きの記録"]]},
  {"scene":12,"from":6,"to":13.6,"text":"Zバッファを高さにして持ち上げると、3D 描画のイメージがつかめるのだ。","min":6},
  {"scene":13,"from":0,"to":9.6,"text":"画面は帯に分けて描くのだ。帯をまたぐ三角形は途中の状態を覚えておいて、次の帯で先に続きを描くのだ。"},
  {"scene":14,"from":0,"to":12.2,"text":"2つの CPU コアで分担して描いて、できた帯から DMA で液晶へ送るのだ。","min":8,"terms":[["DMA","Direct Memory Access","CPU を使わずに転送する"]]},
  {"scene":14,"from":12.2,"to":20.6,"text":"送っている間に、もう次のフレームの計算を始めるのだ。","min":6},
  {"scene":15,"from":0,"to":7.5,"text":"骨格アニメーション、頂点変換、ラスタライズ。これを毎秒70回近くくり返せば、おめでとうなのだ。MMD の完成なのだ！","min":7.5}
 ]
}
;
