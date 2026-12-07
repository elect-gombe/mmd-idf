/* The narration, shared by narrated.html and tools/anim_video. One entry per sentence: scene (1-based, as on
   index.html), the stretch of that scene shown while it is spoken, the sentence, and optionally min (seconds)
   stepped (keys without interpolation)
   and terms ([short, what it stands for, in Japanese]). readings: how the voice should say what is written. pace: how fast
   the whole goes (voice, pauses and pictures). JSON after "=". */
window.NARRATION =
{
 "pace": 1.25,
 "readings": [["辺の傾き","へんの傾き"],["MMD","エムエムディー"],["FK","エフケー"],["CCD","シーシーディー"],["IK","アイケー"],["DMA","ディーエムエー"],["CPU","シーピーユー"],["3D","スリーディー"],["Zバッファ","ゼットバッファ"],["奥行き Z","奥行きゼット"]],
 "cues": [
  {"scene":1,"from":0,"to":5.6,"text":"3ドルほどのマイコンで MMD を踊らせるには、どうすればいいのだ？","terms":[["MMD","MikuMikuDance","3D モデルを踊らせるソフト"]]},
  {"scene":1,"from":5.6,"to":10.4,"text":"体を動かしているのは骨なのだ。まずは骨格の計算から入るのだ。"},
  {"scene":2,"from":0,"to":6.5,"stepped":true,"text":"キーフレームの値をそのまま使うと、動きがカクカクになるのだ。","min":6},
  {"scene":2,"from":1.2,"to":11,"text":"そこで、ベジェ曲線でなめらかに補間するのだ。","min":6,"terms":[["ベジェ曲線","Bézier curve","制御点で形を決める曲線"]]},
  {"scene":3,"from":0,"to":6.8,"text":"骨格は、親から順に位置を計算していくのだ。これを FK、フォワードキネマティクスと呼ぶのだ。","terms":[["FK","Forward Kinematics","順運動学"]]},
  {"scene":3,"from":6.8,"to":7.8,"text":"でも、足を FK だけで狙った場所に置くのは大変なのだ。"},
  {"scene":4,"from":0,"to":8.75,"text":"そこで CCD 法の IK、インバースキネマティクスを使うのだ。ひざ、ももの順に少しずつ回して、目標に近づけるのだ。","terms":[["IK","Inverse Kinematics","逆運動学"],["CCD","Cyclic Coordinate Descent","1関節ずつ回して近づける方法"]]},
  {"scene":4,"from":8.8,"to":18,"text":"これで目標を動かすだけで、足も簡単にアニメーションできるのだ。","min":6},
  {"scene":5,"from":0,"to":8,"text":"髪やスカートに物理エンジンを加えれば、骨格の完成なのだ。","min":6},
  {"scene":6,"from":0,"to":6.5,"text":"次は座標の計算なのだ。世界ごと動かして、カメラを中心に持ってくるのだ。"},
  {"scene":6,"from":6.5,"to":13,"text":"そして奥行きで割ると、遠くほど小さく見える、透視の画面になるのだ。","min":5.5},
  {"scene":7,"from":0,"to":4.85,"text":"変換行列は、骨の数だけ作るのだ。"},
  {"scene":7,"from":4.9,"to":12.4,"text":"関節の頂点には、2本の骨を混ぜた行列を使うのだ。これも先に計算して高速化するのだ。"},
  {"scene":7,"from":12.4,"to":17.5,"text":"あとは頂点に掛けるだけで、画面の上の三角形になるのだ。"},
  {"scene":8,"from":0,"to":11,"text":"裏を向いた面は画面から見えないので、すべて捨てるのだ。","min":7,"terms":[["裏面除去","Back-face Culling","裏を向いた面を捨てる"]]},
  {"scene":9,"from":0,"to":5,"text":"三角形は1行ずつ塗るのだ。辺の傾きと、テクスチャの増分を先に計算しておけば、"},
  {"scene":9,"from":5,"to":11.6,"text":"あとは足し算だけで進めるのだ。","min":4.5},
  {"scene":10,"from":0,"to":4.2,"text":"同時に奥行き Z も足し算で求めて、Zバッファより手前のときだけ描くのだ。","terms":[["Zバッファ","Depth Buffer","画素ごとの奥行きの記録"]]},
  {"scene":10,"from":4.2,"to":11.8,"text":"Zバッファを高さにして持ち上げると、3D 描画のイメージがつかめるのだ。","min":6},
  {"scene":11,"from":0,"to":9.6,"text":"画面は帯に分けて描くのだ。帯をまたぐ三角形は途中の状態を覚えておいて、次の帯で先に続きを描くのだ。"},
  {"scene":12,"from":0,"to":12.2,"text":"2つの CPU コアで分担して描いて、できた帯から DMA で液晶へ送るのだ。","min":8,"terms":[["DMA","Direct Memory Access","CPU を使わずに転送する"]]},
  {"scene":12,"from":12.2,"to":20.6,"text":"送っている間に、もう次のフレームの計算を始めるのだ。","min":6},
  {"scene":13,"from":0,"to":8,"text":"カメラもモーションに合わせて動かすのだ。","min":4},
  {"scene":14,"from":0,"to":7.5,"text":"骨格アニメーション、頂点変換、ラスタライズ。これを毎秒70回近くくり返せば、おめでとうなのだ。MMD の完成なのだ！","min":7.5}
 ]
}
;
