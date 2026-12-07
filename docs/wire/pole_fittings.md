# 柱上機材の造形規約

電柱に付く機材(変圧器、避雷器、カットアウト、端子函、クロージャ等)のモデルを作るときに、毎回そのまま渡す規約。

形そのものは参照写真が決める。この文書が決めるのは、制作データ、分割数、電柱への付き方、モデルとして何を含め何を含めないか。

## 制作データの移行方針

Blenderの1ファイルを制作上の正本にする。AIが作ったモデル一式を、人間が部品移動と配線編集で直接修正し、GLBへ再出力できることを優先する。編集後に手続き的な生成コードやTypeScriptの相対座標へ変更を転記しない。

- 完成パターンごとにCollectionを分け、同じファイル内で横並びに比較する。
- 各パターンは電柱軸上のROOT Emptyを基準にする。横並びの展示transformは、実行時の配置に含めない。
- 同じ機材はMeshデータを共有する。名前の一致では共有を判定しない。
- 出力は複数パターンを含む1つのGLBを第一候補とし、node階層とMesh共有を維持する。
- 固定部品の形状と相対配置はBlenderが決める。Coreは既存の取付位置とroot姿勢を決め、row/endpoint fixtureを引き続き所有する。変圧器の固定支持腕を可変rowへ置き換えない。
- adapterは選択したROOTを基準にモデルと外部socketを抽出する。CoreはGLBを読まず、内部接続も推測しない。

M01の固定部品は`assets/pole_fittings.blend`にまとめ、電柱軸上のROOTから1つのrigid partとして登録する。固定部品の相対位置をTypeScriptへ転記する経路は廃止した。固定配線と2パターンは、1パターンの往復編集を検証してから独立した単位で進める。

### 編集と出力

被覆・分岐・撚り線・結束を編集する例は [pole_wiring.blend](../../assets/wiring/pole_wiring.blend) にある。シーンを「配線編集例」「派生例　撚り線をほぐす」「機材上　M01の配線」に切り替えて使う。区間と部品を指定する手順はファイル内のテキスト「このファイルの使い方」にある。

「配線エディター」を有効にすると、編集モードの3Dビューで `N` →「配線」から選択辺のタイプと本数を変更できる。途中の頂点を `E` で押し出した直後に「この線を幹にする」を押すと、押し出した線から元の2辺へ分岐する。配布用ZIPはリポジトリ直下で `blender --background --factory-startup --command extension build --source-dir tools/blender` を実行して作り、Blenderのプリファレンスの「ディスクからインストール」で開く。

機材に取り付けた例の [GLB](../../assets/wiring/pole_wiring.glb) は、リポジトリのルートから次のコマンドで再出力できる。

```sh
blender --background --factory-startup assets/wiring/pole_wiring.blend -S "機材上　M01の配線" --python-exit-code 1 --python tools/blender/export_fittings.py -- --output assets/wiring/pole_wiring.glb
```

前版「被覆と結束の編集」で編集中の形を引き継ぐには、Blenderのテキストエディターから [update_wiring_study.py](../../tools/blender/update_wiring_study.py) を実行する。更新版は同じ場所に別名で保存される。旧試作の生成・移行スクリプトは [wiring_history](../../tools/blender/wiring_history/) にまとめている。

`assets/wiring/pole_wiring.blend`を開き、`Fittings/transformer_m_01`のROOT以下を編集する。タンク全体の移動は`transformer_m_01` Empty、左右の支持腕は`support_left`と`support_right`、腕上の碍子は`arm_insulator`を動かす。タンクの外部socketはその子階層にあり、タンクの移動に追従する。左右の腕の位置は別々に編集でき、形状の編集は共有Meshに反映される。`Reference`の電柱は確認用で、出力しない。

配線は`配線案`に辺で引く（[pole_wiring_authoring.md](pole_wiring_authoring.md)）。保存後に次のcommandで出力し、既存Wire viewerを再読込する。出力先は`web/src/assets/pole_fittings.glb`である。Blenderの通常のglTF exporterでも、`Fittings`だけを選択し、GLB、Y-up、Custom Properties有効、Apply Modifiers無効で書き出せる。

```sh
blender --background --factory-startup assets/wiring/pole_wiring.blend --python-exit-code 1 --python tools/blender/export_fittings.py
```

ROOTの移動・回転・scaleは比較展示用として読み捨てる。部品の配置を変えるときはROOT以下の対象を編集する。外部socketの安定名はEmptyの`wire_socket` Custom Propertyが正本であり、Mesh共有の判定には名前を使わない。

## 分割数

- 割り切りやすい数にする。後からLODを作りやすくするため。
- 柱上変圧器は24角程度。
- 碍子は大きさによるが6角から8角。
- ケーブルは3角柱。仕様としてはedgeを置いて置換する。
- 線の分割は等間隔でなくてよい。カーブのきついところだけ増やす。

## ポリゴン

- 無駄なポリゴンは極力抑える。ただし見た目をむやみに悪化させない。適当に削ると形が変になる。
- 冷却フィンのような薄板は省略しない。
- LODは今は作らない。分割数を割り切れる数にしておくことで後から作れるようにしておく。

## 色

- テクスチャは当面期待しない。塗りつぶしの最低限の着色でよい。
- カラーバリエーションでモデルを分けない。将来カラーテクスチャでやる。

## 命名

- `transformer`に大中小と連番を足す程度。詳細情報を名前に入れない。`exports/proxy-models`のような長い名前にしない。

## socket

- 外部ネットワークへ線をつなげるところにemptyを置く。位置だけでなく向きも正しく設定する。
- GLBのemptyが正本。loaderが読むので、コード側に座標を書かない。
- emptyのローカル+Xが線の出ていく向き。
- 名前が接続先を決める。`connect_hv_<n>`、`connect_lv_<n>`、`connect_comm_<n>`、`connect_optical_<n>`の`<n>`は、そのcategoryで何番目のレーンに繋ぐかを指す。
- socketを持つpartのfit modeは`kRigid`でなければならない。
- socketを1つでも持つと、そのassemblyは柱上機材の候補になる。候補が複数あるときは電柱ごとに1つ選ばれる。
- 選ぶのは電柱idのハッシュ。その電柱に繋ぐ線が来ていない候補は外す。
- 外部の通し線への接続は、socketと既存carrierからCoreが曲線を生成する。内部の固定配線を生成するためにsocketを置かない。

## パターン内部の固定配線

面を持たないMeshの辺で制作し、連続した経路を基本的に1オブジェクトにする。通常メッシュと区別し、glTFのLINESとして出力する。読み込んだ経路は既存の電線メッシュ化処理で表示し、半径と材質を既存wire表現に合わせる。固定配線をSpanやPortにせず、Coreに内部接続の推測・再計算をさせない。

制作途中の配線は`assets/pole_fittings.blend`の`配線案`以下にある。`01 既存経路を分けた線`が既存経路を分割した10本、`02 写真を参考に足した線`が写真を見て足した4本で、いずれも`transformer_m_01_ROOT`を基準にしたCurveと`柱上の短い配線`系のノードグループで作る。端点の吸着先は`配線案の接続面候補`、結束具の原型は`配線案の結束具原型`、分割前の元データは`元の配線（保管）`に置く。制作ガイドは`Fittings`の外に置く。書き出し時に`配線案`の評価結果から電線の辺と部品の面を取り出し、同じGLBのパターンROOTの子に追加する。方式の検討は[`pole_wiring_authoring.md`](pole_wiring_authoring.md)にある。

パターン内の固定電線はGLBのLINESとノードの`extras.wire_radius_m`で識別する。モデル読込時に辺のindexで連続区間を辿り、指定半径と電線表示の断面でメッシュ化する。同じ位置に端点を持つ別の線も、それぞれの経路を保つ。被覆と結束具は通常の面メッシュとして読む。

## 電柱への付き方

- 機材は線が付いている側に張り出す。線の進む向きではない。
- 向きの基準は電柱自身のyawではなく、その電柱に来ているrowのlayout yaw。曲がり角では電柱は2本の線の中間を向くので、電柱に従うとどちらの腕金とも揃わない。
- rowのyawは+Xが線に沿う。機材は+Xが張り出す向きなので、Coreが電柱を軸に四半回転させて置く。assembly側でpartごとに座標を回さない。
- 傾いた電柱でも物理的な柱軸を保つ。root姿勢は`BuildPoleFrame`から作り、Euler Zだけを置き換えない。
- 機材を載せる腕金は2本で、電柱の両側に寄せて電柱を挟む。1本で電柱面に突き当てる形にしない。
- 腕金は電柱の裏側まで伸ばす。挟んで締めるための長さが要る。
- 電柱を貫く部材を作らない。差し込み、食い込み、埋め込みはすべて不可。
- 腕金の先端には碍子が付く。
- 電柱は上にいくほど細くなる。バンドは電柱と機材の両方を1周する閉ループにし、電柱の中心から機材へ伸ばす形にしない。

## モデルに含めるもの、含めないもの

- 1モデルは1機材。避雷器、端子函、碍子はそれぞれ別の機材であり、変圧器のモデルに混ぜない。
- 腕金や碍子など既存assetがあるものは共有Meshとして再利用する。各パターン内の相対配置はBlenderで編集し、GLB内の別nodeとして保持する。テクスチャを持つ既存assetを優先する。
- 1種類の細部を作り込むより、ある程度の品質のパターンを多数制作・修正・利用できることを優先する。

## 座標と単位

- メートル。glTF Y-upで書き出す。loaderが`rotation.x = +90°`を掛けてCoreのZ-upへ入れるので、モデルの+ZはCoreの-Yになる。
- 原点は配置の基準点に置く。bboxの中心や電柱面ではなく、adapterがそのまま使える点にする。M01のパターンROOTは電柱軸と支持腕上面の交点で、mount ruleは`origin`とする。
- 参照写真のカメラ側を+Z、電柱側を-X、張り出し側を+Xにそろえる。

## グループ

- 電柱径を焼き込んだ部分と焼き込んでいない部分を別グループにする。変圧器M01は`body`と`mount`に分けてある。再exportで何が変わるかが読める。
- viewerはasset内のmesh 1つにつきInstancedMeshを1つ作る。mesh数がそのmodelKeyのdraw call数になる。電柱の本数には比例しない。

## 電柱径への追従

- 単一の円環はradial scaleで追従させる。
- 電柱と機材の両方を巻くものは単一transformで追従しない。公称取付高さの電柱半径を焼き込む。詳細は`models.md`の「変圧器のバンド」を見る。
- 電柱半径はpole primitiveのtop diameterとtaper ratioから計算する。モデル側で別の値を置かない。

## 形の決め方

- この文書に書いていない見た目は、参照写真が決める。
- 本数、位置、向きなど、一般にこうなっているという知識でモデルを足さない。写真に写っていないものは作らない。

## 作り込みすぎない

- 目標はぐちゃぐちゃした見た目であって、整然とした構成ではない。
- bboxのような一度きりの計算はシステムに組まない。
- 機材が増えたときに腕金が増殖しないよう、腕金は共有する。1つのassemblyに複数partを並べ、腕金は1本分だけ持つ。

## 確認

既存viewerで直線、曲がり角、反対向きを確認する。傾いた電柱も含め、タンクと支持腕の相対配置、バンドと柱軸の位置、外部socketと接続線の一致を見る。軸やsocketの数値検証だけで見た目を合格にしない。

Blender移行後は、部品移動、GLBへの再出力、Wireへの再読込を実際に行い、移動と外部socketの追従を確認する。固定配線と複数パターンは、それぞれの段階で別に確認する。新しいモデル編集画面やプレビュー画面は作らず、既存previewの数値をTypeScriptへ転記する手順は使わない。

## 未定

- ポリゴン予算の上限。変圧器M01は本体1,548三角形に既存腕金12三角形。
- mesh node数。既存assetは1、変圧器M01は18。
