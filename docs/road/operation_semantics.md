# Road操作意味論(P0-P2 prototype scenario)

Roadの描画は`docs/editor/draw_interaction.md`の共通契約に従う。開始anchorを確定した後は、Clickごとに表示中の区間を即時確定する。軽量ガイドがある場合、Enterで現在のガイドを確定し、成功後にsessionを終了する。

Escapeは一時的な描画状態だけを破棄し、RoadのUndoや削除を呼ばない。

`city::road`が対応するシナリオを、操作と状態の組で定める。表にない組み合わせは推測せず`unsupported`とする。この表のシナリオが通過しても、設計上の移行が完了したとは判断しない。各公開操作は、次の契約に従って実装する。

```text
Request -> Preflight -> OperationPlan -> trial Apply -> generate_road -> Validate -> Commit
```

失敗時は正本のbyte列、派生出力のhash、次のID、inspection / queryの結果を一切変更しない。公開操作から別の公開操作を呼ばない。

Preflightはrequestの形式、ID存在、有限性、明白な値域と、planを作るために必要な局所構造だけを検証する。接続角度、endpoint section互換、branch / junction approach上限、接続setback、split後を含むtrial topologyの成立性はtrial generateの`resolve_connections`以降が一度だけ決める。

操作は同じ幾何 / section policyを再実装せず、trial generateの`kUnsupported`を操作結果として返す。

## Public operation preflight audit

| Operation | Requestフィールド | Preflight検証 | generate decision |
|---|---|---|---|
| AddSegment | alignment | finite、span端点がID作成順に連続、非ゼロ | self-intersectionは文書化されたRequirementConstraint、junction互換限界はNotImplemented |
| AddSegment | layout_template | ID exists | endpoint section互換 |
| ExtendCorridorFromEnd | corridor_id / endpoint_node_id | ID exists、corridor末尾nodeと一致、degree-one | corridor先頭延長はunsupported |
| ExtendCorridorFromEnd | extension | finite、連続、非ゼロ、endpointへ補正可能 | 新しい局所segmentと隣接connection |
| ExtendCorridorFromEnd | layout_template | ID exists | endpointのlane識別情報とsemantic sideを一意に対応できればsupported。曖昧な対応だけunsupported |
| SplitSegmentAtDistance | segment_id / segment_distance_m | ID exists、finite、0とlengthを除く範囲内 | De Casteljau分割と所属先の移し替え |
| AddSegmentConnectedTo | alignment / connected_endpoint | finite、連続、非ゼロ、指定したstart/end endpointをnodeへ補正可能 | 接続角、degree、setback |
| AddSegmentConnectedTo | layout_template / connected_node | ID exists | endpoint section互換 |
| AddSegmentConnectedToSegment | alignment / connected_endpoint | finite、連続、非ゼロ、指定したstart/end endpointが明示distance点と一致 | split後topology、junction互換 |
| AddSegmentConnectedToSegment | target_segment / segment_distance_m / layout_template | ID exists、distance finite、distance interior | 断面transitionより前か後ならtransitionを保ってsplit。transition区間内は拒否 |
| AddSegmentBetween | alignment / layout_template | finite、連続、非ゼロ、1 local span、ID exists | 両端connection互換、setback収容 |
| AddSegmentBetween | start / end target | 各端がnodeまたはsegment distanceを一つだけ指定、ID exists、endpoint位置一致、異なるsource segment | 両split後topology、junction互換 |
| EditSegmentShape | segment_id / shape | ID exists、全handle/knot finite | 接続後shapeのgenerate可否 |
| MoveNode | node_id / position | ID exists、position finite | incident segment / connection再導出 |
| FitToGround | segment_ids | 全ID exists | 両端nodeの標高と`GradeBreak`の取り直し |
| DeleteSegment | segment_id | ID exists | 不要transition / marking / policy除去 |
| AddRoadLayoutTemplate | layout_template | ID一意、strip/lane/boundary ID一意、境界数がstrip数+1、道路の格が指定済み、参照整合、width正、finite、enum valid、known SurfaceStyleId、lane side markingはcarriageway stripのみ | trial section evaluation。IDはCoreが採番して返す |
| EditRoadLayoutTemplate | layout_template | ID exists、strip/lane/boundary ID一意、境界数がstrip数+1、道路の格が指定済み、参照整合、width正、finite、enum valid、known SurfaceStyleId、lane side markingはcarriageway stripのみ | 既存segment再評価。境界policyとlane side policyはこの操作だけが変える |
| AddLane | corridor/direction/side/変化開始・完成のSegmentPosition/lane width | corridorが存在、2位置がfiniteで同じcorridor内、開始と完成が別位置、幅が正 | Coreが2位置をcorridor累積距離へ解決し、開始から完成への向きで操作方向を決める。taperは1 segment内だけに作り、完成断面は操作方向のcorridor終端まで維持する |
| EndLane | corridor/direction/side/変化開始・完成のSegmentPosition | AddLaneと同じ | 「P2 transition semantics」の表で検証 |

外部入力不正は`kValidation`、正しい入力だがP0-P2で対応しない構造は`kUnsupported`、正しい正本から派生表やresolved readモデルが欠ける場合は`kInternal`とする。

`AddSegment`は新規nodeの`elevation_m`をrequestから受け取れる。省略時はstart elevationを0.0m、end elevationをstart elevationと同じ値にする。`AddSegmentConnectedTo`と`AddSegmentConnectedToSegment`では接続側endpoint elevationを共有nodeまたはsplit位置の評価値から決め、free endpoint elevationは省略時にその値を継承する。

`ExtendCorridorFromEnd`は既存終端node elevationをstartへ使い、省略された新end elevationは同じ値にする。`MoveNode`は指定された場合だけnode elevationを明示編集する。`SplitSegmentAtDistance`とsegment targetへの接続splitは、split前vertical profileを`segment_distance_m`で評価し、新split nodeのelevationへ保存する。

Add Lane、DeleteSegment、marking操作はnode elevationを変更しない。

### 地面に従う高さ

新しく作る端のnodeは、requestで「地面に従う」を選べる。地面が決まっている場所では、requestの標高ではなく地面の高さを使う。地面が決まっていない場所では、requestの標高のままとする。`MoveNode`で標高を指定したnodeは、以後地面に従わない。splitで作るnodeは、元のsegmentの両端がともに地面に従うときだけ従う。

| 操作 | 標高を取り直すnode | `GradeBreak`を取り直すsegment |
|---|---|---|
| AddSegment、ExtendCorridorFromEnd、AddSegmentConnectedTo、AddSegmentConnectedToSegment | 新しい端 | 新しいsegment |
| AddSegmentBetween | なし | 新しいsegment |
| MoveNode | そのnode | そのnodeにつながる全segment |
| EditSegmentShape | なし | そのsegment |
| FitToGround | 指定segmentの両端 | 指定segment |
| SplitSegmentAtDistance | なし | なし。元の`GradeBreak`を位置で二つへ分ける |

構造を持つsegment(高架、掘割、トンネル)は`GradeBreak`を持たない。取り直す操作では空にする。

取り直すnodeは、つながる道路の上限勾配に収まる範囲で地面に最も近づける。動かさないnodeの標高は変えない。動かさないnodeの間で上限に収まる高さがない場合は、勾配の超過を最も小さくする高さにする。拒否はしない。

`GradeBreak`は両端が地面に従うsegmentだけが持つ。間隔は、縦断曲線が重ならない長さ以上とする。

### 構造

segmentは構造のIDを1つ持つ。0は地上である。どの種類どうしでもつなげる。

| 操作 | 構造の結果 |
|---|---|
| AddRoadStructure | 構造を登録し、Coreが決めたIDを返す。道路は変わらない。登録した構造は変更できない |
| AddSegment、ExtendCorridorFromEnd、AddSegmentConnectedTo、AddSegmentConnectedToSegment、AddSegmentBetween | 新しいsegmentはrequestの構造を持つ。つなぐ先の構造は引き継がない |
| SetSegmentStructure | 指定した全segmentの構造を替え、`GradeBreak`を取り直す。nodeの標高は変えない。1つでも存在しなければ全体を拒否する |
| SplitSegmentAtDistance、途中への接続 | 両方のsegmentが元の構造を持つ。構造を持つsegmentのsplitで作るnodeは地面に従わない |
| MoveNode、EditSegmentShape | 変わらない |
| AddLane、EndLane | 変わらない。床版と天井は新しい幅になる |
| FitToGround | 変わらない。両端のnodeだけが地面へ動く |
| DeleteSegment | segmentと一緒に消える。残った道のつながる場所の構造は決め直す |
| Save、Load | 保存する。構造を保存する前の道路は、全部を地上として開く |

### 古さと汚れ

segmentは、敷いてからの年数(0〜100)と汚れ(0〜1)を1つずつ持てる。どちらも、ない間は描画側が街の条件と場所から決める。値は見た目だけに使い、形と接続は変わらない。

| 操作 | 古さと汚れの結果 |
|---|---|
| SetSegmentCondition | 指定した全segmentの値を替える。値のない項目は自動へ戻す。1つでも存在しない、または範囲の外なら全体を拒否する |
| SplitSegmentAtDistance、途中への接続 | 両方のsegmentが元の値を持つ |
| 道を足す5つの操作 | 新しいsegmentは自動。つなぐ先の値は引き継がない |
| MoveNode、EditSegmentShape、SetSegmentStructure、AddLane、EndLane、FitToGround | 変わらない |
| DeleteSegment | segmentと一緒に消える |
| Save、Load | 保存する。値を保存する前の道路は、全部を自動として開く |

交差点の中は両側の道の値を使わず、自動のままにする。どの道の続きとして舗装したかが決まらないためである。

橋脚は保存しない。高架の区間ごとに、標準の位置から次の順に試し、最初に置けた形にする。

| 状態 | 条件 | 結果 |
|---|---|---|
| `P1` | 標準の位置で、床版の中央が下の道路の車道から離れている | 中央に1本 |
| `P2` | `P1`が置けず、間隔の0.45倍以内で前後へ動かせば離れる | 一番近い位置で、中央に1本 |
| `P3` | `P2`が置けず、床版の両外側に、構造の`reach_m`以内で離れた場所がある | 両外側に2本の門型 |
| `P4` | どれも置けない | 柱のない場所として返す |

離れているとは、柱の外側から車道の端まで構造の`clear_m`以上あることを指す。下が地上の区間なら、歩道と中央分離帯には立ててよい。下が交差点、高架、掘割なら、その道路の全体を避ける。nodeを共有する道とトンネルは避けない。交差点の口の内側には置かない。

下の道路を動かす、足す、消す操作でも、上の高架の橋脚と空きを決め直す。

新規`RoadState`は`layout_templates`が空である。道路製品として提供する断面の一覧と具体値はWebが所有し(`web/src/road_templates.ts`)、新規workspaceの作成時と、左右の道端を選び替えて新しい組合せになったときに`AddRoadLayoutTemplate`で登録する。選び替えても、すでに引いた道路の断面は変わらない。

Loadは保存済みの断面をそのまま使い、Web presetを再注入しない。テンプレートIDは互換性判定には使わず、接続可否はendpointの実断面で判定する。ADD LANEが作る変更後断面はCoreが作る。

`RoadLayoutTransition`、`LaneConnection`、`BoundaryContinuation`、`ApproachGeometryOverride`、`AutoMarkingOverride`、`JunctionMarkingOverride`、`ManualLineMarking`、`ManualAreaMarking`は保存される正本のままだが、これらを直接書き換える公開操作はない。

IDと参照の妥当性は`ValidateAuthoritativeGraph`が、断面と線が成立するかは`generate_road`が判定する。これらの行を持つ道路はloadで入り、`AddLane`とjunction生成が内部で書く。

### 道を横切って引く

道を足す5つの操作(AddSegment、ExtendCorridorFromEnd、AddSegmentConnectedTo、AddSegmentConnectedToSegment、AddSegmentBetween)は、引いた道の中心線が既存の道の中心線を横切る場所ごとに、次のように決める。引いた道の両端のnodeにある交わりは、横切りとして数えない。

| 状態 | 条件 | 結果 |
|---|---|---|
| `K1` | 2つの道の高さが違う | つながない。立体交差のまま残す |
| `K2` | 同じ高さで、横切られた区間の端のnodeが、横切る点から引いた道の幅の半分以内にある | 引いた道がそのnodeを通る |
| `K3` | 同じ高さで、近くにnodeがない | 横切られた区間をその点で分け、できたnodeを引いた道が通る |
| `K4` | `K2`か`K3`になり、引いた道のつながっていない端が、横切った先の、相手の道の幅の半分以内にある | はみ出した分を作らず、その道に突き当てて終わる |
| `K5` | `K2`か`K3`になるが、そこに接続を作れない | 理由を返して操作全体を拒否する。重なったままの道は残さない |

高さの差が1 m以下なら同じ高さとする。両端がともに地面に従う地上の道どうしは、同じ地面の上にあるので、差によらず同じ高さとする。1 mはこの製品で決めた値で、規格の値ではない。

- つなぐnodeの高さと位置は、既存の道のものを使う。既存の道の高さは変わらない。
- 引いた道は、通ったnodeごとに区間を分ける。操作が返すIDは始点側の最初の区間を指す。後の区間は新しいIDを持ち、全部が1つのcorridorに順に並ぶ。
- 横切られた区間の分け方は`SplitSegmentAtDistance`と同じである。`last_splits`には、既存の区間を分けたものだけを順に入れる。
- 1回で何本横切っても、同じ道を2回横切っても、1つの操作として成功するか失敗する。
- MoveNode、EditSegmentShape、SetSegmentStructure、FitToGround、Loadは、横切る場所が新しくできてもつながない。

## 状態

| 状態 | 意味 |
|---|---|
| empty | segmentがない |
| isolated | 接続されていないsegment |
| connected | node IDを共有する同一断面segment。connection kindはbuild派生で保存しない |
| transitioning | segmentが 1個のRoadLayoutTransitionを参照する |
| marked | segmentがManualLineMarking / ManualAreaMarkingを所有する |
| side overridden | segmentが`SideOverride`を所有する。他の状態と重なる。規則は「道端の一部の変更」 |

## 操作 x 状態

| 操作 | empty | isolated | connected | transitioning | marked |
|---|---|---|---|---|---|
| AddSegment | supported | supported | supported | supported | supported |
| ExtendCorridorFromEnd | 検証 | corridor末尾かつ同一道路定義ならsupported | 対象終端がdegree 1ならsupported | 新segmentへ局所所有、既存segment不変 | 新segmentへ局所所有、既存segment不変 |
| SplitSegmentAtDistance | 検証 | 内部distanceならsupported | 新degree 2 nodeを作りderived connection | distanceで一意移行、境界跨ぎはunsupported | distanceで一意移行、境界跨ぎはunsupported |
| AddSegmentConnectedTo | 検証 | gate断面ID一致のみsupported | gate断面ID一致かつdegree 4までsupported | 終端gateがto断面ならsupported | gate断面ID一致のみsupported |
| AddSegmentConnectedToSegment | 検証 | 同一断面かつ明示`segment_id + segment_distance_m`ならsupported | 同一断面かつ明示`segment_id + segment_distance_m`ならsupported | unsupported | 同一断面かつ明示`segment_id + segment_distance_m`ならsupported |
| AddSegmentBetween | 検証 | 両端nodeならsupported | node/segment distanceを同じplanで解決 | 同じsource segmentの2点はunsupported | 両segment distanceを同じplanでsplitしてsupported |
| EditSegmentShape | 検証 | supported | node位置を変えずshapeだけ変更 | DistanceRef規則で再評価 | owner-local markingを追従 |
| MoveNode | 検証 | endpoint nodeを移動 | 接続全segmentを再導出 | DistanceRef規則で再評価 | owner-local markingを追従 |
| FitToGround | 検証 | supported | 指定外のsegmentにつながるnodeも取り直し、そのsegmentの`GradeBreak`は変えない | 平面形を変えない | markingは路面の高さに追従 |
| DeleteSegment | 検証 | 選択したRoadSegment 1件だけを削除 | corridor分断は決定論的に処理 | 対象segmentだけが参照するtransitionを除去。共有transitionは維持 | 対象segmentのmarkingを除去 |
| Viewer delete road | 1 segment pick | `DeleteSegment` | hoverしたRoadSegment全体を1クリックで削除 | hoverとclickは同じ明示segment IDを使う | splitやrange境界を作らない |
| Add/EditRoadLayoutTemplate | supported | supported | supported | supported | supported |
| AddLane | 検証 | corridor距離でsupported | taperは1 segment内だけsupported。完成区間は操作方向のcorridor終端までsegment境界を跨いでsupported | 1 segment 1 transition。同一区間の競合は具体的な検証 | supported |
| EndLane | 検証 | corridor距離でsupported | taperは1 segment内だけsupported。完成区間は操作方向のcorridor終端までsegment境界を跨いでsupported | 1 segment 1 transition。同一区間の競合は具体的な検証 | supported |

## 道端の一部の変更

`SideOverride`は、区間の片側の一部で、縁の段差を低くする。車の乗入れに使う。値は区間、左右、開口の中心、幅、下げた段差、すり付けの長さで、中心は近い方の端からの距離で保存する。左右は区間の始点から終点を見た向きで決める。`generated`は、沿道を生成する側がまとめて差し替える分の印で、形には影響しない。

下げる縁は、歩道があれば歩道と車道側の境目、なければ道の端である。境目の断面で一番低い点から外側を、下げた段差まで下げる。縁の内側と歩道の奥の高さは変えないので、歩道は奥から縁へ向かって下がる。開口の両側は、すり付けの長さをかけて元の段差へ戻す。

| 場所 | 描き方 |
|---|---|
| 開口とすり付けが路面の中に収まる | そのまま描く |
| 交差点の口、道の端に重なる | 端で元の段差へ戻るように、入る部分だけ描く |
| 路面の中に入る部分がない | 描かない。保存値は残す |
| 縁の段差が、下げた段差以下 | 描かない。保存値は残す |
| 同じ側で重なる | 低い方に合わせる |

| 操作 | 結果 |
|---|---|
| AddSideOverride | 描ける場所なら保存する。描けない場所は拒否し、何も変えない |
| RemoveSideOverride | その1件だけを消す |
| SetGeneratedSideOverrides | `generated`の分を、渡された一覧と同じにする。変わらない分のIDは保つ。描けない場所と、人が付けた分に重なる場所は付けず、数を返す |
| MoveNode / EditSegmentShape | 端からの距離と幅を保つ |
| SplitSegmentAtDistance、区間への接続 | 距離で分ける。境界をまたぐ開口は両側へ分ける。近い方の端を選び直す |
| ExtendCorridorFromEnd | 変えない |
| AddLane / EndLane / EditRoadLayoutTemplate | 保つ。下げる縁がなくなれば描かない |
| DeleteSegment | 一緒に消す |

描けないものも`DerivedSegment::side_overrides`に残し、描けたかどうかを示す。

## P1 node semantics

- `RoadSegment`はユーザーが一つとして選択・編集・削除する確定区間である。一回で確定したPathは複数Bezier
  spanを内部に持ってよく、span境界、sample、mesh分割、marking runをsegment境界へ昇格しない。
- 一回で確定した`A -> B -> C`は1 RoadSegmentになり得る。`A -> B`を確定した後の`B -> C`延長は
  新しいRoadSegmentを作る。確定境界が同じ操作同士について決定性を要求する。
- degree 1のcorridor末尾から同じ道路定義を伸ばす既定操作は`ExtendCorridorFromEnd`とする。既存segmentと
  既存nodeを変更せず、新node、新segment、corridor末尾参照だけを追加する。
- corridor先頭延長はcorridor-owned distance参照の移行規則が未実装なのでunsupportedとする。
- 逆方向入力はID、segment向き、distance原点が異なるためraw serialization一致を要求しない。
  CanonicalAlignmentを同じ向きへ正規化した形状、material別mesh頂点集合、marking形状の一致を要求する。
- segment途中への接続は`target_segment_id + segment_distance_m + connected_endpoint`を入力とし、alignmentの指定endpointをsplit nodeへ接続する。座標近接から対象segment、距離、接続端を再推測しない。
- Line / Bezierは入力toolの区別に限定し、正本はendpointを含まない`SegmentShape`、完全Pathは派生`CanonicalAlignment`とする。
  Line入力は各spanをlinear cubic Bezierとして保存し、`SegmentShape.intent = Straight`を持つ。
  Bezier評価、sampling、emitはLine / Bezierで分岐しない。曲線segmentの分割はDe Casteljau分割を使う。
- Bezierを連続描画するときは、Core previewが直前segmentのcubic endpoint derivativeを読み、次segmentの
  開始handleをその方向へsnapする。Straight predecessorも同じ規則を使う。hover previewとクリック確定は
  同じsnap済みPathを使用し、commit操作は受け取ったcontrol pointを補正しない。
  G1入力のために接続種別、正本フィールド、補正操作を追加しない。
- cubic endpoint tangentはcontrol handleを正とする。span内部もanalytic derivativeを使う。明示的な非G1
  internal knotは距離差分で平滑化せず、前後offset lineの交点を作る共通miter frameとして扱う。
- Viewerのalignment編集では、segment端点handleは`MoveNode`、内部2 control handleは
  `EditSegmentShape`へ送る。直線segmentもlinear cubic Bezierの4 control pointを表示し、
  内部control handleを動かした時点でcurve intentへ変更する。
- ViewerのDelete roadはhoverした`RoadSegmentId`をそのまま`DeleteSegment`へ渡し、1回のクリックで
  そのユーザー区間全体を削除する。hover表示と削除対象は同じIDを使い、位置から再検索しない。
- Line segmentをnodeやsegment distanceへsnapする場合は、snap後の始点と入力終点からlinear cubicを再作成する。
  始点だけを動かしてhandleを一部だけ補正しない。
- `SplitSegmentAtDistance`は元segment IDをstart側へ維持し、end側segmentとsplit nodeへ新IDを付ける。
  corridor内がreversedなら、corridor進行方向を維持する順序で二参照へ置換する。
- segment-local manual point/areaはdistanceがsplit点より前ならstart側、後ならend側へ移してdistanceを減算する。
  split点を跨ぐmanual line、transition、意味を維持できないoverrideがある場合はunsupportedとする。
  元segment end endpointを参照していた`LaneConnection` / `BoundaryContinuation` / approach override /
  junction marking overrideはend側segmentへIDでremapする。削除対象segmentを参照するlane/boundary topologyは
  `DeleteSegment`と同じOperationPlanで削除する。
  corridor-owned参照を一意に移行できない場合はunsupportedとし、近接rebindや黙示削除を行わない。
- degree 2の自動decisionはPassThroughまたはCorner。対向する2本は幅を増やさず連続し、屈曲する2本はgate接線へG1接続する中心曲線を一度だけ導出し、その移動frameへ同じ断面を掃引する。停止線・ゼブラは生成しない。
  Straight segmentの正本はcornerのために曲げず、丸みはnode所有のderived connectorだけに置く。
- Corner内の境界markingは同じ掃引済み境界curveを使用して両segmentの線を接続する。境界配列順やworld位置で対応を推測しない。
- 自動車専用道路とランプだけが集まるdegree 3は分かれ目(`kNose`)とする(次の「分かれ目の状態」)。
- それ以外のdegree 3〜6の自動decisionは対応範囲ならJunction。自動junctionの存在は保存しない。
- Junctionの断面側はテンプレートIDで分岐せず、各approachの左右についてroad outer、任意のcurb、
  任意のshoulder境界、carriageway edgeを境界roleとstrip adjacencyから一度だけ解決する。
  片側歩道なし、shoulderあり、curbなしも同じ規則で扱う。同じ側にcarriageway edge候補が複数あり
  意味を一意に解けない断面だけをunsupportedとする。
- degree 3〜6の角度検査は接線順で隣接するapproachの道路本体chord角だけを検査する。
  非隣接approachをdegree 2 cornerの45–135度制限へ通さない。同じ接線から別方向へ
  分かれるBezier approachは、接線から見てchordが向く側の順に並べる。引いた順で左右を決めると
  路面がねじれるので、stable IDはchordの側も同じときだけ使う。
- ユーザーが明示した場合だけ`NodeConnectionPolicyOverride`を保存する。overrideを削除するとAutoへ戻る。
- 実交差点の各gate位置は固定距離にしない。角度順で隣接する2 approachについて、cornerへ向く実断面side line同士の交点を求め、そこへcorner radiusの接線長を加えた値から各approachのsetbackを一度だけ決定する。断面幅を`width / sin(angle)`へ単純化せず、左右非対称とalignment offsetを両方消費する。
- Webのjunction corner radiusは新規道路の作成値であり、既存道路を再編集しない。新規segmentへ保存し、splitは元segment、corridor extensionは終端segmentから継承する。Add Laneは変更しない。junctionでは隣接approach pairごとに小さい保存値を丸みの上限として採用し、作成順・平均・connection全体のfallback値を使わない。0m pairはgateへradius由来の追加setbackを加えず、road outerのsharp cornerを許す。歩道のある角では、丸みは縁石だけが持ち、road outerはまっすぐ延ばす。
- 実交差点はcarriagewayだけでなく、gate断面のshoulder境界、sidewalk、curbを隣接approach間へ接続する。同じAsphaltであるcarriagewayとshoulderは交差点内で一つのsurface regionが所有し、重複meshを作らない。
- 異なるside断面の接続はcarriageway edge同士とroad outer同士を固定し、その間のface列を対応させる。片側だけにあるshoulderはcarriageway edgeで幅0へ退化させ、gutterの上面端をroad outerへ接続しない。各gateのgutter輪郭寸法は変更しない。
- 交差点cornerとdegree 2の屈曲connectorは、gate接線を共有するBezier形状として派生する。segment側とconnector側で接線を再解釈しない。
- MoveNodeではStraight intentを持つincident segmentだけを新node位置からlinear handleへ再導出する。Curve intentのcontrol handlesは維持する。nodeに接続しない遠方segmentは変更しない。
- 自動停止線・ゼブラは実交差点だけに、道路の格に従って生成する(`architecture.md`の「derive_markings」)。向きと高さはgate frameおよびSectionEvaluationの横断勾配から導出する。

## 分かれ目の状態

| 1点に集まる道路 | 接続 |
|---|---|
| `Motorway`と`Ramp`だけの3本で、`Ramp`を含む | 分かれ目 |
| `Motorway`と`Ramp`だけの2本 | 直進か折れ |
| `Ramp`とふつうの道路 | 交差点 |
| `Motorway`とふつうの道路の3本以上 | 拒否する |
| `Motorway`だけの3本以上、または`Motorway`と`Ramp`だけの4本以上 | 拒否する |

| 条件 | 結果 |
|---|---|
| 入口と鼻先が、本線とランプの隣の区間に収まる | 描く |
| 本線の2本が直進とみなす角度を超えて曲がる | 拒否する |
| ランプが節点で既に本線の舗装からはみ出す | 拒否する |
| ランプの線が、区間の中で鼻先の幅まで離れない | 拒否する |
| 鼻先が本線の隣の区間の先にある、または反対側の端の接続と重なる | 拒否する |
| ランプが30度を超えて本線から出る | 拒否する |

拒否するときは道路を変えず、理由を返す。

| 操作 | 結果 |
|---|---|
| MoveNode、EditSegmentShape、EditRoadLayoutTemplate | 入口と鼻先を計算し直す。収まらなければ操作を拒否する |
| 本線の分割 | 開口の外なら位置を保つ。中なら拒否する |
| ランプの削除 | 本線の道端が元に戻る |
| AddLane、EndLane | 幅の変わる所が入口から鼻先までに掛からなければ、入口と鼻先を計算し直す。掛かるなら拒否する |

## 交差点の角の状態

交差点の角を、隣り合う2本の道路の口と外端の線だけで分ける。曲がり始めは、外端どうしの交点から、半径を角度の半分の正接で割った長さだけ離れた位置とする。

| 状態 | 定義 | 外端の線 |
|---|---|---|
| `R0` | 外端の線が口より先で交わらない | 口どうしを結ぶ直線 |
| `R1` | 両方の口が曲がり始めにある | 円弧だけ |
| `R2` | 片方の口だけが曲がり始めより遠い | 遠い側は直線を足し、円弧は変えない |
| `R3` | 両方の口が曲がり始めより遠い | 両側に直線を足し、円弧は変えない |
| `R4` | 半径が0、または歩道があって切り口がない | 交点で折れる2本の直線。両方の口が交点にあれば長さがなく、線を作らない |
| `R5` | 隅切り、または歩道があって切り口がある | 交点から等しい長さで切る直線と、その両側の直線 |

歩道のある角では、丸みは縁石だけが持つ(`architecture.md`の「歩道のある角」)。`R1`〜`R3`は、どちらの道路にも歩道がない角だけの状態になる。

どの状態でも、円弧と切り口は両方の道路で交点から同じ長さを使う。半径は保存値を上限とし、道路が短くて収まらないときだけ小さくする。

| 条件 | `R0` | `R1` | `R2` | `R3` | `R4` | `R5` |
|---|---|---|---|---|---|---|
| 平らな道路 | supported | supported | supported | supported | supported | supported |
| 坂の道路 | supported | supported | supported | supported | supported | supported |

次の条件は状態を変えるが、上の表の結果を変えない。道路幅の組、左右の歩道の有無、側溝と路肩の有無、交わる角度、T字か十字か、道路を引いた向き。車道の縁は、道路に余地があれば保存した半径以上で丸める。歩道は、同じ幅の歩道が続く角で自分の幅の85%より狭くならない。外端の間の境界は交差せず、路面と歩道の面は重ならない。短い道路で角が収まらない場合だけ`kNotImplemented`とし、状態を変えない。

`every_corner_state_keeps_its_shape`がこの表を検証する。条件を掛け合わせて道路を引き、できた角を状態に分け、表の全てのセルに着いたことも確かめる。

## 交差点で止まる道の指定

`SetJunctionPriority`は、3本以上が集まる交差点で、止まる道をユーザーが選ぶ。選んだ値だけを`NodeConnectionPolicyOverride`に保存する。

| 指定 | 止まる道 | 横断歩道 | 中央線と島 |
|---|---|---|---|
| 自動 | `architecture.md`の「derive_markings」 | 同じ | 通り抜ける道だけ続ける |
| 本線を通す | 通り抜ける2方向のほか | なし | 通り抜ける道は続ける |
| 全部止まる | すべて | 補助と幹線の方向。生活道路だけの交差点ではすべて | 開ける |

「本線を通す」の2方向は、折れが45度以下で口の断面が同じ組から選ぶ。生活道路を含まない組を先に、その中で最もまっすぐな組を採る。道を選んで指定したときは、その道を含む組だけから選び、選んだ口の`ApproachGeometryOverride`に印を残す。印のある道が組を作れなくなれば、印のないときと同じに選ぶ。

| 操作 | 状態 | 結果 |
|---|---|---|
| SetJunctionPriority | 3本以上の交差点 | 保存する。同じ値なら何も変えない |
| SetJunctionPriority(自動) | 指定がある | 指定を消す |
| SetJunctionPriority(本線を通す) | 選べる組がない、選んだ道が組を作れない | 拒否し、何も変えない |
| SetJunctionPriority | 交差点でない | 拒否し、何も変えない |
| MoveNode、断面の変更、道の追加 | 指定があり、選べる組がなくなった | 自動と同じに描く。保存値は残し、組が戻れば効く |
| DeleteSegment | 指定があり、2本以下になった | 自動と同じに描く。nodeがなくなれば一緒に消す |
| SplitSegmentAtDistance | 指定がある | 変えない |

`the_choice_at_a_junction_decides_who_stops`がこの節を検証する。

## 取り消し

取り消しは、道路と道端の最後の操作を、その前の状態へ戻す。戻る先の番号も形も操作の前と同じで、途中でつないで分かれた道は1本に戻る。操作の前の状態を30件まで持つ。形の多くは今の状態と共有するので、写しは道路のグラフと道端の記録だけである。やり直しは置かない。

| 状態 | 結果 |
|---|---|
| 道の追加、削除、移動、分割、車線、断面、構造、広場、交差点の決まり、角、乗入れ、塀、標識を変えた | その1操作の前へ戻す |
| 続けて変えた | 新しい方から1操作ずつ戻す |
| 拒否された操作 | 件数に入れない |
| 操作の後に家が乗入れを付けた | 操作は戻り、残る道の家の乗入れは付いたままにする。家は次の答えで決め直す |
| 操作の後に柱を立てた、手で動かした | 柱は今の場所に残り、今の道に付き直す |
| 操作で道と一緒に動いた柱 | 道と一緒に戻る |
| 断面を足した | 断面を足すだけでは件数に入れない。足す前まで戻ると断面もなくなり、選んでいた断面は初めの断面に戻る |
| 読み込んだ直後、全部を消した直後 | 何もしない |

`roadUndo.test.ts`がこの節を検証する。

## 街路網の生成

`PlanStreets`は、範囲の輪郭と街路の等級から、引く街路の一覧を返す。道路の状態は読まない。同じ指定なら同じ一覧になる。`LayStreets`は、その一覧を1本ずつ、手で引くときと同じ追加の操作で適用する。

等級は、残す街区の長い辺と短い辺、使う断面とその割合を持つ。範囲は出っ張りだけでできた多角形なら何でもよい。一番広い等級が範囲の外周も囲み、辺ごとに断面を選ぶ。指定があれば、外周の道は角の先へ続き、街がそこで終わって見えない。等級の広い順に、街区が目標の大きさになるまで、向かい合う辺を結ぶ1本で2つに割る。割る位置は真ん中から散らし、わずかに傾ける。割った後の両側は別々に続きを割るので、丁字路が多くできる。

| 割る線の端 | 結果 |
|---|---|
| 近くに交わる所がない | そこで突き当てる |
| 14 m以内に、同じ辺の上の交わる所がある | その点へ寄せ、十字路にする |
| 14 m以内にあるのが街区の角、辺と45度より浅く交わる | 位置を選び直す |
| 何度選び直しても置けない | 割らず、大きい街区のまま残す |

14 mは、狭い道の交差点どうしが重ならない距離として、この製品で決めた値である。

街の中でも、場所によって道の作られ方は違う。広い等級が残した街区を1つの区域とし、区域ごとに作り方(街区の大きさ、断面の割合、傾き、散らし方、最後の割り方)を1つ選ぶ。道の向きも区域の一番長い辺に合わせ、区域ごとに変わる。選ぶのは、割合に対して今までの数が一番足りない作り方で、同じ割合なら種の値で決める。小さい街でも全部の作り方が出る。計画は区域の輪郭と作り方の番号も返し、家の側はその輪郭ごとに街の型を変える。

街区をそれ以上割らない最後の1本は、次の形から割合で選ぶ。途中の割り方を曲げないのは、曲がった辺を持つ街区をさらに割ると、曲がり角が交差点になって消えるためである。

| 形 | 引き方 |
|---|---|
| まっすぐ | 向かい合う辺を結ぶ |
| 曲線 | 向かい合う辺を、片側へふくらむか左右へうねる緩い曲線で結ぶ |
| 折れ | 途中で1回、わずかに向きを変える |
| 鍵の手 | 途中で横へずれる。直角の曲がりが2つ |
| L字 | 隣り合う辺を結ぶ。直角の曲がりが1つ |
| コの字 | 同じ辺へ戻る。直角の曲がりが2つ |
| 行き止まり | 辺から入って街区の中で終わる。長さは35 mまで。街区は割れない |

形ごとに専用の断面とその割合を持てる。なければ等級の断面から選ぶ。選んだ形が収まらない街区は、選んだ形の断面でまっすぐに割る。曲がりから曲がり、曲がりから交差点までも14 m以上とする。

街区の長い辺は80から120 m、短い辺は30から50 mを標準とする自治体がある([函館市の開発の技術基準](https://www.city.hakodate.hokkaido.jp/docs/2014012201209/file_contents/3_R0604.pdf))。行き止まりの長さ35 mは、幅6 m未満の行き止まりの道を認める条件による([建築基準法施行令第144条の4](https://www.city.nagoya.jp/jigyou/toshikeikaku/1018015/1018021/1018056/1018469/1018470.html))。古い密集地(墨田区京島)、少しずつ埋まった郊外(練馬区)、分譲地(越谷市)の[地理院地図](https://maps.gsi.go.jp/)の写真を見比べると、幹線は斜めに交わり、区域ごとに道の向きが変わり、古い町の路地は角で折れるより緩く曲がり続ける。形の割合、傾き、散らし方はこの見比べで決めた値である。

| 操作 | 状態 | 結果 |
|---|---|---|
| LayStreets | 何もない範囲 | 全部を引く |
| LayStreets | 既存の道路がある | 「道を横切って引く」の決まりでつなぐ |
| LayStreets | 1本が拒否された | その1本を抜かし、残りを続ける。拒否した数と最初の理由を返す |
| PlanStreets | 範囲が街区1つより小さい、輪郭に引っ込んだ角がある、輪郭が時計回りか自分と交わる、断面がない、作り方の割合が全部0 | 拒否し、何も引かない |
| LayStreets | 曲がる街路の一部が拒否された | つながる残りは、つながる所まで引く。拒否した部分を返す |
| 取り消し | 引いた後 | 引いた街路を全部まとめて取り消す。後の操作があれば、先にそちらが戻る |

引いた後の街路は、手で引いた道路と区別しない。生成したことを示す値は保存しない。

`planned_streets_are_drawn_as_by_hand`、`streets_turn_inside_the_blocks_they_part`、`streets_fill_an_area_of_any_convex_shape`がこの節を検証する。

## 広場

`RoadArea`は、外周の輪1つと島の輪を持つ。操作は`AddRoadArea`、`EditRoadArea`、`RemoveRoadArea`の3つで、`EditRoadArea`は広場の値全体を置き換える。

輪は、角の点を反時計回りに並べる。点は位置と丸みの半径を持ち、その点から次の点までの辺の口と停車位置の並びも持つ。時計回りで渡された輪は、保存する前に並べ直す。

口は、行き止まりの道路の端が辺の外側にあり、辺を向いている所にだけ開く。道路の外端は辺の線までまっすぐ延び、縁石は道路の`corner_radius_m`で丸める。道路の端から車道の縁の線までの長さで収まらなければ、収まる半径まで小さくする。

| 縁の形 | 縁石 | 敷地との境 |
|---|---|---|
| 歩道がある縁 | 角の半径で丸める | 点の位置でとがったまま折れる |
| 歩道がない縁 | 同上 | 縁石と同じ中心で丸める |
| 口の両端 | 道路の縁石へ丸くつなぐ | とがったまま折れる |

道路と縁で断面の形が違うときは、異なる断面の角と同じ決まりで線を対応づける。

| 操作 | 状態 | 結果 |
|---|---|---|
| AddRoadArea、EditRoadArea | 輪の点が3つ未満、輪が自分やほかの輪と交差する、島が外周の外にある | 拒否し、何も変えない |
| AddRoadArea、EditRoadArea | 口のnodeが行き止まりでない、ほかの広場の口である、地上の道路でない | 拒否し、何も変えない |
| AddRoadArea、EditRoadArea | 道路の端が外周の中にある、辺を向いていない、口どうしか口と角が重なる | 拒否し、何も変えない |
| AddRoadArea、EditRoadArea | 口が3つ以上 | 拒否する。今の範囲外 |
| EditRoadArea | 存在しない広場 | 拒否し、何も変えない |
| MoveNode、EditSegmentShape | 口の道路 | 口だけを作り直す。外周の点と島は動かない。口が開けなくなれば操作を拒否する |
| 道を足す操作 | 口のnodeへつなぐ、口の端から延ばす | 拒否し、何も変えない |
| DeleteSegment | 口の道路を消す | 口をなくし、辺をふさぐ。広場は残り、最後の口なら消えた端の高さで水平になる |
| SplitSegmentAtDistance、AddLane、EndLane、断面の変更 | 口の道路 | 口に付いたまま、新しい断面で作り直す |
| 断面の編集 | 広場の縁が使っている | 広場も作り直す |
| 道を足す操作 | 広場の上を通る | 判定しない。重なって描かれる |
| Save、Load | 広場がある | 保存する。広場を保存する前の道路は、広場なしで開く |
| 取り消し | 広場を変えた後 | 広場を変える前へ戻す |

| 停車位置の並び | 描き方 |
|---|---|
| 縦列 | 縁に平行な線1本と、台数+1本の仕切り |
| 斜め | 縁から指定の角度で、台数+1本の仕切り |
| のこぎり形 | 縁を台数ぶん刻む。車は刻みの斜めの縁に沿って止まる。1台ごとに外側の線と前後の線を引く |

のこぎり形は島の縁だけに置ける。外周を刻むと敷地の境まで刻まれるためである。

並びが辺に収まらないとき、丸めた角か口にかかるときは拒否する。車の向きは辺の向きと同じとし、逆向きも選べる。

`an_area_joins_the_roads_that_open_into_it`、`an_area_refuses_what_it_cannot_hold`、`an_area_outlives_its_roads`、`vehicles_stand_along_an_area`がこの節を検証する。

## 角ごとの隅切りの指定

`SetCornerCut`は、交差点の角を1つ選び、敷地の角を切るかどうかを決める。値は、交差点から外を見て左にある角として、道の口の`ApproachGeometryOverride`に保存する。

| 指定 | 歩道のない角 | 歩道のある角 |
|---|---|---|
| 自動 | `architecture.md`の「隅切り」。対象外の角は`corner_radius_m`で丸める | 歩道が細くなる分だけ切る。狭い生活道路が歩道のある道路へ出る角は「なし」と同じにする |
| なし | 道路の外端を交点まで延ばして直角に折る | 敷地の線を交点まで延ばす。縁石の丸みは、角の歩道が半分残る大きさまでにする |
| あり | 道路の格と幅によらず底辺2 mで切る | 少なくとも底辺2 mで切る |

| 操作 | 状態 | 結果 |
|---|---|---|
| SetCornerCut | 2本の道の間に敷地の角がある | 保存する。同じ値なら何も変えない |
| SetCornerCut(自動) | 指定がある | 指定を消す |
| SetCornerCut | 角がない(まっすぐ続く側、交差点でないnode) | 拒否し、何も変えない |
| SetCornerCut | 短い道路で収まらない | 切り口を収まる長さまで小さくする |
| MoveNode、断面の変更 | 指定がある | 保つ。角がなくなれば自動と同じに描き、戻れば効く |
| 道の追加 | 指定した角を2つに分ける | 保存した口の左の角に残る |
| SplitSegmentAtDistance | 指定がある | 交差点側の区間へ移す |
| DeleteSegment | 指定を持つ道を消す | 一緒に消す |

`the_cut_of_a_corner_can_be_chosen`がこの節を検証する。

## 線の状態

境界に沿って途切れずに続く線を1本と数え、形と長さで分ける。1周期は破線の長さと間隔の和とする。

破線の位置は、線ごとではなく区間ごとに決める。区間の長さは、路面の端からではなく、両端の節の間で測る。その長さに入る周期の数を四捨五入で整数(1以上)にし、両端を間隔の半分で終える。破線の長さは変えず、間隔で合わせる。1周期に規定の長さの6割を超えて塗ることになる短い道だけは、破線も縮める。位置は中心線の距離で測るので、同じ区間の車線境界線と中央線の破線は、始まりと終わりが横に並ぶ。

交差点を通り抜ける線と、折れ曲がりの中の線は、節で2つに分け、それぞれ自分の側の区間の割り付けを続ける。口で切れた破線は、口の向こうの線が残りを塗るので、半分より短くても塗る。こうすると、脇道がいくつ付いても、破線と間隔は大通りに沿ってそのまま続く。

| 状態 | 定義 | 描き方 |
|---|---|---|
| `L0` | 線がない、または隣の車線の幅がなくなっている | 描かない |
| `L1` | 実線1本 | 端から端まで |
| `L2` | 実線2本 | 境界から両側へ等しく離し、端から端まで |
| `L3` | 破線で、線の範囲に破線が半分以上掛かる | 区間の位置のまま塗り、線の端で切る。半分より短く残る破線は塗らない |
| `L4` | 破線で、そこまで掛かる破線がなく、線がその先へ続かない | 破線を1つ、線の中央に置く。両端の空きとの割合を保って縮める |

区間の両端が間隔の半分なので、続く道路では、節の前後で1つの間隔になる。隣の区間の割り付けは読まない。

| 線の端 | 中央線と車線境界線 | 外側線 |
|---|---|---|
| 行き止まりの端 | 道路の端で終わる | 同じ |
| 折れ曲がりでつながる道 | 曲がりの中も同じ形で続ける | 同じ |
| 交差点で停止線がある | 停止線で終わる | 角を回って隣の道へ続く。横断歩道の上だけは描かない |
| 交差点に横断歩道があり、外側線が角を回らない | 上と同じ | 横断歩道の手前で終わる。横断歩道と交差点の間に短い線を残さない |
| 交差点で停止線がない | 口で終わる | 同じ |
| 交差点を通り抜ける道 | 交差点の中も同じ形で続ける。破線は節の前後の区間の割り付けを続け、実線は口から口までを1本と数える | 口の間の角を回る |
| 車線が増える、減る | 車線の幅が出た所で始まり、なくなる所で終わる | 新しい外側へ移る |
| 途中で線の形が変わる断面の切り替え | その位置で前の線を終え、新しい形で始める | 同じ |

| 操作 | 線の結果 |
|---|---|
| 道を引く、動かす、分割する、つなぐ | 長さから割り付け直す。保存するのは形だけで、割り付けは保存しない |
| 線を消す、付ける | 向かい合う車線の間は中央線、同じ向きの車線の間は車線境界線として付ける |
| 車線を足す | 足した車線との間は、呼び出し側が渡した形の線にする |
| 保存して開く | 同じ形に戻る。寸法を持たない保存は、描かれていた幅の実線1本として開く |

停止線は、交差点へ向かう車線にだけ引く。向かう車線は`LaneBand`の向きで決め、道路の左右から決めない。左側通行と右側通行の違いは、断面の車線の並びだけである。

| 道 | 停止線の範囲 |
|---|---|
| 中央線か中央分離帯がある | 向かう車線の幅 |
| 中央線がなく、両方向に走る | 向かう車線の側の端から、車道の半分まで。半分が1.8 mより短ければ1.8 mまで、車道がそれより狭ければ全幅 |
| 一方通行 | 車道の全幅 |

1.8 mは車1台の幅である。幅の違う細い道の航空写真で、停止線は道幅の5割と8割を占めていたが、長さはどちらも車1台ほどだった。基準の本文では、中央線のない道の範囲を確かめていない。

中央線のない細い道は、向かい合う2つの`LaneBand`が1本のstripを分け合う形で保存する。1つだけなら一方通行である。

「止まれ」の字、菱形、十字とT字は、停止線と同じく保存せず、毎回作る。

| 操作 | 字と印 |
|---|---|
| 交差点や道を動かす | 塗るかどうかは変わらない。位置だけが付いて動く |
| 断面を変える | 新しい格と幅で、停止線から決め直す |
| 道が短くなる | 字は離れを1 mまで詰め、次に7割へ縮め、それでも入らなければ消える。菱形は入る数だけ残る |
| 道が増えて信号のある交差点になる、止まる口の指定を変える | 字は止まれで止まる口だけに残り、信号のない横断歩道と菱形は消える |
| 分割する | 新しい交差点は、集まる道の格と幅で決める |
| 取り消す、保存して開く | 同じ形に戻る |

### 物が立つ所の線

路面に立つ物の所では線を引かない。線の塗られる幅に物の太さが掛かるか、間が0.1 mより狭ければ、その前後0.1 mまでを空ける。重ねて塗った線は実際の道にはなく、柱の根元が線に埋もれて見えるためである。0.1 mは見た目で決めた値である。

何がどこに立つかを道路は知らない。`BreakLinesAround`が、呼び出し側の渡す位置と太さから、途切れる線のある区画だけを描き直して返す。道路の本体は変わらず、保存もしない。物が動く、消える、取り消される、開き直されるときは、そのたびに今の位置から求め直すので、線も戻る。

柱の根元の舗装を打ち直した跡は、`PatchesAround`が同じ約束で返す。呼び出し側は区画、位置、太さ、広さ、新しさを渡す。

| 線 | 物が掛かる所 |
|---|---|
| 外側線、中央線、車線境界線、停止線、人が引いた線 | 途切れる。残りが0.3 mより短ければ塗らない |
| 破線 | 割り付けは変わらず、掛かる所だけ欠ける |
| 横断歩道、面で塗る表示 | 変わらない |
| 立体交差で上や下を通る線 | 高さが1 m以上違えば変わらない |

`lines_stop_short_of_what_stands_on_them`がこの節を検証する。

`every_line_state_is_painted`、`broken_lines_run_on_past_side_streets`、`broken_lines_of_a_road_keep_one_rhythm`、`traffic_on_either_side_stops_on_its_own_half`がこの節を検証する。

## Simple path

- 単独segmentとdegree 1終端はjunction接続準備を要求しない。
- `ApproachKey`と`ConnectionGate`はdegree 2以上の明示接続nodeだけに生成する。
- auto値とmanual overrideは`resolve_connections`内で合成する。degree 1 endpoint overrideはunsupported。
- segment内部の通常曲線は`CanonicalAlignment`とSectionEvaluationから直接生成し、junctionsへ渡さない。
- `RoadGraph -> generate_road`の一回で必要な派生物を生成し、操作履歴や事前tableの有無で段階経路を変えない。

## Approach geometry override

- `ApproachKey = node_id + segment_id + endpoint_role`だけを識別情報とする。
- setbackはnodeからsegment内部方向への非負距離。startは`distance=setback`、endは`distance=length-setback`。
- 接続segmentの可否を固定最小長では決めない。各接続が必要とするsetbackがsegment内へ収まり、両端gateが重ならない場合は短いsegmentも受け入れる。
- 1 intervalの両端が既存道路を指す場合は、`AddSegmentBetween`が両端を同じEditPlanで解決する。segment内部を指す端は明示距離でsplitし、新segmentと両端connectionを1回の`generate_road`で検証してからcommitする。片端だけ先にcommitしない。同じsource segment内の2点を結ぶ操作は本項の対象外で`unsupported`とする。
- lateral shiftはresolved approach lateral方向を正とする。
- manualフィールドだけを`ApproachGeometryOverride`へ保存する。auto setback / auto lateral shiftは保存しない。
- resetフィールドで該当manualフィールドを消し、全フィールドがAutoになったoverride entityは削除する。
- segment削除では該当segment/nodeのoverrideを同じOperationPlanで削除する。
- segment splitでは元segment外側endpointのoverrideだけを新しい外側segmentへID mappingし、内部nodeへ複製しない。

## P2 transition semantics

- `DistanceRef::FromStart(d)`は`d`、`FromEnd(d)`は`length-d`、`Ratio(u)`は`length*u`に解決する。
- 解決後は`0 <= start < end <= length`を満たす。満たさなければ検証で正本を変更しない。
- transition前は`from_template`、transition後は`to_template`、区間内は線形補間する。
- `anchor`は補間中に固定する断面基準で、Center / LeftEdge / RightEdge / 明示BoundaryIdのいずれか。
- lane幅は`LaneBand`のsemantic境界間隔であり、marking幅を含めて増減しない。同じ`LaneId`は継続して
  lateral rangeを補間し、targetだけのIDは出生、sourceだけのIDは消滅する。出生・消滅位置は継続laneの
  明示ID対応またはstrip外端から一意に解けるedgeだけを使い、配列順・横位置近接から推測しない。
- lane allocationと物理strip幅は独立に補間する。target断面のouter edgeが同じならshoulderやmedianの余地を
  laneへ再配分でき、outer edgeが移動するtargetなら道路も拡幅する。`keep_gutter`等の固定modeは持たない。
- 同じ`LaneId`のsurface stripまたは進行方向が変わる場合、中間laneが重なる場合、出生・消滅edgeが一意でない
  場合はunsupportedとする。進行方向変更をlane数変更へ暗黙に混ぜない。
- `AddLane`は方向と側から外側laneと固定境界をCoreで一意に解決する。laneの外側順はstrip順とstrip内のlane範囲から決め、1 laneが1 strip全幅を占有することを要求しない。固定境界は選択側から内側へ探索し、利用者へ境界IDを要求せず、固定境界内側の既存laneを移動しない。
- `AddLane`はgenericな断面遷移を作る既存の便利操作であり、laneモデルそのものではない。現在の操作契約は
  既存laneを維持し、選択した外側へ新しいlaneと必要な物理strip幅を追加する。固定外形内の再配分、lane減少、
  direction変更を`AddLane`のmode追加で表現しない。
- `AddLane`がjunction approachへ到達した場合、追加laneはgateで意図的に終了する。AddLaneは3/4-way junctionの接続先を横順やlane数から推測せず、不足する`LaneConnection`や`BoundaryContinuation`を追加しない。交差点内へ通したいlaneは明示topologyで保存する。
- `ADD LANE`の操作入力は、同一corridor上の変化開始と3車線完成位置を明示した`SegmentPosition`で指定する。Viewerはgraph nodeや追加の終端入力を要求しない。Coreが各位置をcorridor累積距離へ解決し、開始から完成への向きで操作方向を決める。
  taperは1 segment内だけに作る。segment境界を跨ぐtaperは、partialテンプレートを複数生成せずunsupportedにする。完成断面は操作方向のcorridor終端まで維持する。transitionとsection変更は一回の`generate_road`で検証してからcommitし、途中状態を公開しない。reversed corridorではCoreがsegment localのfrom/toへ正規化する。
  追加lane幅だけを0から指定幅へ単調に増やす。断面全体を再中心化しない。幅の出どころは次で決める。

  | 新しい車線の隣 | 幅の出どころ |
  |---|---|
  | 分離帯で、車線の分を引いても1 m以上残る | 分離帯を細くする。道路の外端は動かない |
  | 分離帯だが、残りが1 mより細くなる | 道路を広げる。外側のshoulderとcurbを外へ移す |
  | 分離帯でない | 同上 |

  1 mは道路構造令の第4種の中央帯の幅である。`a_turning_lane_comes_out_of_the_median`が検証する。
- `EndLane`は選んだ向きと側の一番外の車線を、変化開始から完了までに幅0へ絞り、その先をなくす。`AddLane`のmodeにはしない。
  位置の渡し方、taperを1 segment内に作ること、固定する境界の決め方は`AddLane`と同じにする。なくした断面が登録済みの断面と同じなら、それを使う。車線の幅を隣の分離帯へ戻した断面が登録されていれば、そちらを使う。`AddLane`が分離帯から取った幅は、これで元へ戻る。

  | 状態 | EndLane |
  |---|---|
  | 一番外の車線の内側に、同じ向きの車線がある | 絞る |
  | その向きの車線が1本だけ | 拒否する |
  | 内側との境が車線境界線でない、または帯を2本の車線で共有する | 拒否する |
  | 先の区間に同じ`LaneId`がある | その区間からもなくす |
  | 先の区間に同じ`LaneId`がない | その手前で終える。それより先は変えない |
  | 途中の区間に断面遷移がある | 拒否する |
  | なくなる端を指す`LaneConnection`と境界のつながり | 同じ操作で消す |

- 加速車線と減速車線は、`AddLane`、ランプの接続、`EndLane`を並べて作る。専用の型は作らない。
- 対応範囲はforward/reversedを含むcorridor上の3点選択で、taperは1 segment内、完成断面の維持は複数segmentを跨いでよい。transitionを持つsegmentに別のtransitionを重ねない。競合は具体的な検証として拒否する。
- element対応はIDで行う。出現は`TaperIn`、消滅は`TaperOut`または`EndCap`を明示する。
  現在の`RoadLayoutTransition.rules`は出現/消滅stripの許可を検証する補助正本であり、同じ`LaneId`や同じstrip IDの補間幾何はfrom/toテンプレート差分から決まる。新しいtransition意味を追加する前に、rulesへ意味を増やすかfrom/to差分へ寄せるかを監査する。
- 1 segmentに同時に接続できるtransitionは1個。短距離多重transitionはP2非対象。
- 異なるendpoint sectionでも、共通lane識別情報とsemantic sideを一意に解決できる接続は同じ
  `resolve_connections`経路で生成する。degree 2とjunctionで別のsection互換規則を持たず、carriageway edgeと
  road outerを固定し、中間side faceの不足はcarriageway edgeで幅0へ退化させる。laneまたは境界の対応が
  一意でない場合だけ明示topologyを要求し、操作preflightは断面を再評価しない。

## P2 marking semantics

- 境界markingは`DerivedSegment.sections`の境界ID / `AutoMarkingPolicy`を唯一の入力とし、emitはsection ruleを読まない。
- ManualLineMarkingのPathとManualAreaMarkingのframeは所有元segmentの局所座標 `(distance, lateral)`。
  ManualAreaMarkingは`rotation_rad`を持ち、0は所有元segmentの距離方向を意味する。
- 自動線は`DerivedMarking`へ導出してからmesh化する。segment、junction、manualの所有元の境界はgateとmanual entity IDで決め、位置近接で再bindしない。
- 保存するのはlocal値で、world meshだけを派生する。segment alignment編集時はlocal値を維持して再導出する。
- 境界への線要求は`BoundaryProfile.marking`と、carriageway `RoadLayoutStrip`の`LaneSideMarkingPolicy`だけ。
  lane side要求は要素順序で隣接する`BoundaryProfile`へ解決し、断面外端側の要求は外端の境界へ解決する。
- 同一境界への複数要求は、role / style / 幾何ruleが一致する場合だけ1本へ統合する。
  一致しない要求はunsupportedとし、暗黙の優先順位を持たない。
- 車線増減では、境界IDが継続する線はContinue、出現する線はBegin、消滅する線はTerminateとする。
  隣接band幅が退化している区間には線を出さない。
- transition前後で境界IDのroleが変わる場合、および`TransitionAction::kUnsupported`がmarking付き要素を
  指す場合はunsupportedとする。近い新境界へ自動でrebindしない。
- junction markingのうちCenterLineとLaneSeparatorはdefaultでgate終了し、`JunctionMarkingOverride`で明示した場合だけ交差点内接続を作る。shoulderを区切るCarriagewayEdgeは、隣接する2 approachの対応境界でrole/styleが一致する場合、sidewalkと同じjunction perimeter curveへ自動接続する。片側に線がなければgateで終了し、明示`BoundaryContinuation`があるendpoint pairへ自動線を重ねない。
  targetは明示IDのみで、最寄り・正面・角度差から推測しない。

### 操作 x marking状態

| 操作 | policyなし | 境界policyあり | lane side policyあり | 競合要求 | suppressionあり |
|---|---|---|---|---|---|
| EditRoadLayoutTemplate (境界policy) | supported | 置換 | 一致すれば統合 | unsupported | supported (自動線は非生成のまま) |
| EditRoadLayoutTemplate (lane side policy) | supported | 一致すれば統合 | 置換 | unsupported | supported |
| 保存された`AutoMarkingOverride` | 検証 (track不在) | supported | supported | - | 冪等 |
| 保存された`JunctionMarkingOverride` | supported | supported | supported | - | supported |

## Lane topology authority

- `LaneId`と`BoundaryId`は、segmentが参照する断面テンプレート内のstable識別情報である。横方向の配列indexは識別情報ではない。
- lane endpointは`LaneEndpointKey(segment_id, lane_id, endpoint_role)`、境界endpointは`BoundaryEndpointKey(segment_id, boundary_id, endpoint_role)`で指定する。
- 確定したlane接続は`LaneConnection`、境界継続は`BoundaryContinuation`として保存する。world位置や近さから保存接続を再構成しない。
- `LaneTravelDirection`はsegment正本方向に対する`AlongSegment` / `AgainstSegment`であり、接続時の方向整合に使う。
- `LaneConnection.source`はsource laneの退出端、`target`はtarget laneの進入端でなければならず、両端は同じ`RoadNodeId`を共有する。
- Continuation / Transitionは一対一、Splitは同一sourceから複数target、Mergeは複数sourceから同一targetを許可する。JunctionMovementは明示された複数movementを許可する。同一source-targetの重複は常に検証rejectする。
- `BoundaryContinuationKind`も同じ多重度契約を持つ。Continuationは一対一、Splitは同一sourceから複数target、Mergeは複数sourceから同一targetだけを許可する。
- 同一surface strip内のlane lateral intervalは重複させない。vector順は識別情報に使わず、横方向順序はintervalから検証する。
- 高速道路、出口、合流専用の正本型を追加せず、車線追加、分岐、合流、交差点movementを同じ接続型で表す。
- lane center接続からshoulder、車道端、白線の継続を推測しない。必要な境界接続は別に明示する。
  異なる断面を接続する場合も、source laneとtarget laneをIDで明示しない操作はunsupportedのままとする。
- LaneConnectionからapproach全体のauto lateral shiftは導出しない。laneごとに必要な横方向差は`DerivedLanePath`や明示topologyの幾何で処理し、junction全体やapproach全体をunsupportedにしない。approach lateral shiftはmanual overrideだけが変更できる。
- Splitの`DerivedLanePath`はsource lane centerからbranch lane centerへG1接続する1本のBezierで、endpoint接線と
  横・長手方向の単調性を検証する。mainline Continuationはbranchのために曲げない。
- branchへ明示した2本のBoundaryContinuationから有限なseparation areaを派生する。lane centerから境界を推測しない。
- Mergeはbranch lane centerから明示したmainline lane centerへG1接続する。laneごとの接続pathを作り、mainline approach全体を横移動させる入力にはしない。
- 対向断面のbranchは選択した`LaneEndpointKey`と境界だけをSplitへ載せる。反対方向laneはContinuationのまま維持し、median境界をbranchへ暗黙流用しない。
- `JunctionMovement`はdegree 3〜6のjunctionでだけsupportedとする。同一source laneから複数target laneを明示できるが、source退出・target進入・同一nodeを満たさない接続は検証、junction以外へのmovement指定はunsupportedとする。
- movement幾何はsource/target gate上のlane centerをG1 cubicで結ぶ。直進のminimum radiusは正の無限大を許可し、turnは有限かつ正のradiusを要求する。
- Split/Mergeの接続白線は対応する`DerivedBoundaryPath`へ追従する。Splitではsource marking policy、Mergeではtarget marking policyを接続区間へ使い、線専用の自由Bezierやlane centerからの境界推測を行わない。
- ViewerのAddLaneは方向・側、変化開始位置、3車線完成位置を順に選択し、raw `SegmentPosition`をCoreへ渡す。same-corridor / distinct-position / one-segment taper validityはCoreが判定する。既存nodeや追加の終端入力を要求しない。開始から完成への向きでユーザーの操作方向が決まり、完成断面はその方向のcorridor終端まで維持される。開始と完成が別segmentの場合は現在unsupportedで、ユーザーは同じsegment内にtaperを置く。固定する断面境界または外端はCoreが決める。raw lane/boundary/template IDは通常UIへ出さない。BranchLane / MergeLaneはCore payloadのlane pathをhoverし、選択した`LaneEndpointKey`をpreviewと確定の両方へ同一値で渡す。
- AddLaneのdirectionは車線の走行方向であり、3点選択の操作方向ではない。sideはcorridor方向を基準とする。`DirectedSegmentRef.reversed`ではCoreがsegment localのdirection、side、transitionのfrom/toへ正規化し、同じ操作意味を維持する。
- Viewerはlane/boundary接続先や接続幾何を推測しない。AddLaneのpointer previewは選択位置と影響範囲の軽量guideだけで、全Core generationを行わない。確定失敗時は選択を維持し、理由を一度表示する。
