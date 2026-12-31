# Road architecture

この文書は`city::road`のarchitectureを定義する。P0-P2テストの通過だけでは設計準拠を意味しない。現行実装を根拠に未定義の意味を補完せず、下記の担当箇所と依存方向を維持する。

共通契約は`../architecture.md`、操作×状態は`operation_semantics.md`、対応範囲は`supported_operations.md`、対象外と将来の範囲は`backlog.md`を参照する。日本の街路と街の生成へ広げる計画と進め方は[street_design.md](street_design.md)にある。計画のうち、まだ実装していない項目は契約ではない。

## Naming

生成系の動詞は`../architecture_naming.md`に従う。roadの派生生成入口は`generate_road`であり、`derive` / `resolve` / `emit` / `validate`を責務の名前として使う。

road固有の名詞(`RoadNode`、`RoadSegment`、`RoadLayoutTemplate`、`RoadLayoutTransition`、`Junction`、`ConnectionGate`、`ApproachKey`、`Marking`)はwireへ揃えない。

## State ownership

### Input

- Straight / Curvedなどのtool mode
- viewport click、drag中handle、preview point
- snap結果の`segment_id + segment_distance_m`または`node_id`
- section、transition、marking、policy操作request

tool modeとpreviewは保存しない。adapterはrequestへ型変換するだけで、接続、transition action、ID、fallbackを決めない。

### Authoritative

- `RoadNode`: ID、確定XY位置、標高、地面に従うかどうか。segment endpointの水平位置とendpoint elevationの唯一の正本
- `RoadSegment`: 局所編集単位のID、endpoint node ID、局所`SegmentShape`、section timeline参照
- `RoadCorridor`: 共通道路定義を参照する方向付き`RoadSegment`列。分岐を含まない
- `SegmentShape`: endpointから出るhandle vector、内部knot、内部handle。endpoint座標は持たない
- `SegmentShape.intent`: tool由来の編集意図。Straightはnode移動時のlinear handle再導出とinspectionだけに使い、generation / emitの別経路を作らない
- `RoadLayoutTemplate`と`RoadLayoutTransition`の意味入力
- `LaneBand`: テンプレート内で安定した`LaneId`、所属surface、横方向範囲、segment正本方向に対する進行方向
- `LaneConnection`: `LaneEndpointKey(segment_id, lane_id, endpoint_role)`間の確定した車線接続
- `BoundaryContinuation`: `BoundaryEndpointKey(segment_id, boundary_id, endpoint_role)`間の確定した境界継続
- manual markingの所有元IDとowner-local distance / lateral値
- surface / marking style識別情報は`SurfaceStyleId` / `MarkingStyleId`で保存する
- ユーザーが明示した`NodeConnectionPolicyOverride`
- 新規道路作成時に確定した`RoadSegment.corner_radius_m`
- next ID状態

`RoadSegment`へendpoint座標やendpoint elevationを保存しない。一回で確定したPathは一つのsegmentとして複数spanを持てる。確定済みsegmentの延長は新segmentを作り、既存shapeへspanを追記しない。degree 2 nodeは明示的な確定境界として正当であり、同一道路定義でも自動統合しない。

自動junctionの存在、connection kind、gate、setback、meshは保存しない。corner radiusはsegmentごとの作成時設定として保存する。共有テンプレートにはせず、sidebarの変更も既存道路へ遡及させない。

### 断面カタログの所有

道路製品として提供する断面の一覧、幅・勾配・路面・車線・境界・白線の具体値、表示名、並び順、初期選択はWebが所有する。正本は`web/src/road_templates.ts`。Coreは`RoadLayoutTemplate`型、その検証、ID採番、保存、生成、共有テンプレート編集を所有し、具体的なpreset catalogueは持たない。

各presetのjunction corner radius初期値もWebが所有する。新規道路へ渡された後は`RoadSegment.corner_radius_m`が正本となり、splitは元segmentから、corridor延長は終端segmentから継承する。junctionでは隣接approach pairごとに小さい保存値を丸みの上限として使い、作成順、平均、connection全体の固定fallbackへ畳み込まない。

- 新規workspaceはWebが各presetを`AddRoadLayoutTemplate`へ渡し、返ったIDを保持する。
  Web側のpreset keyはCoreへ渡さず、保存もしない。
- 既存workspaceのLoadは保存済み`layout_templates`をそのまま使う。Web presetを再注入せず、
  保存済みの寸法をWebの最新値へ更新しない。Web presetの定義を変えても既存archiveは変わらない。
- 表示名はWebがそのworkspaceで登録したIDに対してだけ持つ。Loadで入った断面やADD LANEが
  派生させた断面はIDで表示する。表示名とpreset keyは`SavedRoadGraph`へ保存しない。
- ADD LANEが作る変更後断面はCoreが作る。これはWeb presetではない。
- テンプレートIDは互換性判定に使わない。接続可否はendpointの実断面で判定する。

街路網の等級ごとの街区の大きさ、使う断面と割合もWebが所有する。正本は`web/src/street_kinds.ts`。Coreの`PlanStreets`は渡された等級から引く街路の一覧を作るだけで、道路の状態を読まない。`LayStreets`がその一覧を公開の追加操作へ渡す。

広場の最初の大きさ、島の大きさ、停車位置の寸法もWebが所有する。正本は`web/src/road_areas.ts`。

`RoadState`は断面を持たない状態から始まる。存在しないテンプレートIDで道路を作る要求は従来どおり明示的に失敗し、Coreが既定断面を補うことはない。

### Vertical profile

roadは水平線形と縦断を分ける。`SegmentShape`と`Path`はXY上のhorizontal alignmentであり、道路を一つの3D Bezierとして保存しない。vertical profileは、両端のnodeが決めた高さと勾配を、一定勾配と縦断曲線で結ぶ。何にもつながらない端は道路の勾配のまま終わる。

nodeでの高さと勾配は、つながる道路の種類で決まる。

- 2本がつながるnodeでは、両側の一定勾配の平均を共有する。曲がり角も同じで、道路は角を通りながら上る。
- 3本以上の交差点は1枚の平面(`JunctionPlane`)に載る。格の高い2本、同じなら広い2本、同じならまっすぐな2本を通す道とし、その勾配を平面の傾きにする。通す道は横に傾かない。
- 残る2本も向かい合って通り抜けるなら、両方の勾配から平面を決める。格が同じ場合は、平面の傾きが合成勾配の上限を超えたときに両方を緩める。格が低い場合は、通す道の横の傾きを2%までにする。
- ほかの道は平面に載って付く。横にも傾き、口の手前に6 m以下の緩い区間を持つ。残りの勾配が格の上限を超えるときは、緩い区間を短くする。

平面はnodeの標高と、つながる道路の両端の標高だけから決める。1つのnodeを動かした影響は、隣のnodeにつながる道路までで止まる。

交差点の形は平らな状態で作り、最後に平面へ載せる。傾いたgateの間で高さを補間すると、面から外れるためである。

endpoint elevationはnodeだけが所有し、segment、section、derived sample、meshへ重複保存しない。segmentはnodeの間で勾配が変わる点(`GradeBreak`)だけを持つ。

地面の高さは`Ground`(位置から高さを返す関数)として`RoadState::UseGround`で受け取る。保存せず、terrainにも依存しない。`operations/ground_fit`が操作の中で一度だけ読み、結果をnodeの標高と`GradeBreak`へ保存する。Generateは地面を読まない。地面を直しても、次にその道路を操作するか`FitToGround`を呼ぶまで路面は変わらない。

生成側はsegment distanceごとに3D road frameを導出する。frameは`position`、`tangent`、`lateral`、`normal`を持つ。`position.xy`はhorizontal alignment、`position.z`はvertical profileで決まり、`tangent`はhorizontal tangentにlongitudinal gradeを合成した3D方向である。

`lateral`は、交差点の平面が残した横の傾き(`RollEasing`)を持つ。口から離れるにつれて水平へ戻る。`normal`はtangentとlateralから決まる基準上方向である。曲線部の片勾配はまだ持たない。

asphalt、sidewalk、shoulder、median、curb、L-gutter、BoundaryProfile、marking、lane pathは同じroad frameを使う。断面profileの`height_m`とcross slopeはframe上のlocal heightであり、world Zへ直接固定しない。

概念上は`vertical profile elevation + section/profile local height`がsurface位置になる。longitudinal grade、cross slope、交差点が残す横の傾き、将来のbankingは別概念として扱い、cross slopeを縦断勾配の代用にしない。

splitはsplit前vertical profileをそのsegment distanceで評価し、新しいRoadNodeの`elevation_m`へ保存する。branchをsegment途中から作る場合も、split nodeとbranch free endpointのdefault elevationはsource segmentの評価値を継承する。

corridor extensionは既存終端node elevationを新segment startへ継承し、end elevation指定がなければ水平延長として同じ値を使う。Add Laneは断面幅とlane topologyだけを変え、node elevationやsegment vertical profileを変更しない。

接続はnode共有だけで決まる。道を足す操作は、同じ高さの道を横切る場所にnodeを作って両方の道を結ぶ。条件は[operation_semantics.md](operation_semantics.md)の「道を横切って引く」にある。保存した後の道路から、位置の近さやXY上の交差でつながりを推測することはない。高さが違う道路は結ばず、立体交差のまま残す。junction / connectionのgateはapproachの3D frameから得る。

切土、盛土、擁壁は[terrain](../terrain/architecture.md)が導出する。roadは区間と接続ごとに`RoadFootprint`を渡す。中身は地面を隠す範囲(凸な多角形)と、地面が合わせる外側の縁(道路の外を右に見る折れ線)である。端がつながっていない区間は、端も縁に含める。

道路の外に立つ物には、敷地との境の線だけを渡す。区間の左右は`RoadEdge`、角は隣り合う2本をつなぐ`RoadCornerEdge`とする。交差点の口には線がない。`RoadEdge`の各点は中心線に沿った距離を持つので、縁の上の場所は道の端からの距離で表せる。`RoadState::last_splits`は直前の操作が分けた区間を返し、区間のIDで物を持つ側はこれを読んで付け替える。道路は、縁に何が立っているかを知らない。塀などは[roadside](../roadside/architecture.md)が持つ。

### 構造

`RoadStructure`は、区間が地上にないときに、道の外側へ足す形と地面との関係を持つ。種類は高架、掘割、トンネルの3つで、種類が決めるのは地面との関係だけである。形は`contour`が決める。

`contour`は、道の外端で路面の基準の高さにある点から始まり、外向きの離れと高さの列で表す。最後の点は外端の真下か真上に戻る。基準の高さは断面の`height_m`が0の高さで、歩道や縁石の段は含まない。

| 判断 | 担当 | 入力 | 出力 |
|---|---|---|---|
| つながる場所の構造、各approachの先にある構造 | `resolve_connection` | graph | `ResolvedConnection`、`ResolvedApproach` |
| 床版、壁高欄、トンネルの壁と天井 | `generation/structure` | 導出済みの区間と接続 | mesh |
| 地面へ渡す範囲 | `generation/structure` | outline、構造 | `RoadFootprint` |
| 橋脚の位置、上下の空き | `generation/overpass` | 升目、上下の部分 | `DerivedPier`、`DerivedHeadroom` |
| 橋脚の下端、形 | viewer | `DerivedPier`、地面 | 描画 |

高架とトンネルの縁には、道端の物が付く線(`RoadEdge`)を出さない。

bankingは別課題である。

`RoadNode.elevation_m`はauthoritative archiveへ保存する。evaluated Z sample、3D frame、mesh vertex Z、lane path point Z、marking ZはDerivedであり保存しない。

### Coreに残す具体値と、その理由

断面カタログを外した後もroad Coreは数値を持つ。所有権を次で区別する。

| 値 | 場所 | 分類 | Coreに残す理由 |
|---|---|---|---|
| `builtin_surface_styles` / `builtin_marking_styles` | `common_types.hpp` | 意味語彙 | archiveが保存するのはstyle IDであり、これが路面と線の同一性そのもの。表示上のmaterialはWebが`road_material_key`で解決する |
| 停止線と横断歩道の間の最小の空き 0.3 m | `generation/markings.cpp` | 成立条件 | これより近いと2つの線が1つに見える。標準の空きは断面が持つ |
| 寸法を持たない保存の線の寸法 | `persistence/archive.cpp` | 移行 | 線の寸法を保存する前のworkspaceを、描かれていたとおりに開くためだけに使う |
| `distance_epsilon` 1e-9、`kDegenerateStripWidthM` 0.05 | `geometry/geometry.hpp` / `generation/markings.cpp` | アルゴリズム定数 | 数値安定性と退化判定。workspaceごとに変える意味がない |
| `kCurveSamples` 24、`kConnectionCurveSamples` 8、`kJunctionCurveSamples` 6 | `geometry/alignment.hpp` / `geometry/junction.cpp` | アルゴリズム定数 | 派生幾何を決めるため、変更するとlocalityテストのbit一致契約が壊れる。表示品質設定ではない |
| `kMarkingElevationM` 0.025 | `generation/markings.cpp` | アルゴリズム定数 | z-fighting回避。生成結果の一部として保存互換に関わる |
接続segmentに一律の最小長は置かない。`resolve_connections`が断面幅・角度・接続種別から必要setbackを導出し、segment長を超えるapproachまたは両端gateが重なるsegmentだけを`kNotImplemented`として拒否する。
| `kSameLevelM` 1.0 | `operations/crossings.cpp` | 製品規則 | 横切った道を同じ高さとみなす差。立体交差に要る空きよりずっと小さい |
| `kSnapDistancePointToleranceM` 0.6 | `operations/create.cpp` | 製品規則 | 明示snap距離と入力endpointの一致許容。UIのsnap半径ではなく、Coreが受け取った2値の整合検査 |
| 保存された断面・車線幅・境界寸法 | `SavedRoadGraph` | 保存された具体値 | workspaceを再現するために必要。Webが作った値でも確定後はCoreが保存する |

### Derived

- topology indexとnode degree
- `CanonicalAlignment`: `node_a.position + SegmentShape + node_b.position`から作るcubic Bezier span列
- arc-length table、distance、tangent、frame、bounds
- `ApproachKey`: `node_id + segment_id + endpoint_role`の完全一致でsegment端を識別するderived識別情報
- `DerivedSegment`: CanonicalAlignment、semantic / surface distance、`SectionEvaluation`
- `ResolvedConnection`: PassThrough / Corner / Junction / Unsupported、approach order、corner policy、適用override、reason
- `ResolvedApproach`: endpoint section ID、auto値、override後のresolved値、gate distance、`ConnectionGate`
- `DerivedMarking`: 所有元、境界ID、role、style、幅、world points / polygon
- `RenderStyleRef`付きsurface、curb、sidewalk、marking、`RoadFootprint`、mesh、viewer payload

StraightとCurvedは同じ`SegmentShape`とcubic Bezier APIを使う。Straight requestは操作planで、`P1 = P0 + (P3 - P0) / 3`、`P2 = P0 + 2 * (P3 - P0) / 3`のlinear cubicへ正規化する。

`SegmentShape.intent`はStraightとして保存するが、sampling、connection、emitはBezierを共通に読む。後から直線かどうかを制御点の近接比較で判定して編集意味を決めない。Bezierの接線はcubic derivativeから求め、endpointでは隣接control handleの方向をそのまま使う。

G1なspan境界は同じ接線を持つ。明示的な非G1境界は前後接線を平均して隠さず、両側のoffset lineが交わるmiter frameとしてsurface、lane、markingへ共通供給する。frameの接線もmiterに直交させ、道路を引いた向きで形が変わらないようにする。

角度を持つStraight segment同士の丸みは`RoadSegment.shape`へ混入しない。degree 2の屈曲nodeでは、各segmentをgate distanceまで直線として使い、その間のcorner curveを`ResolvedConnection.connection_geometry`として導出する。

corner生成は隣接segmentの制御点を書き換えない。曲線の制御長は、両gateの接線に合う円弧の長さを下限とする。これより短いとgate際だけが急に曲がり、内側の歩道が折り返す。

corner両側の断面は、道路を引いた向きではなく、nodeから見た左右で対応させる。始点どうし、終点どうしが出会うcornerでは左右を入れ替える。車道の両端は境界IDが違っても必ず互いに対応し、外側線を続ける。

車道より外の線は、数えた順ではなく形で対応させる。車道の縁どうし、外端どうしを結び、その間は、高さと横位置の差が最も小さくなる組合せを順序を保って選ぶ。高さの差は横位置の差より重く見る。片方の道の縁石の段差が、もう片方の溝の底へ続くと、縁石が路面へ倒れるためである。相手のない線は、隣の線と同じ場所へ寄せる。面の種類は、その面が広い方の道から取る。交差点の角も同じ決まりを使う。

一回で確定したPathは、複数spanを内部に持つ一つのRoadSegmentへ正規化する。確定済みsegmentをcorridor終端から延長した場合は、既存segmentを書き換えず、新しいRoadSegmentをcorridor末尾へ追加する。自動curve previewだけが既存corridor終端の解析接線を新spanの開始handleへ反映する。

操作は受け取ったcontrol pointを再整形せず、明示編集されたhandleをそのまま正本へ保存する。

## Operations

全public操作は次の一経路だけを使う。

```text
Request
  -> Preflight(current authoritative, request)
  -> OperationPlan
  -> Apply(plan, trial authoritative + trial next_id)
  -> generate_road(trial authoritative)
  -> invariant
  -> Commit(authoritative + derived + next_id)
```

検証、unsupported、generate、不変条件のどこで失敗しても、正本を直列化したbyte列、派生出力の決定的なhash、次のID、inspection / queryの結果は操作前と完全一致する。

公開操作から別の公開操作を呼ばない。ApplyはplanにないID確保、接続判断、fallbackを行わない。splitは`target_segment_id + segment_distance_m`を使い、target識別情報やdistanceを座標から再推測しない。

degree 1のcorridor終端への同一道路延長は`ExtendCorridorFromEnd`として新しいnodeとsegmentを同じplanで追加する。既存segment、既存node位置、既存handleをreplaceしない。corridor先頭への延長は、既存corridor distance参照の移行規則がないためunsupportedとする。

segment間の滑らかさは、隣接する二つのsegmentだけを入力として導出するconnectionの幾何で表す。

`EditSegmentPath`相当の外部入力はcoreで次へ分ける。

- `EditSegmentShape`: handle、internal knotだけを変更し、node位置を変更しない
- `MoveNode`: `RoadNode.position`を変更する。地面に従うnodeは標高を取り直す。Straight intentを持つincident segmentは新しい両端node位置からlinear handleを再導出し、Curve intentのhandleはそのsegment-local shapeとして維持する

## Generate

```text
authoritative graph
  -> edit plan
  -> trial
  -> generate_road
       derive_segments      canonical alignment / semantic distances / section evaluation
       resolve_connections  node decision / auto values / user override / gate / connection geometry
       derive_markings      boundary lines / manual markings / junction markings
       emit_geometry        surface, connection, junction and marking meshes
  -> validate
  -> commit
```

`generate_road(graph)`は純粋関数であり、`RoadState`へ途中結果を書かない。完成した`DerivedRoad`だけを返し、失敗時は部分的な派生を公開しない。工程を細分するかどうかは実装都合であり、契約は担当箇所と依存方向だけを固定する。

工程数は削減目標ではない。各工程は入力・出力・利用側・失敗分類を説明できることだけを求める。利用側のない工程と、削除した機能のためだけの分岐は置かない。

| 工程 | 入力 | 出力 | 利用側 |
|---|---|---|---|
| `derive_node_incidence` | graph nodes / segments | node別のincident endpoint | `resolve_connections` |
| `derive_segment_shapes` | node位置 + `SegmentShape` | `CanonicalAlignment`、長さ | `derive_segment_sections`、`resolve_connections`、viewer |
| `resolve_connections` | incidence、alignment、policy override、approach override | `ResolvedConnection`(種別・approach順・auto値・resolved値・gate) | `derive_segment_sections`、`resolve_connection_geometry`、inspection |
| `resolve_through_roads` | 道路の格、gate、口の断面 | 通り抜ける2方向 | `resolve_approach_marks`、`derive_segment_sections`、`derive_markings`、`emit_geometry` |
| `resolve_approach_marks` | 道路の格、gate | `ResolvedApproach`の停止線と横断歩道の位置 | `derive_segment_sections`、`derive_markings` |
| `derive_segment_sections` | alignment、テンプレート、transition、`SideOverride`、gate distance | semantic / surface distance、`SectionEvaluation` | `resolve_connection_geometry`、`derive_markings`、`emit_geometry` |
| `derive_topology_paths` | lane connection、境界continuation | junction内のlane / 境界経路 | `derive_segment_lane_paths`、`derive_markings` |
| `derive_segment_lane_paths` | section評価、topology経路 | segment内のlane経路 | scene payload、`derive_markings` |
| `resolve_connection_geometry` | `ResolvedConnection`、gate断面 | corner / junction surface | `emit_geometry` |
| `derive_markings` | section境界、marking policy、junction override | `DerivedMarking` | `emit_geometry` |
| `emit_geometry` | 解決済み幾何のみ | mesh | viewer |
| `derive_segment_outline`、`derive_connection_outline` | section評価、接続のmesh | `RoadFootprint`、`RoadEdge`、`RoadCornerEdge` | terrain、roadside |

`SavedRoadGraph`の14フィールドはすべて生成側に読み手がある。保留機能の`manual_lines` / `manual_areas`は標準UIと公開APIから外したが、既存workspaceを開くために保存と生成の読み取りを維持する。`lane_connections` / `boundary_continuations`はjunction生成が内部で使う。

失敗分類は全工程共通で、入力不正は`kInvalidInput`、現在の対応範囲外は`kNotImplemented`、正しい正本から派生が欠ける場合は`kInternalError`とする。保留機能のデータを持たない通常道路が、その機能の処理を理由に失敗してはならない。

### 広場

`RoadArea`は、線に沿わない路面を外周と島の輪(`AreaRing`)で持つ。道路の断面を道なりに伸ばす生成とは別に作り、`SegmentPart`と`ConnectionPart`に並ぶ`AreaPart`になる。

| 判断 | 担当 | 入力 | 出力 |
|---|---|---|---|
| 口になれるnodeか、参照の妥当性 | `ValidateAuthoritativeGraph` | graph | 拒否の理由 |
| 口がなくなったときの外周の直し | `DeleteSegment` | 消えたnode | `RoadArea` |
| 輪の丸み、口のすり付け、縁の帯、路面 | `generation/area` | 輪、縁の断面、口の道路の端の断面 | `JunctionGeometry`と同じ面と帯 |
| 停車枠の線、のこぎり形の刻み | `generation/area` | `AreaBays` | `DerivedMarking`、輪の点 |
| 敷地との境、地面へ渡す範囲 | `generation/area` | 縁の帯 | `DerivedArea`、`RoadFootprint` |

- 路面の高さは1枚の平面とする。口が1つならその端の高さで水平、2つなら両方の端を通る傾きとする。口の両端では道路の断面の高さに合わせ、口の角の丸みが終わるまでに平面へ戻す。
- 縁の部品は登録済みの断面を指す。Coreは縁石や歩道の寸法を持たない。停車位置の寸法と線の形はrequestで受け取る。
- 広場を作り直すのは、広場の行、口のnode、口の道路、縁の断面のどれかが変わったときだけとする。

### 変わった範囲だけの作り直し

生成結果は、区間ごとの部品と接続ごとの部品に分けて持つ。区間の部品は断面、車線の経路、線、面、footprint、接続の部品はgateの幾何、接続内の車線と境界の経路、線、面、footprintを持つ。`DerivedRoad`の一覧は部品の中身を共有して並べたもので、写しは作らない。

1回の編集の費用は、道路全体の本数ではなく、触った範囲の大きさで決まる。数万本の道路があっても、1本を動かす時間は1本だけのときとほぼ同じでなければならない。編集、検査、生成、受け渡し、表示のどこにも、全体を走査する処理を置かない。

| 仕組み | 決まり |
|---|---|
| `KeyedRows` | IDの順に並べ、小さな束に分けて持つ。版を写すと束を共有し、書いた束だけを新しくする。IDで引け、2つの版の違いを、変わった束だけを見て取り出せる |
| `LinkedRows` | `KeyedRows`に、参照しているIDから引く索引を足したもの。`segments.referring(node_id)`はそのnodeに付く区間を返す。索引は行と一緒に更新され、別に保存しない |
| `SavedRoadGraph` | 全ての一覧を上の入れ物で持つ |
| `DerivedRoad` | 区間か接続を持ち主とする部品ごとに持つ。作り直した部品だけを置き換える |
| `RoadParts.laid_in` | 部品を、入っている64 m四方の升目から引く。上下に重なる道を探すのに使う。作り直した部品の行だけを書き換える |

総当たりで探すと、本数の2乗で遅くなる。node、区間、接続を探すときは、IDか索引で引く。例外は、共有している断面を編集したときと、保存データを開いたときで、どちらも影響が全体に及ぶ。

`RoadState`の編集は、前回のgraphと生成結果を`generate_road`へ渡す。作り直す範囲は次の順に決まる。

1. 2つのgraphの違いから、触ったnodeと区間を求める。線、車線接続、境界継続、上書きは、付いている区間かnodeを触ったことにする。
2. 触ったnodeと、触った区間の両端で、接続だけを見た判定をやり直す。
3. その接続と隣の接続で、短い区間のgateの調整と、停止線と横断歩道の位置を求め直す。どちらも1つの区間の両端だけで決まるので、隣までで足りる。
4. 区間は、触ったか、両端のapproachが変わったときに作り直す。
5. 接続は、判定結果が変わったか、つながる区間を作り直したときに作り直す。
6. 境界を基準にするtransitionを含むcorridorは、1区間でも変われば全区間を作り直す。

編集の検査も同じ範囲で行う。変わった物と、変わったIDを参照する物を調べ、触っていない物は前回の検査結果を信じる。保存データを開くときは全てを調べる。

viewerへは、変わっていない部品を前回と同じobjectで返す。viewerは同じobjectの描画を残し、変わった部品だけを描き直す。移動中の仮表示も、作り直した部品だけを重ねる。

前回の結果を渡しても渡さなくても、同じgraphの結果は完全に一致する。`generate_road(graph)`は前回を持たない場合の呼び出しで、純粋関数であることは変わらない。

### derive_segments

`CanonicalAlignment`、semantic distance、surface distance、`SectionEvaluation`を`DerivedSegment`が所有する。sampling planやsection tableを、独立して長期間保持する読み取り用モデルとして公開しない。

surface distanceは、形が変わる範囲だけを2 m以下の間隔で取る。対象は、曲がるspan、縦曲線、gateから続く片勾配のすり付け、transitionの範囲とする。それ以外のまっすぐで勾配も断面も一定の部分は、両端とsemantic distanceだけを取る。長さに応じて点を増やしても形は変わらず、時間とメモリだけが増えるためである。道端や地面のように細かい点が要る側は、自分で必要な間隔に分ける。

単独segmentとdegree 1終端は、connection側の解決を要求せずにこの段階だけで面とmarkingに必要な形状を持つ。

### resolve_connections

degree 2以上の接続nodeについて、接続種別、approach順、auto setback、ユーザーoverride、gate frame、corner / junction幾何を一度に決める。自動計算値と解決済みの値を、別の工程や表に分けない。`ResolvedApproach`がauto値とresolved値を両方持ち、inspectionはそこから読む。

degree 0/1のnodeには、connectionを表すエンティティ、gate、layoutを作らない。

接続前にpair、mapping、gateを正本へ用意する構造は持たない。必要な接続はgraphから導出する。一般的な斜交接続を固定の最小・最大角度だけで拒否しない。junctionのauto setbackは各approachの実断面外半幅、隣接approachとの交差角、共通corner radiusの接線長から個別に導出し、必要距離をsegment内へ確保できない場合や有限な境界幾何を生成できない場合だけを`unsupported`とする。

Junction幾何はテンプレートIDや表示styleで断面を分類しない。gateごとに左右のroad outer、curb、shoulder、carriageway edgeを境界roleとstrip adjacencyから解決し、存在する帯だけを生成する。片側だけcurbがある断面も同じ解決器を通し、候補が複数で意味が一意にならない側だけをunsupportedとする。

異なる断面sideを接続するときは`carriageway edge`と`road outer`を両端の固定対応とし、片側だけにあるshoulder等の中間faceはcarriageway側の幅0から展開する。gutterの輪郭点をroad outerへ読み替えず、各gateに存在するgutter上面幅とroad outer位置を維持する。

carriagewayとshoulderは同じAsphalt surface regionとしてcurb innerまで一度だけemitし、carriageway edgeは、shoulderを示す意味上のmarkingとして保持する。surfaceの分割には使わない。

#### 隅切り

生活道路どうしの角は、丸めずに直線で切る。対象は、両方の道路幅が6 m未満で、2本に挟まれた敷地側の角度が120度未満の角とする。

- 道路の外端どうしの交点から、底辺2 mの二等辺三角形を道路側に空ける。切り口の両端までの長さが、その角のsetbackになる
- 敷地の線は切り口の両端でとがって折れる。側溝、車道端、外側線は、その折れ点のまわりを敷地の線から同じ距離で回る。丸みの半径は、敷地の線からの距離そのものになる
- segmentが短くて収まらない場合は、収まる長さまで切り口を小さくする

側溝のある道路と、その側に側溝のない道路の角では、側溝を同じ幅のまま角まで回し、直角に切って終える。隅切りのある角では、切り口の線に沿って進み、側溝のない道路へ折れる手前で終える。つながる側溝がないのに、その道路へ向けて折れる理由がないからである。隅切りのない角では、側溝のない道路の口で終える。小口には面を張る。幅を0へ細めると、実際には作れない尖った側溝になるためである。側溝の幅が相手の道路の半分以上になる場合だけ、これまでどおり細める。

交差点の路面の外周は、各道路の口で車線の境界の点を通す。道路は中央が高いので、口を直線で結ぶと隙間が空く。

2本の道だけが集まる曲がりは、両方が生活道路で道路幅が6 m未満、間の角度が60度から155度なら、丸めずに折る。狭い道の縁は両側の敷地の辺であり、敷地の辺はまっすぐだからである。道路の外端、側溝、車道端、中央の線を、それぞれまっすぐ延ばして交わる点で折る。隅切りは付けない。道が短くて交わる点が口に収まらない曲がりは、丸める。

対象外の角と曲がりは`corner_radius_m`で丸める。`corner_radius_m`は縁石の丸みだけを指し、隅切りの寸法を兼ねない。

#### 歩道のある角

交差点の角で、少なくとも片方の道路に歩道があれば、縁石だけを`corner_radius_m`で丸める。歩道の外側(敷地側)は、両方の道路からまっすぐ延ばして角で折る。狭い土地では建物を角いっぱいに建てるので、敷地の線まで道路に合わせて丸めない。

- 縁石の丸みは、両側の縁石が会う点から取る。片側に歩道がなければ、その道路の外端を縁石とみなす
- まっすぐ折ると歩道が自分の幅の9割より狭くなる角だけ、敷地側を斜めに切る。切り口は両方の道路で交点から同じ長さで、9割を保てる最も短い長さにする
- 片方だけに歩道があり、もう片方が隅切りの対象になる狭い生活道路なら、敷地側は切らない。縁石の丸みを、歩道が半分残る大きさまでに抑える。隅切りは車の見通しのためなので、狭い道どうしの角に残す。これは設計の判断で、基準の数値ではない
- 歩道は、歩道のない道路の縁で終わる

### derive_markings

線の形は`LinePaint`(幅、破線の長さと間隔、2本線の空き)が持ち、断面の境界ごとに保存する。Coreは線の種類から寸法を決めない。`MarkingStyleId`は塗料の材質だけを表す。破線の割り付けと線の終わり方は[線の状態](operation_semantics.md#線の状態)に従う。

線は所有元segmentと境界IDで識別する。断面遷移では同じ境界IDが続く限り線を継続し、現れた位置で開始、消えた位置で終了する。隣接車線が退化している区間には線を出さない。配列indexや位置近接で別境界へつなぎ替えない。

CenterLineとLaneSeparatorは、次の「通り抜ける道」のほかは交差点内でdefault gate終了とし、`JunctionMarkingOverride`が明示したsource / targetだけが接続線を作る。CarriagewayEdgeは隣接sideのrole/styleが一致する場合、解決済みjunction perimeter curveへ自動接続する。

交差点の停止線と横断歩道は、口の道に車がどれだけ通るかで決める。乱数では減らさない。車の多さは、道の格と車道の幅から3つに分ける。

| 車の多さ | 道 |
|---|---|
| 多い | 補助、幹線 |
| ある | 車道が3 m以上の生活道路。4 m以上なら、車どうしがすれ違う通りとする |
| ほとんどない | 車道が3 m未満の生活道路。沿道の家の車だけが通る |

| 交差点 | 停止線 | 横断歩道 |
|---|---|---|
| 生活道路だけのT字 | なし | なし |
| 生活道路だけの十字 | 4 m以上の通りに、それより狭い3 m以上の道が交わるとき、狭い方 | なし |
| 生活道路と、補助または幹線が2方向以下 | 3 m以上の生活道路 | 3 m以上の生活道路が両側へ渡るか、4 m以上の生活道路が出る所で、通り抜ける2方向の片方 |
| 補助または幹線が3方向以上 | すべての方向 | 補助と幹線の方向 |
| 利用者が通す道を選んだ | 通す道のほかの全部 | 上の行と同じ |

生活道路に少ないのは、実際の運用に合わせたものである。T字は突き当たる側に置かないのが原則で、住宅街の車が少なく優先関係が明らかな交差点では、一時停止を外していく([根拠](street_design.md#一時停止を置く所))。3 mと4 mは設計の判断で、基準の数値ではない。行き止まりかどうかは見ない。

停止線がなくても、突き当たる道と狭い方の道は譲る側(`ResolvedApproach::gives_way`)である。道端のカーブミラーはこれを読む。

補助または幹線がちょうど2方向で、残りが生活道路の交差点では、その2方向を通り抜ける道とする。道路交通法の優先道路と同じく、中央線と車線境界線を交差点の中でも切らない。中央分離帯も開けない([茨城県の交差点計画](https://www.pref.ibaraki.jp/doboku/doken/manual/documents/dorokeikaku_sekkei_manual5.pdf)は、見通しのよい交差点のほかに開口部を置かないとしている)。次の両方を満たすときだけ続ける。

- 2方向の折れが45度以下である。
- 口の断面が同じである。2本を引いた向きが逆のときは、左右を入れ替えて比べる。境界の数、役割、横位置、高さ、面の種類がすべて一致すれば同じとする。

交差点の路面は、続ける線と島の足元の線で分ける。どの線の上でも、路面の高さが口の断面をまっすぐ延ばした高さと一致し、線も縁石も浮かない。判定は`resolve_through_roads`がgateの直後に行い、`ResolvedConnection`が持つ。

T字で突き当たる道は、最もまっすぐ向かい合う2方向を除いた残りとする。向かい合う2方向の折れが45度を超えるY字と、まっすぐさの差が5度未満で突き当たる道を選べない分かれ道では、譲る側を決めない。`AutoMarkingOverride`の抑制は、この結果にかける。

通り抜ける道の横断歩道は、信号のない横断歩道である。その手前に停止線を引き、菱形で予告する。止まれの標識と字は、通り抜ける道には出さない。中央分離帯のある道には作らない。

停止線、横断歩道のほかに、次の印を塗る。

| 印 | 塗る所 | 位置 |
|---|---|---|
| 「止まれ」の字 | 信号でなく停止線で止まる口の全部 | 停止線の手前、止まる車線の中央。入らなければ7割の大きさにし、それでも入らなければ塗らない |
| 菱形 | 信号のない横断歩道へ向かう両側の車線 | 横断歩道の30 m手前と、さらに15 m手前。道が短ければ1つか、なし |
| 十字とT字 | 中央線のない生活道路だけの、停止線がない交差点。十字は全部の道が3 m以上、T字は突き当たる道が3 m以上で、通る道が4 m以上。まっすぐ向かい合うときだけ | 道の中央どうしが交わる所 |

字と印の寸法は[street_design.md](street_design.md)の表にある。形は多角形で持ち、路面の高さに沿わせる。

車線を横切る塗りは、点ごとに、近い車線の中央からの離れ(`DerivedMarking::beside_m`)を持つ。描画側はこれで、車輪の通る所を先に薄くする。

停止線と横断歩道の寸法と、その間の空きは、その道の断面(`JunctionPaint`)が持つ。横断歩道の縞は、車道の中央から左右対称に並べる。中央線か中央分離帯がある道では、交差点へ向かう車線にだけ引く。中央線と車線境界線は停止線で終わる。明示した接続でその先へ続く線は、gateまで引く。

停止線と横断歩道の位置は`resolve_approach_marks`がgateの直後に決め、`ResolvedApproach`が持つ。形は区間の断面から作るので、曲がった道や坂でも路面に沿う。両端の交差点が近い道では、区間を半分ずつ分ける。横断歩道が収まらなければ省き、停止線も収まらなければ省く。

食い違いの交差点のように、両端が交差点で、口から口までの路面が横断歩道と停止線の1組より短い区間は、走る人には1つの交差点に見える。その区間には停止線、横断歩道、中央線、車線境界線を引かない。外側線は引く。

1つのnodeに集められる道は6本までとする。それより多い場所は交差点ではなく広場として扱う。

片側だけに存在する線はgate終了とし、明示`BoundaryContinuation`と同じendpoint pairへ自動線を重複生成しない。最も近い線や角度差最小の線を自動選択しない。

### emit_geometry

解決済み幾何だけを受け取り、頂点・index・normal・UV・mesh groupと有限性検査を行う。接続種別、setback、override適用、境界対応、marking範囲、所有元、style、線幅を決めない。

surfaceの表向きは幾何生成処理が決める。section順と元segmentのface normalから`ResolvedSurfaceStrip.winding`を導出し、junctionの上面regionは幾何生成処理がperimeter順を確定する。`emit_geometry`は三角形のnormalをworld-upと比較してindexを反転しない。

これにより、水平上面、横断勾配、gutterの立面、将来の高架下面を同じemit規則で扱い、立面の微小なZ成分を上面と誤認しない。

generated `Mesh`はposition、index、normal、uv0、material groupを持つ。現行emitはstyleごとにmeshを分けるが、各meshにもmaterial groupを持たせ、将来mesh統合やreference mesh由来のgroupへ移行できるようにする。

normalは完成したtriangleから積算して派生し、normalの都合で幾何やUV topologyを変えない。

roadのUVはnetwork/corridorの累積距離を使わない。上流segmentの長さを次segmentのUV originへ渡す依存鎖を作らず、branchやjunctionの先までUV continuityのために探索しない。Coreが決めるのは幾何をどの2次元座標へparameterizeするかまでで、texture file、repeat scale、normal / roughness / overlayの使い方はviewer material側が決める。

asphalt、sidewalk、median等の面的surfaceは`MeshUvMapping::kWorld`を使い、UVを0..1へ道路幅・道路長で正規化しない。segment surfaceではUをそのsegment上の距離m、Vを断面横方向mとして出す。

transitionの途中でもU/Vはmeter単位であり、幅が6mから12mへ変わっただけで同じV spanへ正規化しない。junction interiorのように単一の道路方向がない面はworld XYのmeter座標を使う。

方向を持つsweep surface、つまりgutter、curb、将来のparapet、高架側面、retaining wall等は`MeshUvMapping::kAlongProfile`を使う。Uは面に沿って測った長さ、Vは断面のcontourに沿って測った長さで、どちらもmとする。縁石を高くするとVの範囲が広がるだけで、素材は伸びない。L-gutterのように同じlateralで高さだけが違う立面も、Vの幅を持つ。

Uは、隣り合って続くsweepの面を1組として、その組の真ん中の線で測る。上面、立面、水路のUがそろうので、ブロックの継ぎ目が断面を通る。曲がった道では内側と外側で長さが違うため、左右の組は別々に測り、道路の中心線の長さを使わない。

Uは区間、角ごとに0から始める。乗入れで縁が下がる側では、斜めになる所の両端でも0から数え直す。斜めのブロックの途中に継ぎ目を入れないためである。Uの長さはブロックや画像の整数倍へ丸めない。形を敷いた面には`Mesh::laid`があり、材質がそこからブロックを割り付ける。

marking lineのUは線の始まりからの距離m、Vは線の幅方向mとする。破線は塗った部分だけを面にし、shaderで切り抜かない。面markingとjunction interiorはworld XYのmeter座標を使い、junction/corridorの前後関係を読まない。

junction interiorは解決済みperimeterを境界頂点として保持し、追加した中心点からfan状に三角形を張る。中心は外周の全部の辺を見通せる場所から選び、その場所がない形は`kNotImplemented`とする。中心の高さは外周の高さから求める。corner subdivision由来のperimeter頂点をinterior mesh側でも使うため、corner tessellationとinterior triangulationは境界で一致する。

UVのためにroad topologyを追加しない。

## Style ownership

| 層 | 契約 |
|---|---|
| authoritative / request | `SurfaceStyleId` / `MarkingStyleId`を保存・入力する。自由文字列を識別情報に使わない |
| built-in catalog | road内の最小built-in styleだけを`common_types.hpp`で定義する |
| derived / emit | `RenderStyleRef(domain, value)`だけを運ぶ。表示名文字列へ戻さない |
| viewer adapter | `RenderStyleRef`をviewer material key文字列へ変換する唯一の境界。未知IDはfallbackしない |

manual markingのstyle IDは保存だけでなくemit入力へ渡し、生成meshの`RenderStyleRef`へ反映する。BoundaryProfileには個別styleフィールドを持たせない。curb等の描画styleはBoundaryRoleからsection評価で導出する。

## Identity

- 接続と所有はIDで決める。同位置、eps内、配列index、頂点番号、名前から識別情報を推測しない。
- segment端の識別情報は`ApproachKey(node_id, segment_id, endpoint_role)`の完全一致だけで決める。
  node移動、shape編集、approach角度順、segment格納順で変化しない。
- 境界 / element対応はstable ID、role、explicit transition mappingで決める。
- lane endpointは`LaneEndpointKey`、境界endpointは`BoundaryEndpointKey`の完全一致だけで識別する。
  lane/boundaryの横方向順序、world位置、距離、sample indexから接続先を推測しない。
- `almost_same`やdistance-epsはBezier連続性、ゼロ長、平行性など数値幾何だけに使える。
- 同じ位置に複数のnodeが存在しても、別のIDで識別する。

## Lane topology ownership

`LaneConnection`と`BoundaryContinuation`はauthoritativeである。ユーザー操作または操作で確定したsource/target endpointを保存し、generation時に幾何の近さから作り直さない。`LaneConnectionKind`と`BoundaryContinuationKind`は生成とinspectionの意味を補助するが、識別情報の代わりにはしない。

高速道路、出口、合流専用の保存型は作らず、一般道の車線追加、分岐、合流、交差点movementも同じlane/boundary接続で表す。segment splitでは、元segment start endpointに属するtopologyは元segmentへ残し、元segment end endpointに属するtopologyはsplit後のend側segmentへIDでremapする。

segment deleteでは、削除segmentをsourceまたはtargetに持つ`LaneConnection`と`BoundaryContinuation`を同じOperationPlanで削除する。orphan topologyをgenerateや検証へ持ち越さない。

車線中心と道路境界は別の正本である。lane接続からshoulderや道路外端の継続を暗黙導出せず、必要な境界は`BoundaryContinuation`で明示する。lane/boundaryのworld pathはこれらの正本から派生し、保存しない。

外側lane追加は、追加側と反対にある直近の断面境界を`RoadLayoutTransition`の固定基準とする。curbやmedian edgeのように幅と高さを持つ境界も、その境界の断面順で左側のsampleを固定する。反対側に境界がない単一strip断面では断面外端を固定する。

既存laneの内側境界を同じIDの断面sampleから一度だけ解決し、その外側にだけ新laneを展開する。全断面の中心合わせやworld位置の近接再bindは行わない。新laneの幅はtransition中に0から指定幅へ単調に増加し、既存shoulder幅は維持したまま外側へ移動する。

複数laneが同じcarriageway stripを共有していても、lane範囲を含む断面順から外側laneを解決する。laneとstripの一対一対応やstrip全幅占有をADD LANEの前提にしない。固定境界は選択側の内側方向にある最初の安定境界を使う。

ADD LANEの変化開始と3車線完成位置は同一corridor上の`SegmentPosition`として操作へ渡す。Coreが各位置をcorridor累積距離へ解決し、開始から完成への向きを操作方向にする。taperは1 segment内だけに作り、segment境界を跨ぐtaperのためにpartialテンプレートを多数生成しない。

完成断面は操作方向のcorridor終端まで維持する。ユーザーへ追加の終端入力を要求せず、開始・完成位置を作るためだけにもsegmentを分割せず、追加の終端入力も持たない。物理距離やcorridor-globalなLaneAddition entityを保存しない。境界anchorで決まった横方向原点は操作方向のcorridor終端までの後続segmentへ派生伝播し、追加前から存在するlaneを再中心化しない。

通常幅以降のsegmentはtransitionを所有しないため、後続segmentは通常の完成断面として扱う。このanchor伝播は現行の非局所派生契約であり、正本ではない。新しいtransition意味を追加する前に、操作が後続segmentの完成テンプレートoffsetを明示確定できるかを優先して検討する。

接続可否はendpointの実断面から判定する。テンプレートIDだけでは決めない。同じlane識別情報とsemantic sideを一意に対応できれば、side profileが異なるdegree 2接続も生成する。laneまたは境界対応が曖昧な場合だけnode手前のsection transitionか明示topologyを要求する。

junctionでは各approachの断面を独立して解決し、未指定laneはgateで終了する。AddLaneは3/4-way junctionの接続先を横順やlane数から推測しない。1件のLaneConnectionを全断面の解決済み判定には使わない。道路中心や最寄りlaneから接続先を補わない。

新segmentをtargetにする分岐と、新segmentをsourceにする合流は同じ操作契約を使う。`resolve_connections`はLaneConnectionからapproach全体のauto lateral shiftを導出しない。laneごとに必要な横方向差は`DerivedLanePath`で処理し、approach lateral shiftはmanual overrideだけが変更できる。

Junction gateのauto setbackは、角度順で両隣にあるapproachだけから決める。各pairのcornerへ向く実断面side lineを`EndpointRole`とtangentから組み立て、その交点を両approachへ射影する。反対側や非隣接approachの幅を最大値として流用せず、左右非対称断面も一方のreachだけを使う近似式へ落とさない。

同じ接線で出る2本はside lineが交わらないので、alignment上をnodeから同じ距離だけ進んだ断面どうしを比べ、向かい合う外端の間隔がcorner radiusの2倍に開く距離をsetbackとする。そこまで開かなければ、最も開いた所の間隔をradiusの2倍とみなす。外端が一度も離れない2本は、重なった道として`kNotImplemented`で拒否する。

corner radiusは隣接pairの保存値の小さい方を希望上限として解決し、connection全体へaverage・作成順・固定fallbackで畳み込まない。0mはgateをradius分だけ押し広げないという意味であり、road outerのsharp cornerを許す。

gate確定後の各断面境界は、gateから自分の道路の縁をまっすぐ延ばし、角だけを丸める。角の丸みは、縁石(どちらの道路にも歩道がなければ道路の外端)どうしの交点から両側へ同じ長さを取った円弧(cubic Bézier)とし、長さは解決済みのcorner radiusで決める。gateは両隣の角のうち遠い方で決まるので、もう一方の角ではgateまでが余る。余りを曲線に含めると、太い道路と細い道路、斜めの道路の角が片側だけ細長く伸びるため、必ず直線にする。

その線より内側の境界は、円弧が始まる位置と終わる位置を両側の道路から読み、短い方の長さで両側を等しく丸める。ただしその線より小さい半径にはしない。gateは、縁石が曲がり始める所と、敷地側の切り口が始まる所の、遠い方まで下げる。縁の延長がgateより先で交わらない角(直進側の辺)は、gateどうしを直線で結ぶ。内側の線だけが片方のgateより外で交わる鋭角では、そのgateから相手の道路の縁へ直線でつなぐ。

高さは、直線の部分では自分の道路の高さを保ち、丸みの中だけで相手の高さへ変える。半径が0の角では、低い方の高さに合わせて高い方が直線の部分で下がる。歩道は、歩道のない道路の縁で、その縁と同じ高さになって終わる。

道路の幅は縁石の道路側の垂直面まで測る。縁石の上面と歩道はその外側にある。

鋭角ではradiusが0でもside line交点自体が遠方になり得るため、90度T字のmixed-radius問題とは分けて扱う。`DerivedLanePath`と`DerivedBoundaryPath`は保存せず、authoritative connection IDから毎回生成する。

Splitの両側境界から`DerivedSeparationArea`を作るが、lane connectionから境界接続を逆算しない。

laneと境界の多重度は同じ意味に揃える。Continuationは一対一、Splitは同一sourceから複数target、Mergeは複数sourceから同一targetを許可する。同一source-target pairは常に重複としてrejectする。対向道路でも接続単位は`LaneEndpointKey`であり、道路全体の方向分類からbranch対象を広げない。

選択方向と反対のlaneおよびmedian境界は、明示された接続以外では既存mainline上に維持する。

交差点内の進行は`LaneConnectionKind::kJunctionMovement`として同じauthoritative topologyへ保存するが、幾何は`resolve_junction_movement_path`がjunction gate間だけに生成する。

merge/splitの長い接続区間resolverとは分け、共通のG1 cubic primitiveだけを共有する。source/targetは常に`LaneEndpointKey`で明示し、turn roleや角度から推測しない。

segment間の接続白線は`DerivedBoundaryPath`を唯一の幾何入力とする。marking生成は境界endpointやlane centerから別Bezierを作らない。Split区間はsource境界のrole/style、Merge区間はtarget境界のrole/styleを使い、Continuationでrole/styleが変わる場合はunsupportedとする。

接続線はjunctionに所属させ、gate間の区間だけを持たせる。

## Approach override lifecycle

authoritativeに保存するのは`ApproachGeometryOverride`のmanual setback / manual lateral shiftだけである。全フィールドがAutoの空overrideは保存しない。単独segmentとdegree 1 endpointにはconnection/overrideを要求しない。

degree 2のCorner/PassThrough、degree 3〜6のJunctionでだけ`ResolvedConnection`を導出する。

- extension: 既存segmentの`ApproachKey`は不変で、新segment endpointに新しい`ApproachKey`を作る。
  既存manualフィールドは維持し、Autoフィールドは最新auto値へ追従する。
- node move / shape edit: `ApproachKey`は維持され、`ResolvedConnection`だけを再導出する。
- segment split: 元segment start側overrideは元segmentに残る。元segment end側overrideは新しい外側segment endへIDでmappingする。内部nodeへ複製しない。
- segment delete / node delete: 該当segment/nodeのoverrideは同じOperationPlanで削除し、orphanを残さない。
- connection kind変更: 同じ`ApproachKey`かつフィールドが有効なら維持する。layout対象外になった手動overrideはgenerateでunsupportedになり、無視せず明示的に結果を返す。

## Persistence target

Road archiveは現行スキーマだけを読み書きする。保存対象はauthoritative状態とnext IDだけとする。CanonicalAlignment、connection、gate、section evaluation、junction幾何、mesh、mask、auto markingは保存しない。

resolved connection、derived marking、mesh、maskも保存しない。ApproachGeometryOverrideはmanualフィールドがある場合だけ保存する。`LaneConnection`と`BoundaryContinuation`はID順に保存し、lane/boundary path幾何は保存しない。

Web/WASM境界はCoreが返す軽量なlane world pathをhoverと選択表示にだけ使う。編集requestは選択済みの`LaneEndpointKey` / `BoundaryEndpointKey`を明示して渡す。AddLaneはeditorで選択した3つの道路位置をsegment IDとsegment-local `t`を持つ`SegmentPosition`として渡す。

Coreは3点を同じcorridor上の累積距離へ解決し、既存nodeの選択を要求しない。Webはlane接続curve、境界対応、接続相手を再計算しない。標準道路描画のpointer moveは入力Bezierと断面幅からローカルguideだけを表示し、Core操作を実行しない。

ClickまたはEnterの明示commitで初めてCore generationと検証を行う。control-point編集やlane編集の明示previewは試行用の状態で対応するCore操作を実行できる。preview結果は確定結果と同じresolved mesh経路を使い、preview前後でauthoritative状態を変更しない。

AddLaneの固定基準はCoreがlaneの方向・追加側・断面順から決める。Webはrole、配列順、数値IDから候補を推測しない。

形式は一行一フィールドのnamed indexed `key=value`で、カンマ位置に意味を持たせない。saveフィールド順は固定し、top-level entityはID順にcanonical serializeする。順序に意味がある`SegmentShape.internal_knots`やPath spanは保存順を維持する。

doubleはload後に同じbinary doubleへ戻る表現で保存する。

バージョンフィールドとmigration分岐は持たない。loadは現行スキーマとしてparse、フィールド構造検証、型変換、`ValidateAuthoritativeGraph`、`generate_road`、不変条件検査を通過した場合だけ新状態を返す。duplicate key、missing key、unknown key、count不一致、enum範囲外、非有限値、重複ID、欠損参照をrejectする。

## Preflight and validation

操作preflightはrequestの全フィールドについて、ID存在、有限性、enum範囲、style ID、正であるべき寸法を検査する。正しい入力だが現在扱えない接続形状・transition付きsplit・prepend distance移動は`kUnsupported`に残す。

valid authoritativeから派生が欠ける、emitへ不整合なresolved幾何が渡る等は`kInternal`とする。`ValidateAuthoritativeGraph`はloadと操作trial後に共通利用し、保存正本の完全性だけを見る。generateでしか判断できない幾何対応可否は混ぜない。

## Segment locality

`RoadSegment`は局所追加、局所削除、split、shape編集、局所所有物の単位である。長い道路全体や一回の描画セッションを表さない。shape編集の意味上の影響範囲は対象segment、その両端connection、対象segmentを参照する局所所有物に限定する。

## RoadCorridor

`RoadCorridor`は`RoadCorridorId`、終端延長時の既定断面である`layout_template_id`、順序付き`DirectedSegmentRef`を正本として持つ。実体のない別`RoadDefinitionId`は作らない。`reversed=false`はsegment startからend、`true`はendからstartへ進む。

corridor内のsegmentは端点IDで連続し、重複せず、他corridorへ重複所属しない。位置近接は連続性判定に使わない。断面変更を含むcorridorではsegmentごとの`layout_template`が異なってよい。テンプレートIDの一致を接続可否やcorridor所属の判定に使わない。

`layout_template_id`は終端延長時に使う既定断面を表す。corridor全体の断面を表す値にはしない。generationはsegmentごとの`RoadSegment.layout_template`と`RoadLayoutTransition`から断面を評価し、corridorの`layout_template_id`で既存segmentを再解釈しない。

corridor distanceは先頭から単調増加する。内部segment境界は後続segmentのlocal 0、corridor終端は末尾segmentのlocal lengthへ解決する。reversed segmentでは`local = length - corridor-local`とする。長さ、累積distance、解決結果は派生であり保存しない。

分岐は既存corridorへ枝を混入せず、新しい`RoadCorridor`を作る。共有nodeは許可するが、本線corridorのsegment列、方向、始点、distance、周期配置位相は変更しない。

## Corridor editing

`SplitSegmentAtDistance`はDe Casteljau分割を使い、元segment IDをstart側、新IDをend側へ割り当てる。corridor内では元参照を二つの向き付き参照へ置換し、reversed参照ではcorridor方向に沿う順序へ反転する。

splitはsegment shape、corner radius、endpoint-owned approach override、manual marking、auto marking override、junction marking override、LaneConnection、BoundaryContinuationの移行を同じOperationPlanに載せる。

各操作が個別にendpoint近接で再bindしてはならない。split前後でcorridor全長とworld位置を維持する。

通常削除はsegment単位で行う。corridorが分断される場合、始点側が元corridor IDを維持し、終点側へ新IDを割り当てる。空corridorは保存しない。segment-local markingはsegment distanceでstart/end側へ明示移行し、境界を跨ぐmanual lineは現段階ではunsupportedとする。

approach overrideとjunction marking overrideはendpoint ID対応で移行し、一意に対応しないものはunsupportedとする。通常のViewer削除からこの操作を呼ばない。

`RoadSegment`はユーザーが一つとして選択・編集・削除する確定区間である。一回で確定したPathは複数Bezier spanを内部に持ってよい。span、sample、mesh、marking runの境界をRoadSegment識別情報へ昇格しない。確定済みsegmentを後から延長する操作は新しいRoadSegmentを追加する。

Viewerの通常削除はhover hitが持つ`RoadSegmentId`のsegment全体をハイライトし、同じIDを一回のクリックで`DeleteSegment`へ渡す。Coreは選択segmentだけを削除し、結果として必要なcorridor分断を決定論的に行う。通常削除はrange境界、split node、replacement segmentを生成しない。

道路沿いへ街路樹・標識・建物を並べるための参照型と周期配置policyは、利用側を実装する時点でその利用側の要件から設計する。先行して型だけを置かない。

## Section axes

断面は物理`RoadLayoutStrip`、利用上の`StripFunction`、表示`SurfaceStyleId`、`LaneBand`によるlane割当を別軸として扱う。styleからfunctionを推測しない。`Shoulder`は独立した水平stripを表す。

curb幅や段差の代わりには使わない。車道外側線はcarriageway利用領域とshoulderのsemantic境界へ置き、shoulderがない場合だけ外側境界を使う。

`LaneBand`は車両へ割り当てるsemanticな横方向区間であり、幅は`lateral_end_m - lateral_start_m`、中心はその中点である。markingはsemantic境界上の表示であり、線幅やplacementを変えてもlane幅・lane中心は変わらない。

1つのcarriageway stripへ複数の`LaneBand`を割り当ててよく、lane 1本を物理strip 1本へ対応させない。

断面遷移では`LaneId`だけを継続識別情報とする。同じIDは横方向区間を補間し、targetだけにあるIDは出生、sourceだけにあるIDは消滅として幅0のedgeから、またはedgeへ補間する。出生・消滅edgeは同じIDで継続する隣接laneのedgeかsurface strip外端から一意に解ける場合だけ採用し、配列index・中心位置・近接では推測しない。

同じIDのsurface stripまたは進行方向が変わる遷移、およびcollapse edgeが一意でない遷移はunsupportedとする。物理外形の変化とlane数の変化は独立であり、固定外形内の再配分と外側拡幅の両方を同じ補間で扱う。

現行スキーマは局所segment、corridor、directed ref、section strip、lane allocation、lane connection、境界continuation、layoutのalignment offset、境界profile、segment corner radius、RoadNode elevationを名前付きのフィールドで保存する。

欠落フィールドやバージョンフィールドを含むarchiveは現行スキーマではないため拒否する。例外は線の寸法だけで、それを保存する前のarchiveは、当時の寸法で開く。保存互換を保証する段階になった時点でversioningとmigrationを改めて導入する。corridor長、累積distance、connection幾何、evaluated elevation、3D frameは派生なので保存しない。

## Road class

`RoadLayoutTemplate.road_class`は道路の格で、低い順に`Local`(生活道路)、`Collector`(補助道路)、`Arterial`(幹線道路)、`Ramp`(ランプ)、`Motorway`(自動車専用道路)を持つ。幅や車線数から推測しない。未指定は拒否する。遷移中は、endpointの断面が持つ格を使う。

格を読むのは、交差点の停止線と横断歩道(`derive_markings`)、生活道路の隅切りと接続の種類(`resolve_connections`)、縦断の上限(`derive_vertical_profile`)だけとする。

## 分かれ目

3本が集まる点の格がすべて`Motorway`か`Ramp`で、`Ramp`を含むとき、接続は`kNose`になる。角度からは決めない。

通り抜ける2本を本線、残りをランプとする。本線は、格、幅、まっすぐさの順に比べて選ぶ。交差点で通す道を選ぶ順と同じにする。

ランプの線は本線の線の上から始まり、本線と重なる間は描かない。位置は節点から外へ向かって測る。

| 位置 | 決め方 |
|---|---|
| 入口 | ランプの外側の舗装の縁が、本線の舗装の縁を越える所 |
| 離れる所 | ランプの内側の舗装の縁が、本線の舗装の縁を越える所 |
| 鼻先 | 2つの縁の間が、両方の道端の幅の和になる所。道端がなければ0.5 m |

- 入口から鼻先までを開口(`SideOpening`)とし、本線はその側の舗装の縁より外を描かない。
- 開口の面はランプの断面の点を列にして張る。本線の線形と断面の点を通る行を持ち、本線の縁とすき間なくつながる。
- 高さは本線の面を横へ伸ばした値とする。ランプの勾配と横断勾配は、鼻先でこの面から始まる。
- 本線は節点の勾配を鼻先まで保つ。これで鼻先の高さが節点の情報だけで決まり、隣の区間の縦断を待たない。
- 本線の外側線は、ランプの外側線と交わる所から内側線と交わる所まで途切れる。ランプの線はその2点から始まる。2本の間にゼブラを描く。停止線と横断歩道は出さない。
- 外側線がどちらかにない側では、本線の線を途切れさせず、ゼブラも描かない。

位置と形は派生で、保存しない。

当面の制限は次のとおり。

- 道端に高さのある断面では、入口と鼻先に切り口が見える。壁高欄は高架の段階で作る。
- `RoadEdge`は本線の縁のままなので、塀は開口をまたぐ。
- 入口から鼻先までの間で断面が変わる道には作れない。

## Boundary profile

境界は断面の隙間ごとに1つ置く。左右の外端も隙間に数え、`boundaries.size() == strips.size() + 1`とする。外端の境界は、内側にだけstripを持つ。

`BoundaryProfile`は`ProfilePoint`(lateral, height)の順序付きcontourと、点間の面ごとの`SurfaceStyleId`を持つ。contourは断面と同じ向き(左→右)で単調非減少、`segment_styles.size() + 1 == contour.size()`。

車線境界線は1点0面、縁石は2点1面、L字溝は上面・垂直面・溝底・路側lipの5点4面。

layout widthを持つのはstripだけで、境界は0を消費する。 contourは両隣のstripの内側へ食い込む。歩道2.0mにL字溝の上面0.2mを置いても歩道幅は2.0mのままで、見える歩行面が1.8mになる。L字溝の寸法を変えてもlayout width、alignment offset、車線位置は動かない。

stripに挟まれた境界では、contourのlateral 0がedge datumであり、端部構造ではそこへ道路側の垂直面を置く。外端の境界ではlateral 0が道路の外端であり、contourはそこから内側へだけ伸びる。高さはdatum相対で、contour先頭点が直前stripの走行高さを引き継ぐ。stripのcross slopeは自分の面が実際に届く範囲へかかるので、profileとの間に段差も隙間も生じない。profile自体は路面勾配で回転しない。

左右の向きは断面座標のままで、Coreは反転しない。左右で違う端部構造を置くこともでき、どちらも同じ型で表す。埋設部・基礎の下面、法線・UV、蓋やgratingのinstanceは対象外。

## 島の端

車道に挟まれ、両側の縁が車道より高い`kMedian`のstripを島とする。島は開いたまま終わらない。端の形は接続から決まり、保存しない。

| 端 | 形 |
|---|---|
| 交差点 | 停止線と横断歩道の0.5 m手前を先端にして閉じる。標示がなければ交差点の口の0.5 m手前 |
| 行き止まり | 道の端を先端にして閉じる |
| 同じ断面が続く接続、交差点で通り抜ける道 | 閉じずに続ける |
| 交差点で通り抜けるが、先の区間が短くて島を描けない | 交差点の中で、先の口の0.5 m手前を先端にして閉じる |
| 両端の丸みが収まらない短い区間 | 島を描かない |
| 左右の縁の角の数が違う、または島の半分の幅が縁石の幅以下 | 丸められないので、断面のまま終える |

- 先端は、左右の縁の一番外を直径とする半円にする。縁の断面はその半円に沿って回るので、縁石の形も切れずに続く。
- 先端の先は、両隣の車道をまっすぐ結ぶ路面にする。交差点の口の断面も同じになり、交差点の面と高さが合う。横断歩道は島に乗り上げない。

## 道なりに繰り返す形

縁石、側溝、分離帯の縁は、断面を伸ばした面を、制作した形へ差し替えられる。面の種類(`SurfaceStyleId`)は0以外の番号で、Coreは意味を知らない。番号と形の対応は、断面の一覧を持つ側が決める。

`MeshUvMapping::kAlongProfile`のmeshは、面を作った断面の並び`ProfileRun`を持つ。隣り合って続く同じ種類の面を1本とし、右、左、角ごとに分ける。`LayAlong(run, shape, mesh)`は、渡された形をその並びに沿って曲げ、繰り返してmeshへ加える。形の頂点は呼ぶ側が配列で渡すので、CoreはGLBを読まない。

形(`RunShape`)は、1回分の長さ、道に沿う位置をx、横位置をy、高さをzとした頂点、自分が置き換える断面の輪郭、角の丸みを保つ範囲(`rounding_m`)を持つ。yとzは`BoundaryProfile`のcontourと同じ座標で、原点は境界の上にある。

| 道の断面 | 並べ方 |
|---|---|
| 輪郭と同じ | そのまま並べる |
| 左右が逆 | 反転して並べる。面の表裏は保つ |
| 高さや幅が違う。途中で変わる場合を含む | 角から`rounding_m`以内の形は角と一緒に動かし、寸法を変えない。角と角の間のまっすぐな部分だけを伸縮する |
| 段差が丸みより低い | 丸みを残った高さまで縮める。段差が0なら平らになる |
| 角の数が違う | 並べない。呼ぶ側は断面を伸ばした面を使う |

| 長さ | 並べ方 |
|---|---|
| 1回分の整数倍 | 始まりから順に並べる |
| 端数が出る | 最後の1つを、余った長さで切る |
| 1回分より短い | 1つを切って使う |
| 道が折れる | 道に直角のまま並べ、折れ目の線で切る。間の行に合わせて少しずつ傾けない |

- `rounding_m`は、いちばん低く下げた段差の半分以下にする。乗入れは段差0.05 mなので0.025 mまで。
- 縁石の高さは断面の角と角の高さの差で、丸みは含めない。低くした所でも丸みの半径は変わらない。
- 形は断面の並びの位置でも切る。輪郭の両端は、隣の歩道や路面の縁と同じ折れ線に乗るので、曲がり、スロープ、交差点の角との境目にすき間が出ない。
- 形そのものは、輪郭の両端に頂点を持ち、始まりと終わりの断面が同じでなければならない。継ぎ目の溝には底を付ける。この条件は形ごとにテストで確かめる。
- 高さは真上へ測る。坂では形が道に沿って傾くが、立ち上がりは鉛直のままになる。
- 形は`assets/road/road_shapes.blend`で作り、`tools/blender/road_shapes.py`で書き出す。同じ種類の面に輪郭の違う形をいくつでも登録でき、輪郭の合う最初の形を使う。meshの中に合う形のない並びが1本でもあれば、そのmeshは断面を伸ばした面のままにする。引いている途中の表示も伸ばした面を使う。
- 断面を伸ばした面は、差し替えても作り続ける。当たり判定、書き出し、離れた場所の表示はこちらを使える。
- 差し替えても断面、footprint、縁の線、区画線は変わらない。

`a_shape_is_laid_along_every_kind_of_run`と`a_rounded_kerb_keeps_its_rounding_at_every_height`が、この2つの表を直線、曲線、坂、区間、接続、交差点の角と掛け合わせて検証する。折れる道は`blocks_stay_square_to_a_road_that_folds`が見る。

## Layout alignment origin

`RoadLayoutTemplate`は`alignment_offset_from_left_m`を持つ。断面の最初のstripの外端からRoadSegment alignmentまでの横方向距離であり、`0 <= offset <= total layout width`を満たす。

断面のstripと境界は、道路を引いた向きに見て右側から順に並べる。名前の`left`は断面を描いた図での左を指し、道路の左ではない。道路の左右は`RoadSide`で表す。断面内の位置はすべて最初のstripの外端から積み上げ、alignmentを0とする横座標で報告する。alignmentが断面の中央にあるとは限らない。この値は総幅から毎回推定せず、境界roleからもmesh bboxからも推測せず、交差点で外端2点の中点から再計算もしない。交差点はsegment側で確定したframeをconnection gate経由で受け取り、その位置に対するlateral sampleとして断面を置く。

gate上の断面外端が偶然どこにあっても、それがalignmentの定義になることはない。

片側だけ幅が増えても、反対側とalignmentは動かない。Add Laneは追加した側にだけ幅を足し、道路の右へ足したときはoffsetへ同じ幅を加算する。任意のstrip幅を変えるテンプレート編集では、Coreはどの幅を固定すべきか推測しない。offsetは完成したテンプレートの一部として明示的に渡される。

路面の頂点は、断面で一番高い平らな面のまん中に置く。舗装の幅のまん中には置かない。車線を足したり終えたりすると、まん中は動くため。

遷移中は幅と同じ距離位置でoffsetも評価する。遷移のanchorは、その上で「どの境界を固定するか」を明示指定する既存の仕組みとして残る。

alignment originはedge datumではない。alignment originはRoadSegmentのpathが断面のどこを通るか、edge datumは端部構造における道路側垂直面を指す。

## Edge datum と envelope

L字溝のように幅と立体断面を持つ端部構造について、「道路幅がどこまでを意味するか」と「meshがどこまで張り出すか」を決める。

### edge datum

端部構造の道路側を向いた垂直面の、道路側表面を横方向の基準面とする。これをedge datumと呼ぶ。壁厚の中心でも外側面でもない。

- 道路側の意味上の幅はedge datumまで
- 歩道幅はedge datumから外側
- 端部構造の下面と溝部分は道路側surfaceの一部
- 上面は歩道側surfaceの一部
- 上面幅は歩道幅を消費する。歩道 2.0mに上面 0.2mを置いたら残りの歩道面は 1.8mで、合計は 2.0mのまま

端部構造を足したことで道路幅や歩道幅を単純加算で広げない。溝を道路幅の外へ後付けしない。

### 三つの envelope

| envelope | 意味 | 用途 |
|---|---|---|
| layout envelope | 道路幅・歩道幅を測る意味上の外端。edge datumとlayout datumが属する | 車線、白線、幅の検証 |
| visible envelope | 上面・縁石など目に見えるmeshの最外端 | 電柱・標識など地上物の離隔 |
| structural envelope | 地中の基礎や下部張り出しを含む構造上の最外端 | 建物壁・敷地境界・埋設物との離隔 |

三者は一致しなくてよい。structural envelopeは、地中の基礎の分だけlayout envelopeの外へ出ることがある。

### 歩道がない場合

側溝の上面の外側を道路の外端とする。4 mの道路は、側溝の外側から外側までが4 mである。塀や門はその外に建つ。

- 上面、溝、路側はすべて道路幅の内側に置き、外へ張り出さない
- layout envelopeとvisible envelopeは一致する
- 垂直面は外端から上面の幅だけ内側にある。その位置はcontourが決め、Coreは動かさない

端部構造が隣のstripに収まらない場合は拒否する。側溝を小さくする、道路幅を変えるといった選択は上位が行う。

### 交差点と接続部

segment、corner、junctionでedge datumの意味を変えない。segment上のedge datumをconnection gate経由でjunctionのdatum curveへ連続させ、その両側に端部構造のsurfaceを派生させる。端部構造の形に合わせてdatumを局所的に内側や外側へ動かさない。

交差点で端部構造のjoinを実装しない範囲は、生成前に接続形状ごと明示的にunsupportedとして拒否する。segment meshだけ作ってjunctionで端部構造を消す、別の境界形状へfallbackする、といった処理はしない。

### 将来の object 配置基準

電柱・壁・金網・標識を置くとき、道路端を生成meshのbounding boxから推測してはならない。 次を区別する。

| 参照線 | 用途 |
|---|---|
| edge datum | 歩道の開始位置 |
| layout datum / layout envelope | 車線、白線 |
| road-side visible surface edge | 路面の見た目の端 |
| visible outer edge | 電柱の離隔 |
| structural outer edge | 建物壁・敷地境界の離隔 |
| profile固有socket | 金網、蓋 |

これらは設計上の区別であり、利用側ができるまで公開APIにはしない。

### 採用しなかった代替案

| 案 | 却下理由 |
|---|---|
| 端部構造を道路幅の外へ単純加算する | 歩道 2.0mに上面 0.2mを足すと 2.2mになる。設定幅と実際の幅が一致しなくなる |
| 歩道なしのとき上面を道路幅の外へ張り出させる | 4 mと指定した道路が、側溝の外側から測ると4.2 mになる。道路の幅は側溝の外側から測る |
| meshのbboxを道路端として使う | 派生結果から意味を逆算することになる。基礎や張り出しを足すたびに「道路端」が動く |
| 交差点でdatumを局所補正する | segmentとjunctionで幅の意味が食い違う。接続部だけずれる |
| width / height一組でL字溝を斜面として近似する | 溝底・垂直面・上面を区別できない。hard edgeも蓋の受け部も表現できない |

テストはproductionと同じ`ValidateGraphInvariants`を代表シナリオの観測点とseed付き操作列の各stepで呼ぶ。テスト専用の別不変条件や、派生値同士だけを比較する代替検査を作らない。

## Module boundaries

```text
include/city/road/input_types/
include/city/road/authoritative_types/
include/city/road/derived_types/
src/generation/     generate, segments, connections, markings, emit
src/geometry/
src/operations/
src/persistence/
```

`src/geometry/`はalignment、section、junctionの純粋幾何を持つ。ソースファイルの分割は実装責務を固定するために行い、工程数と一致させない。emitはauthoritative headerをincludeせず、adapterはauthoritative型を構築しない。幾何はgraphを読むがderivedを書かない。
