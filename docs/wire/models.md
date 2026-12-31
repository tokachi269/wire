# モデル方針

この文書は、円柱で表した電柱などの自動生成placeholderを、電柱、碍子、変圧器、端子函、広告などの自作モデルへ置き換える際の設計方針をまとめる。特定のゲームエンジンは前提にしない。

## 位置づけ

`architecture.md`と`../architecture.md`の境界を変えない。Coreはbackendに依存しないcurve、bounds、model assembly、styleへの参照を出力する。mesh assetはadapter側で解決し、Coreはmeshを読まない。adapterはローカル座標での測定値を渡し、ワールド座標での配置と電線接続点はCoreが決める。

## モデルの3層構造とCoreテンプレート

柱上機材の固定パターンは`assets/wiring/pole_wiring.blend`を制作正本とし、`web/src/assets/pole_fittings.glb`へ出力する。`Fittings` Collection内の各パターンは電柱軸上のROOT Emptyを持つ。ROOTのtransformは比較展示用であり、adapterは指定ROOTの子階層をそのROOTのlocal座標で読む。内部の部品transformは保持する。取付高さと全体の姿勢は既存Coreへの配置入力に残す。

adapterはパターン全体を1つのrigid partとして登録し、そのlocal socketをGLBのEmptyから渡す。Blenderが固定部品の形状・相対配置を所有し、Coreがworld配置を所有する。GLBの子nodeをCoreのpartへ複写せず、同じ配置をTypeScriptで作り直さない。viewerは子nodeのMeshデータを既存のInstancedMesh経路で描く。共有はMeshデータの参照で判定する。

この移行はSoftware Architecture / Software Designの正本分離として扱う。変更範囲は制作blend、GLB、asset adapter、検証と制作手順。Core API、保存schema、topology、connectivity、row/endpoint fixture、Port、sagの担当箇所は変えない。rootの展示transform混入、axis変換の二重適用、共有Meshの複製を検証上の主なリスクとする。1パターンの移行を検証してから、固定配線と複数パターンへ進む。

| 層 | 内容 |
|---|---|
| mesh asset(fbx/glTF等) | adapter側。coreは読まない |
| model descriptor | meshから抽出し手動overrideを足した一時的な数値契約。engine非依存 |
| model assembly template | 配置に使うpart、socket、local transform。core正本 |
| core template | `PoleTypeDefinition` / `BundleTemplate`等。assembly idを参照する |

descriptorはエンジンに依存しない数値契約であり、エンジンを決める前に固定できる。bbox等の抽出は、descriptorを作るインポート処理で行い、Coreには入れない。

BundleTemplateの識別情報は`BundleTemplateId`とし、`BundleKind`は分類タグとしてだけ使う。asset / descriptor / viewerはkindからテンプレートを一意に推測しない。同じkindのテンプレートが複数ある場合も、参照・編集・population/regenerate scopeは必ず`BundleTemplateId`で渡す。

`bundle_templates`のkey、`Bundle.bundle_template_id`、backbone spec / saved graph / binding、random bundle rule、regenerate scopeも`BundleTemplateId`を使う。

kindで探すAPIはgrouping/filterとして複数idを返し、`BundleKind`から一意のテンプレートを引かない。

## 接続点: markerを正、bboxは粗い初期値

- 接続点(socket)はDCC内のnamed marker(empty等)、またはasset固有のadapterが明示するローカルanchorを正本にする。
  bboxから取れるのは全高・接地半径などの粗い値だけで、碍子の線受けや函の端子位置は原理的に出ない。
- 調整はDCC内でmarkerを移動して行う。アプリ内の数値入力では調整しない。
- scene内の近傍幾何からsocketを補完しない。markerが無いassetは、生成前bootstrapでadapterが
  model descriptorへ安定名付きanchorを明示する。

## 測定とoverrideの分離

- descriptor = 抽出結果(測定レイヤ) + 手動override(補正レイヤ)の合成。2つを混ぜて保存しない。
- overrideはmarker名・band名など安定キーで持つ。

## 再読込

model assembly更新時は、既存の更新操作がmodel instanceとvisual curve cacheを更新する。row/endpointの定義または割当が変わる場合は既存の配置規則から端点を再解決してから曲線を更新する。row/endpointを参照するSpanだけでなく、柱上機材の部品・socket変更やpole visualの変更も表示へ反映する。柱上機材の候補はカタログ全体から電柱ごとに選ぶため、row/endpoint対象Spanが空でもモデル更新を省略しない。adapter専用の再読込経路や、特定assembly id向けの更新処理は追加しない。

- 再抽出は測定レイヤだけを置き換える。overrideは残す。
- 差分report(marker消失、寸法変化)を出す。消えたmarkerを参照するoverrideは補完せずconflictとして報告する。
- coreテンプレートへの反映は既存post-edit経路に乗せる。placement-only差分はkReposition/kReshape、
  構造差分はunsupported/regenerate。モデル再読込専用の更新経路は作らない。

## 断面とテーパー

- 電柱は円柱に限定しない(四角柱等がある)。descriptorにはsection(h)を数点サンプル
  (接地・各band高さ・頂部)で持つ: shape(circle / rect / octagon等)+ 寸法。連続関数や断面解析はしない。
- coreはbandごとの外接円半径として消費する(center hintのclearance等、既存C80系)。
  方位依存の半径はv1では扱わず、見た目上必要になった時に精緻化する。
- 四角柱は面が向きを持つため、バンド・広告のplacementを面にスナップする拡張は将来課題としてメモに留める。
- 精度が要る高さだけoverrideで補正する。
- v1のmesh beltは円形poleに限定し、配置高さの`pole_radius_at_height_m`へ径方向scaleする。
  非円形断面や幅方向の完全なテーパー追従は対応済みとしない。
- beltモデルはadapterが渡すsource authoring radiusに合う寸法でauthoringする。現行assetではその値が
  pole mesh下端径に由来していても、Coreはmesh下端、bbox、`h=-2m`を取付基準として読まない。
  adapterはdescriptorの`radialReference`としてsource authoring radiusを固定し、ring断面をその半径へ正規化する。
- beltのlocal mount anchorはcenterとする。Coreは配置高さでtarget pole radiusを
  `pole_radius_at_height_m`から求め、最終radial scaleが
  `target pole radius / source authoring radius`に一致するように同一scaleをring断面の2軸へ適用する。
  belt幅方向のscaleは常に1.0とする。
- Contract tags: `belt_mount_anchor_center`, `core_does_not_use_mesh_lower_h_or_bbox`,
  `belt_radial_scale_target_over_source`, `no_belt_clearance_field`, `no_belt_vertex_deformation`.
- この近似ではbelt幅内のtaperをasset形状に委ね、板厚の径方向成分も半径比に応じて伸縮する。
  clearanceフィールド、下端・上端半径、頂点単位の径方向変形、専用shader、高さ別belt assetは持たない。

## 変圧器のバンド

制作・登録経路と編集手順は`pole_fittings.md`を参照する。

beltは円環1つなので配置高さの`pole_radius_at_height_m`へradial scaleできる。変圧器のバンドは電柱とタンクの両方を1周する閉ループであり、2つの円の共通接線で形が決まるため、単一transformでは電柱径に追従しない。したがってバンドは焼き込みとし、fit modeは`kRigid`に限定する。

- バンド形状と各部品の相対位置は`assets/wiring/pole_wiring.blend`内に保持する。`tools/blender/export_fittings.py`は編集済みのCollectionを書き出すだけで、形状や座標を再生成しない。
- 取付高さ7.26mは既存のCore配置入力としてadapterに残す。パターンROOTのlocal原点をその取付高さの電柱軸へ置く。バンドはこの高さの公称径向けのrigid meshであり、取付高さや柱径が大きく変わる場合の自動fitはしない。
- 取付高さが公称から1m動いても電柱半径の差は7mm程度で、バンドの板厚と同程度に収まる。高さ別assetは持たない。
- 固定支持腕はGLB内の別nodeとして保持し、左右でMeshデータを共有する。可変rowの腕金は既存Coreのassemblyに残す。
- 電柱への付き方と、どこまでを1モデルに含めるかは`pole_fittings.md`が決める。
- assetを焼き直したら再読み込みだけでよい。assemblyは手で上げるversionを持たず、bootstrapは既存assemblyとの差分をそのまま上書きする。descriptorVersionはbounds、anchor、socketのハッシュなので焼き直しは自動で検出される。

## 電柱本体の長さ

- 電柱本体は長さ別meshを基本的に持たない。十分長い本体meshを使い、地面下への埋まり量で見える高さを吸収する。
- pole adapterはBlender primitive生成設定のtop diameter、visible height、taper ratioから線形半径profileを
  固定し、`PoleTypeDefinition`へ渡す。Coreはmeshを読まず、この完成済み数値を`pole_radius_at_height_m`の正本として使う。
- `kPoleHeight`はassetが持つ断面寸法を保ち、PoleType基準高に対する高さ比だけを長手軸へ適用する。
  柱の上端は鋼製の筒が覆う。コンクリートを止める高さはBlenderの`pole_body_end`が決め、半径profileはその下のテーパーをそのまま頂部まで伸ばした値にする。
  表面fixtureとbeltも同じ半径profileを使うため、pole meshと別のテーパー式を再解釈しない。
- 標準の柱体と柱頂金具には `kUnitPoleHeight` を使う。地上高1 mあたりのローカルZ座標・Zスケールに実際の柱高を掛けて、部品とsocketを配置する。旧データに高さの異なる柱種が混在しても、同じassemblyを共有できる。
- mesh adapterが存在しないheadless Coreでは、半径profileが未設定の場合だけpole kindの既定近似を使う。
- 取付位置はmesh下端基準にしない。地面基準またはpole local height基準で扱い、埋め込み量でport、socket、金具位置がずれないようにする。
- domains/wire/templateが持つのは高さ、見える高さ、中心軸、local frame、section/radius等の数値契約であり、meshの下端や三角形面を取付基準にしない。
- 何角柱として描くか、LODをどう切り替えるかはrender/asset側の都合とする。部品配置は、pole local frame上の高さ、角度、半径方向offsetで表す。meshの面番号は使わない。
- 長さ別meshやend-middle-end分割を検討する対象は、横柱、腕金、吊り金具、クランプ列、バンド付き部品、端部形状を持つケーブル装飾などに限定する。電柱本体は対象にしない。

## 自作モデルとfitの境界

| 種別 | 扱い |
|---|---|
| 電柱本体、碍子、変圧器、端子函、広告板 | 自作mesh |
| ベルト・バンド類(狭い円形断面用v1) | 自作mesh + 配置高さの径方向scale |
| 腕金(crossarm) | 自作mesh。柱へ留める金具と同じrow assemblyに含める |

beltのfitは単一transformで表せる円形柱近似に限定する。非円形断面や幅方向の変形が必要なら、このfit modeを拡大解釈せず別シナリオとして設計する。

## モデル配置のownerと親参照

| owner | 配置するモデル |
|---|---|
| `Pole` | pole visual assembly(body、電線非関連装飾) |
| `SavedBackboneRowKey` | `PlacementRule::at_row`のrow fixture assembly(crossarm、belt) |
| `Port` | `PlacementRule::at_endpoint`のendpoint fixture assembly(insulator、clamp相当) |
| Span anchor | `PlacementRule::interval`のspan上assembly(テスト用。既定テンプレートでは未使用) |
| Entity-layer `Attachment` | span途中のinline model |
| Core derived decoration | `Pole` / `SupportNode` / `Span`由来の局所detail modelと短い配線をCore visual outputへ派生 |

Coreのモデル契約には用途名を持ち込まない。assemblyが持つのは、part、local transform、限定されたfit mode、名前付きsocketだけである。socketを持たないassemblyは表示だけに使い、curve endpointを変更しない。

Core derived decorationはauthoritative entityではない。Bundle、lane、socket binding、生成済みモデルID、local cable ID、collision結果、equipment listは保存しない。ただしWireドメインの意味を使うため、viewer adapterではなくCore visual generationが、名前付きsocket、既存Bundle/Port/row/carrier情報、CableTemplate appearanceから`VisualModelInstance` / `VisualCurvePart`を再導出する。

既存のentity-layer span Attachmentの保存形式と意味は変えない。

model assemblyのworld materializationはCoreが所有し、初回生成とpost-editで同じ経路を使う。asset adapterはGLB/node/Empty由来のモデルとsocketのメタデータを渡すだけで、Wireの接続先、curve、materialは判断しない。

GLBを読む責務はasset adapterに留める。adapterはモデルのkey、local transform、名前付きsocketのメタデータを`ModelAssemblyTemplate` / `ModelAssemblyPart` / `ModelAssemblySocket`としてCoreへ渡すが、`connect_*`socketからcarrierを探したりlocal cable curveやmaterialを決めたりしない。

socket名のWire上の意味はCoreだけが解釈し、CoreはGLB parserを持たない。`VisualModelInstance`はderivedキャッシュであり、Pole、row、PortやSavedBackboneGraphへモデルinstanceの識別情報を追加しない。

deformable cable patternもmesh asset自体のparse、catalog、authoring extent、局所deformationはadapter側に置く。Coreはsagを適用したcurveとWire semanticだけを返し、GLB asset識別情報を`VisualModelInstance`や保存スキーマへ追加しない。

未完成のsupport detail catalogは、Coreの派生・保存契約を変えずviewerのpresentation availabilityとして非表示にしてよい。この境界で配置、接続先、curve、material意味論を再計算してはいけない。

lowered endpointのsocket/endpoint契約は[`generation.md`](generation.md)のPlacementを正本とする。旧`support_world -> endpoint_world`の`SupportArm` placeholderは生成しない。

row fixtureとPort fixtureは汎用のmodel assemblyから派生し、用途を表す旧来のboolや高さのscalarを判断に使わない。viewerが不足したfixtureを推測して補ってはいけない。

配置されるinstanceの親参照は次の3種だけに限定する。

| 親参照 | 意味 |
|---|---|
| `MountRef::pole_frame` | `PoleFrame`やlayout yawから作ったroot frame |
| `MountRef::span_anchor` | curve上の純関数anchor frame |
| `MountRef::instance_socket` | 親instance IDとsocket名 |

world transformはmount graphの解決関数が親チェーンを辿って合成する。深さは固定しない。socket欠落や循環はunsupportedとして明示し、近傍幾何やモデル名から補完しない。row/endpointの現行2配置もこの機構へ載せる。row fixtureは`pole_frame`、endpoint fixtureはrow側の`endpoint_mount_socket`がある場合は`instance_socket`、無い場合は`pole_frame`を親にする。

wire endpointはendpoint fixtureの`wire_socket`から得るが、layoutが決めた接続点へsocketが一致するようfixture rootを解く。socket local offsetでPort高さやbranch down policyを再決定しない。

## 回転とpole local frame

`rotation_euler_deg`は`RotateEulerXYZDeg`の実装順を正本とする。local pointへX回転、Y回転、Z回転をこの順で適用する(`X -> Y -> Z`)。逆変換はZ、Y、Xの逆順で戻す。

`BuildPoleFrame`は次の手順でpole local frameを作る。

```text
origin  = pole.world_transform.position
forward = RotateEulerXYZDeg(WorldForward, rotation_euler_deg)
lateral = RotateEulerXYZDeg(WorldLateral, rotation_euler_deg)
up      = RotateEulerXYZDeg(WorldUp, rotation_euler_deg)
```

その後、`layout_yaw_deg - rotation_euler_deg.z`だけ、すでに傾いた`up`軸まわりに`forward`と`lateral`を回す。`up`はlayout yawでは変えない。つまりtiltはpole instanceの物理姿勢、layout yawは同じpole上のrow/port配置軸をpole軸まわりに回す派生入力である。

`WorldForward`はlocal X、`WorldLateral`はlocal Y、`WorldUp`はlocal Zの基準軸である。Port、row fixture、endpoint fixture、belt fitはこの`BuildPoleFrame`の`forward/lateral/up`を読む。

adapter/viewer側でEuler順やlayout yaw合成を再解釈しない。

柱上機材も`BuildPoleFrame`からroot姿勢を作る。取付方向の変更では、電柱の物理的な`up`を保ち、その軸まわりにまとまり全体を回す。電柱のEuler Zだけをrowのyawへ置き換えると、傾きの方位まで変わり、取付基準が電柱軸から離れる。部品の相対配置と外部socketは、同じrootから変換する。

同じ派生rowに属するPort位置、row fixture、endpoint fixture、wire socket、curve endpointは、同じ`layout_yaw_deg`から作った`PoleFrame`を使用する。pair promotionでrow frameが変わる場合はPort識別情報を維持したまま位置を再導出し、binding yawとPort位置を一つのexact frame更新として適用する。

派生物同士の一致だけでなく、Portをそのframeへ戻したlocal lateralが正本のband、placement lateral、lane spacingから得るanchorと一致することを不変条件とする。

テンプレートの配置指定は`PlacementRule`のリストで表し、bit flagは使わない。

| 指定 | 意味 |
|---|---|
| `PlacementRule::at_row` | 既存のrow fixture相当 |
| `PlacementRule::at_endpoint` | 既存のendpoint fixture相当 |
| `PlacementRule::interval` | spacingとphaseでspan上にanchor frame列を作る純関数 |

外部APIの`rowFixtureAssemblyId` / `endpointFixtureAssemblyId`は互換入力として残すが、意味解釈はadapter 1箇所で`PlacementRule`へ変換する。モデルmaterializationは旧フィールドを直接読まない。

`interval`は現時点では機構証明用で、既定テンプレートには載せない。姿勢は配置規則の種類ではなく`world_up` / `align_tangent`のorientation policyとして直交させる。

v1のwire socketはcurve endpointの位置を決める。socketのdirectionはdescriptor/assemblyへ保持するが、現行のcurve tangent authorityにはしない。挿し込み型のfixtureもadapterが測定長とwire socketを渡し、Coreは部品の用途名やGLB軸を知らず同じMountRef/PlacementRule経路で配置する。

方向をG1拘束へ使う場合は、continuity policyとnode patchの契約を含めて別シナリオとして設計する。

## 電線と機材の接続ディテール

普段のゲーム視点で、どの本線から枝が出て、どこで支えられ、どの機器に入るかを目で追えることを目標にする。引通しと引留の外形、束がほどける位置、空中で曲がる線や余長を優先する。バインドの巻き数やカバーの内部は省略できる。資料では、変圧器引下線の支持位置と本線からの取り出し位置（1ページ）、吊架金具とSVケーブルが曲がり始める位置の違い（4ページ）を見る。[東京電力「テープレスカバ・バインドレス機材対象箇所」別紙3](https://www.tepco.co.jp/corporateinfo/procure/plan/invited/pdf/rfp_cvbnd_trgt3-j.pdf)

### どの違いを実行時に扱うか

| 場面 | 配置を決めるもの |
|---|---|
| 碍子と一体に見えるカバー | 碍子と一緒に動く外形はそのモデルに含める。電線を包む部分まで作るなら、引通し・引留・終端で実際に線が出る側と向きを見る。腕金の軸に沿って両側へ突き出す形を全柱に使うと、終端で片側が宙に残る。 |
| 高圧・低圧の本線から機器へ取り出す枝 | Coreが対象の本線と柱のどちら側の区間かを特定する。金具を使う場合は線上の位置と接線から姿勢を決め、枝線の端をそのsocketに合わせる。途中に支持碍子がある装柱では、引下線はそこを経由する。 |
| 短いリード線の結束具・スリーブ・被覆 | 装柱内の固定配線なら形に含める。両端が別々に動く線なら、金具はその線の一点、被覆は区間に追従する。線が伸びても金具の寸法は保つ。 |
| 玉碍子・端子函 | 本体が線の一部を占め、線が入口と出口で途切れる。下記のSpan上の`Attachment`と区間置換の対象になる。 |
| 柱間の分岐・SVケーブルの吊架 | ネットワーク上の枝を描く場合は[既存の空中分岐の接続関係](generation.md#identity-mapping)を使う。吊架では、支持線に金具が付く位置と、ケーブルが曲がって支持線に沿い始める位置を別々に表せるかを見る。写真で線が交差しているだけでは接続は決まらない。 |

設備を増やすときは、まず既存のモデル、socket、配置規則の指定で表せるかを見る。たとえば結束具と分岐金具は、線上の位置・向きを求める計算を共有できる。枝線を伴う場合だけ、その枝の接続先も決める。装柱内の固定配線と、別々に動く機材を結ぶ線の分担は[柱上機材の規約](pole_fittings.md#rowに付くパターン)に従う。

### 共通化の単位

一度に試すのは、本線から機器まで配線をたどれる一場面とする。M01なら高圧の取り出しと支持碍子、低圧の束がほどけるところまでを一緒に見る。直線・曲がり角・終端に同じ装柱を置くと、取付向きや本線の片側が欠けることで破綻する案を早く見つけられる。個々の部品の出来は実装側で確認し、使う人には装柱として見たときに選択の余地がある点を示す。

「機器の出口」「支持」「分岐」「結束」は図や写真を読むときの呼び分けである。これをそのままCoreの型にする案は保留している。以前、カバーを独立した部品にして腕金の向きに合わせたところ、曲がり角で電線から外れ、終端で線のない側にも突き出した。新しい指定を検討するときは、何を動かすと何が一緒に動くかを見る。本線のたるみを変えたら分岐金具と枝線の端はともに本線に追従し、腕金を動かしたら支持碍子がついてくる。この差を既存の指定で表せるなら、機材の追加はモデルと配置データで済む。

M01の機器socketは、柱の前後で導通する本線を1本と数えて接続する。対応する2区間は保存済みのrow continuityから取得し、両側から取り出せるときは、その2区間の取り出し候補のうち機器socketに近い方を使う。終端では存在する側を使う。本線を選んだ後に、実際に描く線上の弧長から位置と接線を求める。短い区間では中央を越えない。高圧は途中の支持碍子を経由し、同じ位置・向きの機器socketから出る線は出口でしばらく同じ経路を通る。[M01の比較結果](../status.md#m01の取り出し位置の比較)

M01では、本線の取り出し口と機器側の共通出口に金具を置く。BundleTemplateの `tap_assembly_id` と `outlet_binding_assembly_id` で、それぞれに使うモデルを指定できる。 支持線のない空中分岐も、同じ `tap_assembly_id` の継手で本線につなぐ。

- 分岐コネクタは本線の接線に沿わせ、枝口を支持碍子または機器の側へ向ける。枝線の端と最初の向きはコネクタのwire socketに合わせる。
- 結束具は同じ機器部品から同じ位置・向きに出るリードが二本以上あるとき、全てが重なる直線部分の末端に一個置く。一本だけの出口では省く。
- どちらも一個のrigid partを実寸で用いる。モデル原点を線上に置き、ローカルX軸上の `line_in` と `line_out` で取付に必要な長さを示す。枝口のあるモデルは+Z側を枝側、+Xをその方向への本線軸とする。使える長さが足りない場合は配線だけを描く。[制作元のblend](../../assets/wiring/pole_wiring.blend)

Coreは金具の位置・姿勢をリードと一緒に再生成する。viewerはその結果で同じメッシュを配置する。玉碍子で隠す区間は既存のSpan Attachment、柱間分岐の支持線と分岐先は保存済みの接続関係で扱う。[装柱と接続部の確認結果](../status.md#m01の接続金具)

現行の`at_row`と`at_endpoint`は支持部の配置に使える。`interval`は両端を結ぶ直線を基準にしており、柱際では[表示される本線の曲線が切り替わる](cable_visual.md#visual-curve-parts)。下記の`Attachment`はSpan上の位置・socket・線の区間置換を扱う。`AttachmentTemplate`に表示モデルの参照はなく、短い引下線は表示用の`VisualCurvePart`として生成される。固定配線には結束を描き込める。機器の共通出口を外れた短い線の任意位置や繰り返し配置は未対応。

柱間分岐では、保存済みのsource edge・edge bundle・laneが支持線とケーブルの組を決める。支持線を描く束には `support_branch_assembly_id` で分岐金具を指定する。金具は本線側の支持線に沿い、枝側の支持線は金具のwire socketから始まる。ケーブルは金具から少し離れた位置で対応する表示線から取り出し、曲がって枝側のケーブルに合流する。枝線は本線の中から出て分岐金具を通るので、太さの違う線どうしでも切り口は見えない。分岐は本線を鈍角の側へ曲がって離れる。支持線のない区間と交差だけの線には吊架金具を置かない。操作と保存する分岐の識別情報は[空中分岐の契約](generation.md#identity-mapping)に従う。

たとえば玉碍子をユーザーがSpanに取り付けた場合は、どのSpanのどこに置いたかを保存する。一方、M01を置くたびに本線と装柱から決まる引下線と金具は、その都度まとめて導出できる。線上の位置を求める計算を共有しても、自動で付く金具を一個ずつ保存する必要はない。

試作で別の場面にも同じ判断が必要になったら、その判断を既存の担当箇所で共有する。場面ごとの例外が重なる場合は、接続先の選び方やモデルに含める範囲を見直し、合わなかった案は置き換える。試作の距離や例外をそのまま全線種の設定や保存項目にしない。Cities: Skylines IIの[歩道上の反復配置](https://github.com/CitiesSkylinesModding/PrefabDumpMax/blob/1c002273a0e3e30532c47bfbcb34c8fe2b92dad2/Dumps/current/Game.Prefabs.NetPiecePrefab/Sidewalk%20Piece%203.5/Sidewalk%20Piece%203%252E5.Prefab#L192)と[電柱側の取付位置](https://github.com/CitiesSkylinesModding/PrefabDumpMax/blob/1c002273a0e3e30532c47bfbcb34c8fe2b92dad2/Dumps/current/Game.Prefabs.StaticObjectPrefab/PowerLinePole8m01/PowerLinePole8m01.Prefab#L27)は、この分担を比較できる例である。Wireで採用する範囲は、ゲーム画面に出る差と、次の装柱を追加するときに必要な指定の量で決める。

## 表面占有(重なり回避)

- 電柱meshは素のテーパー柱にし、柱表面を占有するもの(昇降ボルト、バンド、広告、端子函)は
  すべてplacement対象にする。占有は、poleごとに高さ区間と角度区間の組を列挙して管理する。
- mesh同士の実行時衝突判定はしない。宣言済み区間の照合のみで解く(placement reserveと同じ考え方)。
- ボルト等を焼き込んだmeshを使う場合は、descriptorにkeep-out zone(側・高さ範囲・角度)を宣言させる。

## span内モデル(玉碍子・端子函)

既存機構を使う。新概念は追加しない。

- 正体はspan上のAttachment + socket + `AttachmentLineInteractionMode::kReplaceWithInternalPath`。
  元curveの`replaced_interval`をhiddenにし、socket間をつなぎ直す。
- `internal_path`が無い置換は合法。モデル本体が区間を埋める前提として、元curveの区間だけをhiddenにする。
- 玉碍子: socket 2つ + 区間置換。線はsocket Aで終端し、碍子長ぶんhidden、socket Bから再開。
- 玉碍子に沿って回る巻付線はモデル内部の固定配線。辺と半径の制作・書き出しは[固定配線の規約](pole_fittings.md#パターン内部の固定配線)に従う。Spanの置換範囲は両口のsocketで決める。
- 端子函: in/out socketで幹線を函へ落として出す。引込線用socketを追加すれば降り線の接続点になる。
- socket位置はmodel descriptorのmarkerから供給する(上記3層構造と同一の経路)。
- descriptorから`AttachmentTemplate`へはpure functionで変換する。`line_in` / `line_out` markerを
  main line置換の必須socketとし、`drop` markerは補助socketとして保持する。欠けたmarkerは補完せずconflictにする。
- 既存sceneへの反映は`UpdateAttachmentTemplate`を使う。モデル再読込専用の登録・更新経路は作らない。

自動配置では、先に接続関係から本線・支持線・引留位置を決め、使える金具をその線に載せる。玉碍子を外すと架空地線は一本につながり、高圧の引留とジャンパーの経路は保たれる。手動・自動とも、取付中心の弧長に入口・出口のローカルX位置を加えた区間を置換する。光の分岐を編集したときは、取出し口に近い本線のクロージャ配置も更新する。

DistributionPoleとCommunicationPoleは、柱体と柱頂金具を共有し、新規の柱高はともに12.35 m。通信・光の支持帯は柱種ごとの設定を使う。高圧の上に架空地線を一本通し、柱頂の金物で受ける。玉碍子は地線、光クロージャは吊架された光ケーブルの区間を自動置換する。線の途中に入る金具のassemblyは、partを複数持てば候補の並びになり、場所ごとにどれか1つを使う。入口と出口は制作blendのマーカーから読み、支持線はクロージャの上を通す。

- 架空地線は両端が電柱の高圧径間に一本。`peak_tip` を持つ柱頂の金具は、架空地線が来る柱にだけ付く。標準配電柱は地上高12.35 mで、高圧腕金の設置基準は従来どおり。玉碍子は4 m以上の径間で片側の柱頂から約0.95 mの位置に一個付く。
- 光クロージャは吊架された光ケーブルで表示長8 m以上、取付候補の周囲1.2 mに本線からの分岐がない場合に一個付く。ケーブルと巻付けを開き、支持線は連続させる。分岐との距離は、金具を配置した後の各ケーブルの実際の取出し口から測る。取付中心は表示ケーブル上に置き、支持線に必要な空きはモデルの外形と取付口に合わせる。距離はゲームで用いる初期値。置く位置は電柱のすぐ横にする。中心は柱から1.0〜1.4 mで、箱の柱側の端が柱から数十cmに来る。実物の写真を見比べて決めた値である。クロージャの付く側では、線の余長を柱際に垂らさず、すぐ支持線に沿わせる。巻付け線がこの範囲から始まるときは、クロージャの先から始める。空中分岐の側へは寄せない。
- 高圧の引留部では、碍子から本線をつかむ位置まで細い支持ワイヤーを張る。被覆電線は未接続の終端ではこの位置で終わる。引留端どうしが接続される場合は、両側の本線から接線が続く曲線で結ぶ。
- M01の引下線は、支持碍子を経て引留より径間側の分岐コネクタにつなぐ。標準の長い径間では本線に沿って碍子から引留まで0.48 m、変圧器の分岐まで0.95 m。短い径間では順序を保って距離を縮め、金具の入る余地があるときに表示する。取出し距離が引留の長さに満たない設定でも、接続先は切詰め後の被覆本線上に保つ。
- 形状と出入口は `assets/wiring/pole_wiring.blend` の「架空地線　玉碍子」「光　クロージャ …」「柱頂　架空地線の支持」で編集する。既存の `tools/blender/export_fittings.py` で書き出すと、線の端も編集後のマーカーに追従する。

### 取付条件の正本

- 線上金具の最小径間長・端からの距離・分岐との離隔・機器の取出し距離はBundleTemplateが所有する。初期値はCoreの標準テンプレートから取得し、保存した値をモデル再読込で上書きしない。距離は有限かつ非負とし、不正な更新は反映前に拒否する。
- `connect_<hv|lv|comm|optical>_<n>` は配置と配線で同じ解釈を使う。不正な接続名は登録・更新時に拒否する。
- 引留は保存済みの継続関係と端点の処理状況から決める。表示断面を広げても引留は失われず、各ジャンパーは対応する表示線の引留位置と接線を使う。架空地線と引留線は通常の支持線の表示設定によらず、支持線の材質・径の更新に追従する。

### 決定済みの派生規則

- モデルposeはcurveから一方向導出する: pose = 弧長s位置 + tangent frame。socket世界位置はposeから導出し、
  線の端がsocketへ合わせに行く。モデル位置へcurveを寄せる逆方向は禁止。
- 保存済みのAttachment同士の置換区間が重なる場合は、従来どおりvalidatorで報告する。位置や内容を自動修正しない。
- 自動配置は、同じ線の既に隠れた区間を空きとして扱わない。手動の非表示・置換は内部経路の有無にかかわらず優先し、重なる自動候補は金具の配置と全表示線・巻付線の切断をまとめて見送る。候補を移動したり保存したりしない。区間が空けば通常の再導出で再び配置する。
- 判定は元の線に沿った弧長で行う。端で接するだけの区間、通過・経路追加だけのAttachment、同じSpanから派生した別の線は競合しない。たとえば高圧の被覆本線を置換しても、架空地線上の玉碍子は残る。

### 未決(別タスクで決める)

- 点荷重によるsag変形(重い函で弛みが折れ線化)は現行scope外。やる場合はcurve profile hint拡張(C277系)。

## 依存する解除項目

merge_readiness.mdのunsupported保留一覧のうち、モデル対応を進めると優先度が上がるもの。

| 項目 | 理由 |
|---|---|
| `UpdateAttachmentTemplate`の構造差分 | socket追加/削除/id変更、mode変更、internal path本数/socket参照/kind変更は、使用中attachmentの意味を変える再読込conflictとする。conflict解決の正本/退役規則が設計されるまで状態変更前に拒否し、構造lifecycleとして別設計にする |
| `UpdateAttachmentTemplate`の幾何差分 | socket位置/方向、internal path local_points/coil値は既存更新経路でkReshapeし、対象spanを再導出する |
| endpoint attachment生成/退役規則 | `CableTemplate.default_endpoint_attachment_template_id`はbackbone pipelineが`AttachmentOrigin::kDefaultEndpoint`のendpoint attachmentだけをreconcileする。user attachmentは保持し、退役spanにuser attachmentがあればregenerateは状態変更前にunsupportedとする |

## レンダラ移行との順序

wasm + three.jsへの移行を予定しているため、モデル作業を2つに分ける。

- エンジン非依存部分(descriptor契約、marker規約、socket接続、replaced_interval、表面占有)は
  レンダラを待たずに進める。
- meshを画面に出す部分(glTF load、instancing、material、LOD)は
  three.js側で初実装する。desktop viewer(raylib)にmesh loadingを実装しない(捨てる投資になる)。
- three.js化自体は、既存出力(VisualCurvePart / renderキャッシュ / placeholder)だけを描く最小縦スライスを
  モデルより先に通す。wasm境界を渡るのはcoreの派生出力のみとし、JS側に判断を持たせない。

## 進め方

1. descriptor契約(marker命名規約・項目)を文書で固定する
2. 電柱1・碍子1・変圧器1の3体だけdescriptorを手書きしてviewerで回す(抽出ツールは書かない)
3. 再読込・override・conflict報告のループを固定してから、bbox/marker抽出を自動化する
4. crossarmとmesh beltを同じrow assemblyとして表示し、円形pole向けradial fitを確認する

importパイプラインの実装から始めない。契約 → 手書き検証 → 自動化の順とする。
