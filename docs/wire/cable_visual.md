# Wire cable visual

この文書ではcable centerline、visual curve part、CableSection、span visual assembly、deformable cable asset materializationを定義する。topologyとplacementについては、[`state_and_persistence.md`](state_and_persistence.md)と[`generation.md`](generation.md)で定義した決定済み出力を使い、再判断しない。

## Cable curve

cable centerlineの正本入力は、attachment endpoint、gravity、sag、tangent policy、canonical direction、curve familyである。Bezier制御点を正本にはしない。`domains/wire/src/geometry/curve`がこの意味入力からsample、arc length、frame、boundsを生成し、具体的な計算方式は`CurveMethod`で差し替える。

main spanの既定方式はparabolic sagとし、支持点でsag勾配を持つ実接線を維持する。端点微分が0になるdecorative offsetをmain cable centerlineへ使わない。中心線へ横揺れのノイズを加えない。continuity policyは端点接線とhandleを決めるが、main spanのsag profileを別方式へ切り替えない。

`CableTemplate.sag_factor`はspan全体に1回適用する単一のratioであり、start/endごとの加算値ではない。Endpoint constraintを経由するcurve方式でも、両端へ同じratioを重複適用してはならない。このratioが指定する物理sag量は`endpoint chord length * ratio`であり、span長、pass種別、continuity、曲げ剛性を理由に別倍率で再解釈しない。

端点接線やハンドルの決定によって、sagの量を変更してはならない。

bundle lane、band、helix、noiseは安定したcenterlineとcanonical direction基準frameからvisual layerで展開する。G2接続は現時点の必須条件ではない。support/insulator leadとjumperはmain spanとは別のcurve familyとして扱い、未対応のcurve familyは、別方式へsilent fallbackせず明示的に拒否する。

span-local attachment blend方式は採用しない。continuousな本線接続部を各span端に個別に押し込むとsample polyline上でG1が崩れやすく、main spanから接続部へ不自然に切り替わる。

## Visual curve parts

現在は派生したデバッグ情報とキャッシュとして`VisualCurvePart`を持ち、最小単位を`NodePatchCurve`と`EdgeBodyCurve`へ分ける。未接続のterminal endpointには`NodePatchCurve`を作らない。末端へ新しいedgeを延長した場合は、一意な未接続endpointが2つ揃った操作でcontinuityを記録し、通常角ならそのpairをpatchが消費する。

branch追加後もmulti-incident全体を丸めず、continuityが明示するthrough 2-edgeだけを維持する。

node / bundleテンプレート / lane / 保存済みplacement band単位でpatchを分離し、位置近似やband再探索で接続を推測しない。通常のpatchはattachmentを参照し、incoming/outgoing境界間をturn内側で単調に結ぶ1区間filletとする。柱上の両端が同じ明示fixtureのwire socketに着座する場合は、そこで共通の接線をもつ2本の3次曲線で結ぶ。表示線が複数なら断面の中心が取付口を通る。

境界では`EdgeBodyCurve`のparabolic sag実接線とG1接続する。取付口を共有しない独立した引出しの接続は`LeadCurve`が所有する。

高圧の引留柱でジャンパ線が続く場合は、引留位置における被覆本線の接線を両端で引き継ぐ。行先のない終端は引留位置で止める。変圧器の取り出し口は引留位置より径間側の本線上に置く。

短い接続線の曲げにはケーブルの曲げ剛性と最小曲げ半径を目安として使う。引留ジャンパーは引留位置と本線の接線を保ったまま曲がり、同じ柱の各相で共通のケーブル設定を使う。`connection_slack_m`は自由に曲げられる短い接続部のふくらみ量（m）で、径間のたるみ比とは独立して調整できる。モデルに記録した出口・支持点・曲げガイドの位置は維持する。

`EdgeBodyCurve`は正式`CableCurve`とadaptive tessellationを共有する。attachmentは動かさず、境界はmain spanの外向き実接線を所定の水平距離まで延長した位置へ置く。短いspanでは水平距離をspan長の25%以下に制限する。

branch自体やfixture境界は、明示的なfixture/lead/jumper仕様が入るまでpatchを推測しない。source-edge途中分岐のsource projectionは`SavedBackboneSpanBinding`から解決した派生curveを評価し、port間chordで補間しない。

`NodePatchCurve`と`EdgeBodyCurve`はtopology正本ではない。source node / edge / span / bundle / lane、境界point、境界tangentをdebug/captureで見えるようにするための派生出力である。

描画やexport用に分割してもよいが、分割後のspan片が接続部curveのauthorityになってはいけない。長いrun全体を毎回正本として再計算する方式にはせず、dirty node + incident edge + 必要な1-hop程度の更新範囲に抑える。

scoped visual rebuildでは、`changed spans`、その端点でconnection visualを書き換える`affected nodes`、materializationのため読むだけの`context spans`を分ける。EdgeBody等のspan-owned partはchanged spanだけ、NodePatch/Jumper等のnode-owned partはaffected nodeだけを削除・置換する。

context spanの反対側nodeは削除対象へ昇格させない。contextが不足している場合に、既存connectionを削除したうえで通知せず処理を省くことは禁止する。

## CableInstance and CableSection

`Span`はtopology上の区間であり、描画上のcable識別情報ではない。`CableInstance`と`CableSection`はvisual derive層の概念であり、`SavedBackboneGraph`、Span、Bundle、Portの正本を決めない。

population sectionは同じ`logical_span_id`に属するspan visual assembly memberである。base sectionとpopulation sectionsはそれぞれ既存のendpoint、sag、curve policyから通常のbody curveを作る。

populationは`SavedBackboneGraph`、Span、Portを増やさず、配置できなかった場合は、省略したことを示す診断情報を残す。

旧cable populationのvisual-only duplicationをBundle本数のvariationとして使う経路は退役する。Bundle本数を`CableSectionLayout`の追加描画として生成せず、authoritative topologyが必要なBundleは通常のBundle / Port / Spanとして生成する。

`population section`は1 logical span内のvisual assembly memberだけを意味する。

## Span visual assembly

span visual assemblyは表示用の派生出力であり、authoritative topologyではない。assemblyの単位と識別情報の所有元はsource logical span / Bundleであり、Bundleの全topology laneを物理的に束ねるものではない。

1 logical spanは設定により1本または複数の近接visual memberとして描画できるが、Span、Port、Bundle、attachment、CableRun識別情報は増やさない。

membersはbase sectionと、そのlogical cableをつなぐNodePatch / Lead / Jumperから派生する表示用の構成要素である。`SpanVisualAssemblyTemplate`が基準本数と間隔を所有する。手動の束では指定本数を維持する。

Route Variationで生成した独立した束は、保存済みのBundleとplacement keyから1組の断面を導出する。基準が複数本のときは基準の前後に本数を散らし（標準の通信は1〜5本）、線径と間隔は同じ比率で変える。高圧・単線指定・吊架付きは本数を保つ。表示上の変化は本線、柱を回る接続、分岐、ジャンパーで共通とし、延長・同じseedでの密度変更・保存復元で存続する束の断面を引き直さない。

標準の新規路線では通信の高さの範囲に光の上側だけが重なるようにし、同じ腕に収まる場合と二段になる場合を作る。高さの入力範囲は[標準プリセット](../../web/src/profile/defaultBundlePreset.ts)、取付段の判定は[支持物の配置](generation.md)を参照。既存路線の高さと密度の変更基準は保存済みの指定を保つ。

たるみの路線方向の傾向はBundleとlaneに結びつけ、径間ごとの小さな差だけを両端の位置から決める。この2つの重みの比で既存のたるみ変化幅を配分する。どちらもゼロなら変化を加えない。高さや横位置の編集で線の性格を変えず、既存のたるみ倍率の範囲を守る。

logical cable centerlineは通常のsag curveを維持し、束全体または個別memberへ見た目だけのrandom wander、phase、twistを加えない。

main spanのsupport pathとmembersはhelixの内側に置き、support pathは内周上部に接し、membersは下側に配置する。helixはendpoint trim区間だけ生成し、電柱やattachmentへ接続しない。

visual memberの断面はcenter curveに直交するlateral/up 2次元平面へcompactに配置する。1本はcenter、2本は対向、3本は三角形、4本は正方形相当、5本以上は小さな決定的円形配置とし、packing solverは持たない。`visual_member_spacing_m`はmember中心間隔であり、実際の間隔は表示線径以上にclampする。

初期テンプレートでは線径に小さなclearanceを加えた密な配置とする。

基準断面offsetはendpointでも維持し、全memberをlogical endpointの1点へ収束させない。authoritative Port / logical endpointはvisual member endpoint群の重心であり、member数に応じてPort、Span、Bundle、attachment、fixtureを増やさない。

Communication、Optical、support path、helixは同じlogical-span assembly pipelineの設定差で表現する。別のedge-bundle groupingやcategory専用の幾何生成処理を持たず、幾何的な近さからmemberを探索しない。

main spanのsagは`ResolvedSpanCurveInputs.effective_sag_ratio`を最終curveまで一貫して使う。非HVは既存のhierarchical variationから小さな差を導出し、HVはvariation multiplierを適用せず従来値を維持する。

`BundleTemplate.span_visual_assembly`は基準visual member数・間隔、support、helixを含むassemblyの正本設定である。visual member数は正本のconductor数と区別する。表示用memberを増やしても、Span、Port、Bundle、fixtureは増やさない。

radiusが0の場合はsupport pathからのmember offset、member wire radius、helix wire radius、clearanceを含む最小半径をderived側で求める。contained memberはsupport pathのnormalized arc-length位置へ対応付け、helix内周から出ないように断面offsetをclampする。

CommunicationとOpticalは同じcompact packingとcontainment処理を使う。Opticalのsupport path、member、helixは同じcenter pathとcontainment radiusを共有する。

NodePatch / Lead / Jumperもmain spanと同じBundle placement key、logical lane、compact cross-sectionを使い、接続区間だけcenter curve 1本へ戻さない。support pathとhelixはmain spanだけの補助表現であり、接続区間へ重複生成しない。

明示radiusはsupport wireとhelix wireの径およびclearanceを収められない値を設定時に拒否する。

support pathはhelixと独立して有効化できる。全support pathはendpoint解決後に`make_primary_curve_between`で主曲線を1回構築する。`support_wire_pole_band_id == 0`はendpoint fixture socketまで解決済みのmember endpointを入力とし、endpoint trim区間で同じ接続点へ収束しながら中央部を線径分だけ離す。

正数bandは明示band endpointを同じ主曲線生成へ入力する。

helixはどちらのsupport endpoint方式でも利用できる。既定OPTICALはband 0を使い、placement高さ変更時もsupport、contained member、helix断面を同じmember endpointから再導出する。HV/LV/Opticalでcurve familyを分岐せず、複数laneはlaneごとのspanに1本ずつ派生する。

support-onlyではmember curveへcontainmentを適用しない。

helixは、logical span単位で派生するvisual partであり、識別情報を持たない。CableSectionとしては扱わない。memberの関連は`CableSectionKey.logical_span_id`による明示キーだけで解決し、別のCableSectionをcarrierとして保存する関係や幾何近傍探索は持たない。

assemblyはbase section、同じlogical spanのpopulation sections、support path、helixを一時的にまとめる。Bundleの複数laneを一つの束として扱わず、laneごとのlogical spanに独立して適用する。

## Render materialization boundary

Core visual generationはWire curve意味論を所有する。sagを適用した`VisualCurvePart.samples`、part kind / supplemental kind、boundary/tangent、wire radius、material/color、helixのresolved axis/radiusを派生出力とする。

Coreは具体GLB、asset family、authoring length、piece、variant、visual flipを知らない。

GLBのparseとglTF `LINES` primitiveの抽出、asset catalog/family mapping、実asset extentの計測、piece tiling、`partKey`由来のpresentation-only variantと長手軸180度flipはWeb asset adapter / render materializationが所有する。

adapterはCoreの`VisualCurvePart.samples`をarc lengthで評価し、world-up基準frameへlocal X/Y/Zを機械的に写像する。sag、connection幾何、material、wire radiusを再判断せず、triangle faceのedgeをwire centerlineとして解釈しない。

helixの局所巻き形状、半径を含むasset local offset、tessellationはGLBのauthored寸法をそのまま使い、Coreは配置axisとcontainmentのresolved radiusを決定する。`VisualModelInstance`はrigidモデル用のままとし、deformable cableをその経路へ押し込まない。

## Forbidden implementations

- 追加線やhelixを`SavedBackboneGraph` spanとして保存する。
- `CableSection`を第二のtopology正本にする。
- 幾何proximityからmember、carrier、support pathを推測する。
- viewer側でmember groupingやcontinuityを補正する。
- `CableMember`、`CableMemberGroup`、`WrapCable`、`SupportWire`を新しい中心型として増やす。
