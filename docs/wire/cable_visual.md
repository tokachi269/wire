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

node / bundleテンプレート / lane / 保存済みplacement band単位でpatchを分離し、位置近似やband再探索で接続を推測しない。main cable patchはattachmentを通過せず、incoming/outgoing境界間をturn内側で単調に結ぶ1区間filletとする。

支持線を持つ線は、柱の前後で支持線から離れ、たるんで回り込む。離れる位置は柱の左右で別に、深さと最下点の位置は柱と線ごとに決める。最小の深さは`CableTemplate.connection_slack_m`で、腕金と金具を避ける量である。渡りが短いときは、線が曲がれる半径(0.6 mに太さの15倍を足した長さ)に収まる深さまで浅くする。離れる所では向きだけでなく曲がりも0から始める。離れた瞬間に曲がりきると、向きがつながっていても目には折れて見えるからである。支持線のない線と高圧はたるませない。

曲がる柱では、離れる位置を支持線からの切れ込みが余長以内になるところまで近づける。両側の張力が線を引き切るので、曲がりが大きいほどたるみは減り、直角以上では円弧だけが残る。どの線も柱の表面より内側は通さない。

径間では束の線が支持線に結束されて一緒に動く。柱を回る区間は結束されていないので、束の中の線ごとに別の深さで垂れる。端の柱で終わる線は金具で終わらせ、先を描き足さない。

機材の引き下げ線が柱の反対側へ回るときは、柱のすぐ外を通り、出口と接続部の向きを保って曲がる。

境界では`EdgeBodyCurve`のparabolic sag実接線とG1接続する。attachmentは参照として保持し、insulator/clampへの接続は別`LeadCurve`が所有する。

高圧の引留柱でジャンパ線が続く場合は、引留位置における被覆本線の接線を両端で引き継ぐ。行先のない終端は引留位置で止める。変圧器の取り出し口は引留位置より径間側の本線上に置く。

短い接続線の曲げにはケーブルの曲げ剛性と最小曲げ半径を目安として使う。引留ジャンパーは引留位置と本線の接線を保ったまま曲がり、同じ柱の各相で共通のケーブル設定を使う。`connection_slack_m`は自由に曲げられる短い接続部のふくらみ量（m）で、径間のたるみ比とは独立して調整できる。モデルに記録した出口・支持点・曲げガイドの位置は維持する。

`EdgeBodyCurve`は正式`CableCurve`とadaptive tessellationを共有する。attachmentは動かさず、境界はmain spanの外向き実接線を所定の水平距離まで延長した位置へ置く。短いspanでは水平距離をspan長の25%以下に制限する。

branch自体やfixture境界は、明示的なfixture/lead/jumper仕様が入るまでpatchを推測しない。source-edge途中分岐のsource projectionは`SavedBackboneSpanBinding`から解決した派生curveを評価し、port間chordで補間しない。

空中の分岐は、取り付いた本線を自分の側へ引く。本線は引かれた点で折れ、両端の支持点へ直線的に戻る量だけ動く。分岐の分岐は、上流の線が動いた後の位置から決める。引く量は分岐の長さに比例し、取付位置も本線に沿って少しずれる。両方とも派生表示だけに働き、保存された分岐点は動かさない。空中の点どうしをNodePatchでつながない。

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

membersはbase sectionと、そのlogical cableをつなぐNodePatch / Lead / Jumperから派生する表示用の構成要素である。線種ごとの`SpanVisualAssemblyTemplate`が固定member数と基準間隔を所有する。

Route Variationで生成した独立した束だけは、保存済みの所属とplacement keyから表示断面を決める。複数本を基準とする場合は本数を基準の前後に散らし、表示線径と間隔を同じ比率で変える。手動配置・高圧・単線指定・吊架付きはテンプレートの本数と線径を保つ。手動で同じplacement keyを使ってもRoute Variationの対象にしない。

表示断面は本線、柱を回る接続、分岐、ジャンパーで共通とし、延長・同じseedでの密度変更・保存復元で存続する束の断面を引き直さない。変化するのは断面内の各線で、線の中心経路・金具・たるみの計算は元の定義に従う。

幹線は硬いので、支持線から吊り輪の底まで1.6 mかけて下りる。吊り輪はその先から付ける。Route Variationで生成した束のうち、支持線を持ち、2本以上を基準とする物の一部は、複数の線の代わりに太い1本の幹線になる。どの束が幹線になるかと太さは、束のplacement keyから決める。幹線は内径60 mm以上の輪で支持線から吊る。支持線は輪の上端、幹線は輪の底を通るので、間に空きが見える。幹線は自分の硬さで滑らかに張り、結束された線の模様を付けない。輪は`VisualSupplementalKind::kHanger`で、Coreは中心線と半径だけを決める。輪の形は既製品なので、Blenderの模様を使わず、描画側が約46 cmの間隔で少しずつ変えて作る。

内径60 mmの輪は[東京電力パワーグリッドの共架の資料](https://www4.tepco.co.jp/pg/consignment/pole/pdf/sank20-j.pdf)の計算例、輪の間隔は従来の吊り金具の50〜60 cm([特許の記載](https://patents.google.com/patent/JP4098552B2/ja))と写真を参考にした。幹線の割合と太さ(基準の2.1〜3.6倍)は写真に合わせた値で、規格ではない。

logical cable centerlineは通常のsag curveを維持し、束全体または個別memberへ見た目だけのrandom wander、phase、twistを加えない。

main spanのsupport pathとmembersはhelixの内側に置き、support pathは内周上部に接し、membersは下側に配置する。helixはendpoint trim区間だけ生成し、電柱やattachmentへ接続しない。

visual memberの断面はcenter curveに直交するlateral/up 2次元平面へcompactに配置する。1本はcenter、2本は対向、3本は三角形、4本は正方形相当、5本以上は小さな決定的円形配置とし、packing solverは持たない。`visual_member_spacing_m`はmember中心間隔であり、実際の間隔は表示線径以上にclampする。

初期テンプレートでは線径に小さなclearanceを加えた密な配置とする。

基準断面offsetは線が続くendpointでは維持し、全memberをlogical endpointの1点へ収束させない。線がその柱で終わる側だけは、memberを支持線の留め具へすぼめて切り口を収める。authoritative Port / logical endpointはvisual member endpoint群の重心であり、member数に応じてPort、Span、Bundle、attachment、fixtureを増やさない。

Communication、Optical、support path、helixは同じlogical-span assembly pipelineの設定差で表現する。別のedge-bundle groupingやcategory専用の幾何生成処理を持たず、幾何的な近さからmemberを探索しない。

main spanのsagは`ResolvedSpanCurveInputs.effective_sag_ratio`を最終curveまで一貫して使う。高圧の各相は1つの倍率を共有する。それ以外の線は1本ずつ別の倍率を持つが、散らす幅は高圧と同じで、どの線もきっちり張って見える範囲に収める。垂れる向きは真下からわずかに横へ傾ける。景観の雑然さはたるみでは出さず、線の本数の増減、取付位置、機材の違いで出す。

`BundleTemplate.span_visual_assembly`は固定visual member数・間隔、support、helixを含むassemblyの正本設定である。visual member数は正本のconductor数と区別する。表示用memberを増やしても、Span、Port、Bundle、fixtureは増やさない。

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

GLBのparseとglTF `LINES` primitiveの抽出、asset catalog/family mapping、実asset extentの計測、piece tiling、`partKey`由来のpresentation-only variantと左右反転はWeb asset adapter / render materializationが所有する。

adapterはCoreの`VisualCurvePart.samples`をarc lengthで評価し、world-up基準frameへlocal X/Y/Zを機械的に写像する。sag、connection幾何、material、wire radiusを再判断せず、triangle faceのedgeをwire centerlineとして解釈しない。

模様は支持線に結束された束の線(`tied_to_messenger`)と巻き付けだけに付ける。低圧のように1本で張る線には付けない。それ以外は張力でなめらかに張るので、Coreのsampleをそのまま描く。結束された線は両端で模様のずれを0に絞り、金具の位置を外さない。点の間引きの許容誤差がLODの唯一の調整値になる。模様の描き方は[`pole_fittings.md`](pole_fittings.md#線の模様)が決める。

helixの局所巻き形状、半径を含むasset local offset、tessellationはGLBのauthored寸法をそのまま使い、Coreは配置axisとcontainmentのresolved radiusを決定する。`VisualModelInstance`はrigidモデル用のままとし、deformable cableをその経路へ押し込まない。

## Forbidden implementations

- 追加線やhelixを`SavedBackboneGraph` spanとして保存する。
- `CableSection`を第二のtopology正本にする。
- 幾何proximityからmember、carrier、support pathを推測する。
- viewer側でmember groupingやcontinuityを補正する。
- `CableMember`、`CableMemberGroup`、`WrapCable`、`SupportWire`を新しい中心型として増やす。
