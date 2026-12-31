# Wire generation

この文書では、Wire backbone生成の処理段階、配置、識別情報の対応、生成・再構築、検証境界を定義する。操作×状態と操作ごとのライフサイクルは[`backbone_operation_semantics.md`](backbone_operation_semantics.md)、正本と保存状態は[`state_and_persistence.md`](state_and_persistence.md)を正本とする。

## Pipeline

`GenerateFromBackboneSpec()`は`domains/wire/src/generation/backbone`のpipelineだけを呼ぶ。未対応入力はv1へfallbackせず、状態変更前に`unsupported`を返す。

処理順は次の通り。

1. 入力の`prepare`と`check`
2. graphから操作中endpointの候補関係と暫定rowを確定
3. duplicate edge bundle/span bindingをpreflight
4. intentとsupport groupを確定
5. pole、bundle、port、spanを生成
6. `SavedBackboneGraph`とbindingを保存
7. rules、layout、geom、drawを保存

context linkは判断入力であり、生成・保存対象ではない。T/cross/branchのkind enumは作らず、continuityと派生rowの組合せで表す。

backbone pipelineの実行入口は`build(build_input)`だけである。通常生成と保存範囲の再生成は、同じpipelineへ異なる`build_input`を渡す。regenerateは`CoreState`の編集後操作として扱い、pipelineの処理段階にはしない。

`build_input`はgraph、処理対象のbundle scope、local path mappingを保持する。通常生成は`prepare`済みgraphから`build_input_from_spec`で入力を作り、saved-scope再生成は保存済みbackbone識別情報から復元したgraphを`build_input_from_saved_scope`で入力にする。

Bundleテンプレートやpole typeの変更差分は、pipelineの入力にoverrideとして持たせない。trial/proposal側の状態へ反映してから、同じ`build`を通す。

`prepare()`はまだpipeline memberにgraphを構築する既存構造を残している。次段階で必要なら`prepare()`自体を`build_input`生成器へ寄せる。`build`はpairs -> intent -> groups -> topo/emit -> save_graph -> rules -> layout -> geom -> drawの共通段階列を通す。

adapterはpair / emit / rules / layout / geom / drawの判断を持たない。操作固有の差分はpost-edit APIと`regenerate_backbone_edge_bundles`側に留め、pipelineへ別段階や専用fallbackとして持ち込まない。

## Placement

pole local frameの配置原点はpoleのtiltを含む中心軸とする。mesh表面やmesh下端を原点にしない。`PortPlacementBand.lateral_center_m`は中心軸から測ったbandの既定位置であり、`BackboneSpec.constraints.lateral_offset_m = 0`は選択されたband位置から追加移動しないことを意味する。

`BackboneSpec::bundles`の各要素は1つのBundle placementである。同じ`BundleTemplateId`を複数要素から参照してよく、各要素から、独立したIDを持つ`Bundle`を生成する。明示指定したplacementのheight/lateralは、pole local frameの中心軸を原点とする絶対位置である。spreadは`Bundle.phase_spacing_m`としてBundleに保持する。

Pole band、category、個別Spanを、placementの識別情報の代わりに使わない。主線、endpoint fixture、support path、helixは同じBundle placementから解決されたPortを読む。

explicit placementでもpole band識別情報はfixture・roleの解決に使うが、そのheight/lateral centerを配置値へ加算しない。legacy/API入力でexplicit指定がない場合だけband既定位置を使用する。

同一category/layerにlane数ぶんの異なるlateral位置を持つbandがある場合、laneはpriorityで採用したbandをlateral順に1つずつ使用する。既定HV 3相は左・中央・右bandを各laneが使用し、3相全体を片側のpole表面へ寄せない。

異なるband位置がlane数に足りない場合だけ、priority最上位の1 bandをrow中心としてlane spacingを展開する。保存済みport bindingはlaneごとのplacement band識別情報を保持する。

`SavedBackbonePortBinding::lane_index`はSpan側のlogical conductor識別情報、`port_id`はそのendpointで選ばれたphysical trow laneのPort識別情報である。`placement_band_id`は`port_id`の実physical placementに属し、mirror時にlogical laneとphysical laneが異なる場合もlogical lane番号から再選択しない。

pole表面へ直接取り付けるportや部品は、中心軸原点を変えず、その高さのsection半径とstandoff / clearanceから表面位置を導出する。表面位置を既定offsetへ混ぜず、laneごとに後処理してbundle重心をずらしてはならない。

通常cornerでは前後linkの単位接線和から二等分方向を作り、その直交方向をrow axisにする。径間長の差でrow axisを回さず、各incident spanのlane順が反転しない範囲に保つ。鋭角cornerはcontinuityを維持したまま、各incident edgeに直交する2つのdead-end rowとjumperへ派生する。

jumperのpeer portはcontinuityから導出し、layout ruleやPortへ接続正本として保存しない。jumperはlogical spanや`SavedBackboneGraph` edgeを増やさない。この判定はbundleテンプレートを読まず、connectivity段の局所幾何だけで決める。

柱で続く相手は、引く線と同じ種類の保存済みrowだけから決める。低圧が交差点の空中分岐へ、高圧が正面の柱へと別れる柱でも、どちらの線も続きとして通す。

pole facingはこのcorner decisionの`node_forward`を消費し、角度や二等分線を再計算しない。旧angle correctionは緩角向けの補助に限定し、倍率上限は`kMaxCornerSideScale` (1.7)とする。

### Row conflict and endpoint offset

通常のroute bendはlowering対象ではない。同一nodeのrow conflictでは、物理fixture rowごとに1 support levelを割り当てる。level 0は基準位置、level 1以降は`abs(BundleTemplate::branch_endpoint_offset_m) * level`だけ順に下げる。

1 levelへ複数の物理fixture rowを載せない。通常pairは共有rowなので1つのlevelだけを使うが、鋭角pairは2つのfixture rowとjumperへ派生するため、2つの異なる空きlevelを使う。jumperはcontinuity表現であり、2つのrowを同じplacement levelへまとめる根拠にしない。

この多段配置は`BundleTemplate::enable_branch_down_offset`が有効なbundle placementだけに適用し、無効なplacementはrow数に関係なくlevel 0を維持する。`SavedBackbonePortBinding`はrowごとの`support_level`と`support_group_id`を保存し、save/loadやincremental generationで同じ配置判断を再利用する。

段の予約は既存のrow placementで行う。同じnode・bundleテンプレート・名目取付位置を使う保存済みrowは、別ルートの`placement_key`であっても占有済みとして扱う。明示配置では高さと横位置、band配置では同じテンプレートのbandを名目取付位置とする。この多段配置を使う種類は、柱をまたぐ1本の腕金に載る。横にずれていても、線の並ぶ幅どうしが重なる限り、同じ名目取付位置とする。ずれの向きだけで分けると、直線の線が2段に分かれ、T字の腕金が同じ高さで交差する。並ぶ幅が重ならない2回線は、1本の長い腕金に並ぶので別の位置とする。この照合は空き段の選択にだけ使い、Bundleの識別情報、接続、既存rowの再利用条件を変更しない。異なる取付位置の間の一般的な衝突回避は、この予約規則では保証しない。合流した共有rowは既存段を引き継ぐため、段の予約はこの合流が成立しない場合にだけ働く。

Port生成はpole bandまたはexplicit placementの論理anchorだけを使い、row数や保存済みPort高さから別のZ slotを決めない。support level/groupを確定するrow placementが唯一の段差decisionであり、Span layoutはそのdecisionから解決済みのbranch endpoint offsetを読む。

段変更後の最終wire socketを`support_world`と`endpoint_world`の両方に使い、port位置は論理anchorとして保持する。LV/HVなどのcategory名自体はlowering条件にしない。

### 途中で終わる線・途中から始まる線

ルートの密度設定にある最小本数は、端から端まで続く線の数である。最小を超えて最大までの線は、径間ごとに来たり来なかったりする。最小と最大が同じ種類（既定の高圧）は途切れない。

ある線がその径間に来るかは、`LineRunsAt`が径間の中央の位置と線の`placement_key`だけから決める。近い径間は同じ結果になりやすく、線は数径間続いてから終わる。線ごとの値に全線共通の値を0.35倍して足すので、多い区間と少ない区間がゆるくできる。共通の値を強くすると、多くの線が1本の柱で同時に終わり、急に減って見える。0.35は、1本の柱で4本以上が変わる所が1割を切るように決めた値である。引いた順序に依存しないので、一度に引いても1径間ずつ延ばしても結果は同じである。

判定は径間を新しく作るときだけ行い、来ない径間にはPortもSpanも作らない。来た径間の正本は`SavedBackboneEdgeBundle`なので、柱の移動や再構築では変わらない。途中で切れて再び始まる線は同じBundleのままである。1径間にも来なかった線はBundleを作らず、延長で初めて来たときに作る。

密度を変えたとき、残る線の区間は変えず、増える線だけをこの規則で足す。個別のBundleを指定して引いたルートには適用しない。

### 高圧以外の腕金

高圧以外の線は、腕金の上面に載せるか、柱の側面の受け金具に留める。腕金はauthoritative Bundle placementからgeneration時に導出し、新しいentityや保存フィールドは作らない。

柱からの距離は、線ごとに腕金の届く範囲へ散らす。同じ距離に重ねると、道路から見て1本に見えるためである。その距離で高さが空かなければ次の距離を試し、どこも空かないときだけ高さの範囲を広げる。

同じ高さに線が1本だけで、柱の軸から`kStrappedWithinM`以内にあれば、`ModelFitMode::kPoleShaft`のpartで柱に直付けする。腕金を使うか直付けにするかは、線の種類ごとに柱の位置から決める。それ以外と、このpartを持たないrow fixtureでは腕金を使う。

同じ柱、同じrow方向、同じ側で、同じrow fixtureを使う線は、高さの差が小さければ1本の腕金を共有する。共有する線の高さは腕金の上面へ揃え、横の間隔が足りない線は柱から離れる側へ並べる。高さの差が大きい線は、それぞれ自分の腕金を持つので、指定した縦の並びは残る。保存されるPortの位置は変えない。

腕金は柱に差し込み、線のある側へだけ出す。向き、わずかな傾き、先の余り、金具の間隔と向きは、柱の位置と線の`placement_key`から少しずつずらす。人が手で付けた物に見せるためで、全部がまっすぐ等間隔だと生成物に見える。ずらすときは腕金と金具と線の端を一体で動かし、線を金具から外さない。高圧の腕金は動かさない。

高さの順と通信線の間隔は、東電タウンプランニングの[電線施設共架技術基準](https://www.ttplan.co.jp/common/pdf/service/kyouga/keiyaku/keiyaku_gijutsu1-1.pdf)に合わせる。上から高圧、低圧、変圧器、通信の順で、通信の腕金は0.3 m間隔を基準にする。

線を付ける高さは、柱ごとに段全体の高さと段の開きを変える。通信線はさらに1本ごとに、柱ごとに最大0.3 m上下させる。会社ごとに空いた所へ付けるためで、段の順は柱と柱の間で入れ替わる。段の範囲の外へは出さない。0.3 mは腕金1段分で、見た目で決めた。値は柱の位置から決まるので、編集や読み込みの順序に依存しない。高圧は動かさない。

腕金の本数、高さ、長さはCoreが決め、形は`ModelFitMode::kPoleArm`のpartとして外から渡す。row fixtureにこのpartがなければ、線は指定した位置のまま動かない。

endpoint fixtureはlogical cableごとに必要な数だけ生成し、visual member数では増やさない。環状バンドは柱を一周するので、同じ柱・同じ高さのものは向きが違っても1個にする。

## 引けない線の扱い

同じ種類・同じ取付位置の線がすでに通っている径間と、分岐元が持たない種類の径間には、その線だけを引かない。引ける線が1本も残らないときだけ、状態変更前に`requirement constraint`として拒否する。

両端が別々の既存の線に届く線は、同じ取付位置の線を優先して1本だけを引き継ぎ、もう一方の端は隣に並んで終わる。同じ2点間をすでに通る線は引き継がない。すでに続きを持つ端は、その続きを保つ。

## Identity mapping

`preserve_conductor_identity=false`かつ`order_decision_policy=kPermutableHomogeneous`のmulti-lane rowは、両端の`last lane - first lane`のXY方向を比較し、dotが負の場合だけ片端のlane対応を全体反転する。

これは1 bitのmirror決定であり、任意permutationを探索しない。first/lastのXY方向が得られない縦積みと、両row方向が直交する配置には交差する順がないので、反転しない。

promotionで既存Portのrow frameが変わる場合は、全Port frameの確定後に`emit_ports`が`is_new=false`のcontext edgeだけを対象とし、既存edgeの反対側rowに対するmirrorを最終位置から1回だけ決める。

Port entityは維持し、対象edge bundleのPortBindingとSpan endpointを識別情報または全体reverseのどちらかで一括更新する。context linkはこの判断入力にだけ使い、`tspan`化または`save_graph()`の保存対象にしない。

`emit_spans`は`is_new=true`のedgeだけを対象とし、新規Span endpointを最終Port位置から同じ1 bit規則で決める。同じedgeを両経路で処理してはいけない。

異なるedge bundleを`SavedBackboneRowContinuity`で接続する場合も、permutable laneの対応は両rowの最終Port列`last lane - first lane`のXY方向から1 bitだけ決める。方向のdotが負ならB側laneを全体反転し、非負なら維持する。

peer edgeの選択は既存のcontinuity候補規則が所有し、この幾何判定はpeer edgeを選ばない。鋭角判定やJumper materializationはlane対応を再決定せず、保存済みcontinuityの異なるA/B lane indexを消費する。

Span endpoint対応とcross-edge continuity対応は異なる正本関係である。前者は最終`trow`、後者はSpan endpoint反映後の`SavedBackbonePortBinding`を各1回だけ読む。生成中の物理slotである`trow` laneを保存済みbinding laneの代用にせず、両経路は上記の1 bitベクトル判定だけを共有する。

`PathDirectionMode`はユーザーが引いた向きの意味を持ち、signed lateral offsetやsource/branchの進行方向へ適用する。permutable laneのnon-crossingとcanonical topology識別情報は`PathDirectionMode`へ依存させない。

同じ物理pathをReverseで生成した場合、signed lateral offsetの物理側は反転する。

midair branchのLeadは`SourceEdgeProjectionRef.from_node_id`が示すsource edge方向へsource curve tangentを向けてからbranch境界へ接続する。branch endpointへの位置ベクトルでsource tangentの符号を選ばない。

attachment pointはsource curve projectionのまま維持し、branch側は確定後のEdgeBody境界tangentを使う。

接続相手は`SavedBackboneRowContinuity`だけが保持し、row表現は共通のendpoint row導出が現在幾何から決める。生成中routeの隣接も同じcontinuityへ記録する。route/orderは永続化しない導出補助であり、接続相手やpair/open表現の判定入力にしない。

regenerateのroute復元は、最初に`edge_bundle_id`単位のrow continuity componentを確定し、そのcomponent内だけをphysical edge routeへ投影する。同じphysical edgeが複数の独立bundle componentへ属する場合、physical edgeは各componentの派生routeへそれぞれ現れてよい。

scope/component確定前に`edge_id`だけのglobal adjacencyへcollapseせず、bundleテンプレートIDや同じテンプレートを使う別Bundle placementをcomponent識別情報の代用にしない。

ownerlessなmidair branchのsource識別情報はsaved edge、edge bundle、lane、port bindingから特定する。world接続点はそのsource識別情報からcurrent curve projectionとして導出する派生値である。

別bundleのportやviewer hit worldから接続点を推測せず、source識別情報を解決できない線はその径間に引かない。`allow_midair_branch=false`のテンプレートはmidair branchの生成対象にしない。

pipeline前半(pairs/intent/groups/topo/emit/save_graph)はsource cableのcurve座標を要求しない。source-edge由来のownerless portをmaterializeする場合も、その`world_position`はpreview/cacheであり正本ではない。

layout/derive段でsource識別情報をcurrent curve projectionへ解決し、branch endpointを現在のsource curveへ追従させる。

既存source edgeからのbranchは、事前curve座標をpipeline前半の入力にしない。source edge自体とそこから伸びるbranchを同じ`BackboneSpec`で同時に表す入力形式は現APIにはまだ無いので、二度pipeline実行で補わない。

viewerは後追いでsnap targetを明示し、source-edge snapではhit worldではなくsource edge/t/bundle/laneを渡す。

## Build-Rebuild

更新分類は次の4種類だけとし、操作名ごとのdirty enumは追加しない。

| `UpdateKind` | 変更範囲 | 再導出 |
|---|---|---|
| `kRegenerate` | topology / 識別情報 / connectivity | generation。安全にできなければ`unsupported` |
| `kReposition` | support/endpoint位置 | layout -> geom -> draw |
| `kReshape` | curve/bounds/shape | geom -> draw |
| `kRedraw` | visual/render | drawのみ |

post-edit APIは派生出力を更新して成功するか、状態変更前に拒否する。staleなlayout/geom/drawを残したまま成功してはいけない。`kRegenerate`はtopology / 識別情報 / connectivity級差分を分類し、通常更新経路で拒否する境界である。

`execute_update_plan`は`kRegenerate`を恒久的に拒否する。regenerateは各post-edit APIが編集差分を添えて統一入口を直接呼ぶ。`UpdatePlan`は差分入力を運ばないため、plan経由のregenerate実行は設計として採用しない。

post-edit regenerateと通常生成のcommitは全段階が成功したときだけ本状態へ反映する。どの段階で失敗しても、本状態は変更前と同一でなければならない。現在は、状態をコピーしたtrialでこの失敗時の保証を実現する。MutationPlan / journal / copy-on-write等の代替トランザクション方式へ置き換えた場合だけ、trialを削除できる。

preflightを増やしたことを理由に本状態直接変更へ戻すことは禁止する。

`GenerateFromBackboneSpec`は状態をコピーしたisolated trialで`prepare`、`check`、`build`を実行し、成功時だけstorageをmove commitする。`GenerationTiming.state_copy_ms`はcopyコストを記録し、電柱を66本程度含む状態では、コピーにかかる時間を生成全体の20%以内に収める。

統一regenerateは編集差分から影響scopeを解決し、保存済み入力からscopeのpipeline graphを組み直し、既存pipelineを部分再実行してbindingをreconcileする。既存bindingは再利用し、増えたものは生成し、消えたものは退役する。

差分別のmigration操作は作らず、対応範囲はシナリオ単位で拡張する。操作固有のsupported/unsupportedと識別情報保持は[`backbone_operation_semantics.md`](backbone_operation_semantics.md)を正本とする。

`DeriveGeneratedSpanOutputs()`は保存済みrules / layout source / `SavedBackboneGraph` bindingからlayout、geom、drawを再導出する入口である。topology、continuity、port識別情報を再判断してはいけない。単一径間の再導出にも既存の径間更新経路を使う。手動Attachmentの追加を反映したときは、同じ更新で区間の表示・非表示と自動配置を再評価する。

row/fixture/patch/jumperは保存表現を読まず、continuityと現在幾何から再導出する。

## Validation boundary

外部入力の数値検証はpipeline preflight先頭の`validate_backbone_spec_external_input`が所有する。対象は`BackboneSpec.path.polyline`、`NodeSpec.tangent_hint`、`interval_m`、`constraints.avoid_points`、`constraints.avoid_radius_m`、`constraints.lateral_offset_m`、`pole_placement.max_tilt_deg`、および各`BackboneBundleSpec`の`height_m` / `lateral_m` / `spacing_m`である。

NaN / inf、負のinterval、負のavoid radius、負のmax tilt、負のspacingは状態変更前に`invalid input`として拒否する。

pipelineのpreflightは、入力・識別情報・binding・構造上その時点で判定できる失敗だけを早期検出する。source edgeのcurrent curve projectionや`EvaluatePosition(source_t)`のように後半の派生幾何が必要な失敗はpreflightへ移さない。

post-edit regenerateでは、全段階が成功した後にだけ本状態へ反映するtrial/proposal境界で原子性を保つ。preflightですべての失敗を検出できることには依存しない。trialを削除できるのはMutationPlan、copy-on-write状態、rollback journal、immutable proposal等のトランザクション方式に置換できた場合だけである。

通常生成もisolated trialを通す。

`ValidateFast()`、`Validate()`、inspectionは状態を観測して問題を報告する。不足情報の補完、topologyの推測、状態の変更は行わない。

## Dependency boundary

private generationの担当箇所は`domains/wire/src/generation/backbone`であり、sourceの層分類と禁止された依存関係は[`tools/arch_manifest.json`](../../tools/arch_manifest.json)および既存arch lintが検査する。

CMake target graphや別のlayer taxonomyをこの文書のauthorityにしない。

公開操作の入口を実装する`domains/wire/src/generation/generate_from_backbone.cpp`も同じgeneration責務に属し、private pipelineへ直接依存できる。それ以外の生成入力用utilityからpipelineを呼ばない。

引用符付きのliteral includeは相対表記でも参照先を解決し、同じ禁止dependencyを検査する。macroで組み立てたinclude、未解決の参照、別名で再実装した判断の意味までは、この静的検査で保証しない。
