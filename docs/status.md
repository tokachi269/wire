# 現在の保留と検証状況

merge前のゲートは[merge_readiness.md](merge_readiness.md)にある。この文書は作業が進むたびに更新する状況ボードであり、設計上の意味の正本ではない。各行の正本は参照先の設計文書とする。

## PR #9の外部解析待ち

持ち込みレビューレポートでは、[PR #9](https://github.com/tokachi269/wire/pull/9)の`d1a99e2e`に対するSonarCloud Quality Gateは、Security / ReliabilityがともにCで失敗したと報告されている。この環境では外部チェックの最新結果を再取得しておらず、修正後の再解析も未実施である。merge前に次を確認する。

- `javascript:S3403`: Node.jsでの`FileReader`存在確認を`typeof`形式へ変更した。この環境でも、生成する12個のGLBが変更前後でSHA-256一致となった。再解析で指摘が解消するかを確認する。
- `pythonsecurity:S8707`の4件: レポートでは、`tools/backbone_semantics.py`の入力・出力と、`tools/architecture_observation.py`のmanifest・出力へのCLI引数が対象となっている。信頼されたローカルCLIとして使う前提では誤検出候補だが、別の自動化から未検証の引数を渡す場合の権限境界は未確認である。CMakeはソースツリー外への出力を使うため、一律のリポジトリ内制限は追加していない。呼出し側の権限モデルを確認した上で、SonarCloud上の判定を確定する。

## 支持腕と通信線の取付

腕の代表高さに線と金具を揃える変更は撤回した。横位置を同じにした3段の低圧（8.60 / 8.85 / 9.10 m）と通信（5.80 / 6.05 / 6.30 m）を生成し、線と取付口が指定した高さを保つことを検査する。標準の低圧は長いクランプ、通信・光は短いクランプを使う。光の新規路線の高さ範囲は5.40〜6.20 mに戻し、既存の路線の指定値は書き換えない。

横並びが発生した版（`57fed757`）で保存した低圧・通信の縦3段の検証データを修正版のWebで読み込み、同じ指定で新規生成した線のサンプル座標と金具の位置・回転が一致することを確認した。自動路線の検証データでも、保存済みの光の高さ下限5.30 mを保持し、再保存・再読込で線と金具が変わらないことを確認した。

[表示断面](wire/cable_visual.md)の変化は自動路線の独立した束に限る。手動線と同じ配置を与えた場合に中心経路が一致すること、手動線の表示本数が固定であることを[Core C905](../domains/wire/tests/spec_ledger.md)で確認する。金具を差し替えたときは、割当と定義のどちらを変更しても既存の配置規則から端点を再解決する（C906）。鋭角の支持腕の識別と同一の環状バンドの重複排除はC863で確認する。

**保留**　指定した縦並びを保つと、段の間に置かれた共有腕とクランプに隙間が残る場合がある。腕の数や金具の重なりを評価するときは、線と金具の指定位置を保っていることも確認する。横並びにした版の外接範囲の測定値は現在の結果に使わない。

## 残blocker

### 柱上機材の制作移行

M01の固定部品はBlenderのCollectionとROOTへ移し、TypeScriptの相対配置と旧生成器を廃止した。現在の制作元は [pole_wiring.blend](../assets/wiring/pole_wiring.blend)。タンクと支持腕を動かした別コピーを保存・再読込し、GLB再出力後のadapter、InstancedMesh行列、Core外部socketと接続曲線端点への反映を確認した。旧4part保存から1partへの読込で旧キャッシュが残る問題も、既存のモデル更新処理で修正した。[制作と書き出しの規約](wire/pole_fittings.md)

固定配線のLINES読込はM01と玉碍子で確認した。材質の最終確認と、共有Meshを持つ2パターンの編集・実行時選択は保留している。

固定部品と可変rowの一般的な衝突回避は今回のroot回転修正では保証しない。タンク、支持腕、固定配線の造形は、往復編集が通った後にBlenderで調整する。part補正値や機材専用のCore分岐で補わない。

モデル更新の再導出は装飾専用assemblyで検証した。同じassemblyをrow/endpointと装飾候補へ兼用した場合の非空scope更新は、今回の検証対象に含めていない。

#### M01の取り出し位置の比較

標準GLBとWASMで変圧器M01の引下線を比較した。上段は変更前（`eff4da34`）、下段は実装後のCore出力で、同じ柱・本線・機器を同じ視点から描いている。橙と青は引下線を見分けるための着色、丸印は取り出し位置の注記である。[直線・曲がり角・終端の実装前後](wire/m01-tap-comparison.webp)

変更前は直線と曲がり角の中央柱で高圧の2本ともlane 0を選んだ。低圧本線1本でも、その前後を別々に数えて2本の引下線が出た。現在は保存済みの前後のレーン対応で本線を数え、実際に描く本線から取り出す。高圧は支持碍子を経由する。低圧本線を独立したBundleで3本張った場合は、全てlane 0でも3本として扱う。

試作で機器の出口方向に束ねただけでは、終端で低圧3本とも柱を横切った。実装ではsocketから出た線が柱を横切る区間を、柱軸の外側へ回す。この比較時点の取り出しは描画区間の端から最大0.30 m、出口はsocket方向に最大0.12 mを今回の描画値とした。短い経路ではそれぞれ短縮する。個々の機材の保存項目は増えていない。[配置・接続の規約](wire/models.md#電線と機材の接続ディテール)

比較には20 mの直線、中央柱から次の柱を進行方向に5 m・横に18 mずらした曲がり角、片側だけの終端を使った。低圧本線の高さは8.40・8.75・9.10 m。各例で高圧2本・低圧3本の中心線と実GLBの柱メッシュを照合し、交差は0本だった。比較図は画面外での作図で、製品viewerの操作画面、他の機材との干渉、空中分岐金具や結束具の実モデルは未確認。

M01の取り出し位置を検証した時点では、ネイティブの3件が旧装柱寸法を期待しており、標準ビルドもarchitecture lintで停止していた。装柱資料に合わせて期待値を更新し、Blender制作スクリプトのレイヤー登録と資料表記を修正した。修正時にCoreとWebのテスト、architecture lint、型検査、製品ビルドの通過を確認した。

Coreの公開APIから玉碍子の着脱、ジャンパーの曲げ設定、光クロージャと空中分岐の共存、機器端子からの高圧・低圧の取り出しを検証する。各ケースの観測対象は[仕様台帳のC897〜C900](../domains/wire/tests/spec_ledger.md)、見逃しの原因と故障を注入した結果は[12月の検証記録](../domains/wire/tests/audits/2026-12.md)に記載した。

#### M01の接続金具

直線・曲がり角・終端の3例をWeb viewerの通常の材質と線幅で描画した。各対象柱に、高圧の分岐コネクタが二個、低圧の共通出口に結束具が一個付く。高圧のカバーは資料2ページの⑤を外形の参考にし、本線に沿う長さを約16 cm、低圧の結束幅を約2.5 cmとした。どちらもゲーム用に選んだ寸法。[装柱全体と支持碍子までの経路](wire/m01-line-fittings.webp)・[高圧と低圧の拡大](wire/m01-lead-fittings.webp)

低圧本線が一本の例では結束具が付かない。曲がり角では、たるみの有無を切り替えると高圧金具の姿勢も変わった。本線の配置を編集した直後と再読込後で金具の位置・向きは一致した。旧保存データからも3例の配置を再現できた。結束までの低圧線は三本が同じ中心線を通る。束の中で一本ずつ並ぶ断面、玉碍子の実モデル、柱間の空中分岐金具は今回の表示範囲に含まない。

#### 柱間の空中分岐

低圧と光ケーブルで柱間に枝を作り、通常のWeb viewerで柱間全体と接続部を確認した。本線側の支持線を金具でつかみ、枝側の支持線は環から出る。ケーブルは金具の手前で本線から取り出し、支持線の横へ曲げている。光ケーブルでは本線の向きと分岐する側を反転させ、二本の表示線をそれぞれ対応する線につないだ。独立して引いた二路線が交差する例では金具は付かなかった。[低圧・光ケーブル・交差の比較](wire/midspan-branch.webp)

三場面とも保存・再読込後の金具の位置と向きが一致した。低圧では、たるみを変えても支持線が環につながること、支持線を無効にすると金具が外れることも確認した。金具は資料の吊架図を参考にしたゲーム用の形状で、取り出し位置は金具の中心から本線に沿って最大24 cm。寸法はゲーム内で線の分かれ方を読み取れるように選んだ。[線と金具の扱い](wire/models.md#電線と機材の接続ディテール)

#### Blenderで直した接続の反映

制作元は [pole_wiring.blend](../assets/wiring/pole_wiring.blend)。変圧器の固定配線は「配線編集例」で表示中の「配線案」から出力する。この状態では `wire_innner` が残り、非表示の試案1個と除外コレクションの4個が製品と確認用のGLBから外れる。試案はblendに残っている。本線へ続く外部リードの出口、支持点、ふくらみは同じblendで調整できる。[編集箇所と書き出し](wire/pole_fittings.md#編集と出力)

空中分岐の低圧・光ケーブルは、本線と枝をそれぞれ配置編集した直後と再読込後で、金具・支持線・接続線が一致した。別コピーで空中分岐のベジェと環のsocketを動かして再出力すると、低圧の取り出し位置が9 cm、曲げ終わりが8 cm、支持線の端が1.7 cm動いた。M01の高圧出口の曲がりを21 cm動かした例では、両端を保ってその線の中央が約10.5 cm動いた。確認用に動かした形は標準モデルには含めていない。[変圧器の整理前後と空中分岐の編集例](wire/blender-connection-edits.webp)

#### 架空地線と光クロージャ

![柱頂、高圧引留部、玉碍子、光クロージャのWeb viewer表示](wire/inline-attachments.webp)

高圧終端は被覆本線を引留位置で止める。対になる線がある引留柱だけ、両側の本線の接線に合わせてジャンパ線を通す。M01の分岐コネクタは引留より径間側に置く。

高圧を張ると柱頂に架空地線が通る。玉碍子の両口で地線を切り、光クロージャでは支持線を連続させたまま、光ケーブルをモデルの両口につなぐ。配置条件とBlenderの編集先は[線上モデルの規約](wire/models.md#span内モデル玉碍子端子函)に記載した。

12月12日の再確認では、配置距離がないv7の3柱を標準モデルとともに開き、6個の高圧コネクタと引下線の位置が新規生成と一致した。2本表示の高圧、分岐の取出しと支持金具のずれ、支持線径の更新、保存値と機器端子の検証は[Coreの検査記録](../domains/wire/tests/audits/2026-12.md)にまとめた。

玉碍子の左右の巻付線を編集用の辺に戻した。M01と線上金具は、固定線の辺と半径を同じ処理で書き出し、viewerでも同じ電線断面で描く。制作元から製品GLBを7個再出力して形状・socket・表示シーンを照合した。光クロージャの別コピーに辺を足した例でも、親部品の位置を含めた3頂点がviewerの断面中心と一致した。[玉碍子の変更前後と径間での表示](wire/strain-bead-fixed-wiring.webp)

鋭角柱を同じカメラで描画し、三相それぞれのジャンパーを高い側の引留位置から測った。既定値では頂点までの高低差が約29 cmから約7 cmになった。各端の最初の1 cmと、その10 cm先の1 cmの方向差を比較すると、三相のうち最大だった箇所は67度から17度になった。両端は本線と細い支持ワイヤーの合流点に一致した。ケーブル設定の「Connection slack (m)」と「Bend stiffness」を変えて曲線が更新されることも確認した。

玉碍子を外すと地線の切れ目がなくなり、高圧本線・引留線・ジャンパーの座標は変わらない。光クロージャ付近に分岐を引くと、その場で本線のクロージャが外れる。同じ本線の離れた位置にも分岐を追加した場合と、分岐追加前の履歴を復元した場合を照合した。

自動金具と手動の取付区間が端だけ重なるケースを再現した。手動の非表示・置換を保ち、自動金具とその切断だけを見送る。区間を短くすると金具は再び付く。通過・追加経路や同じ径間の架空地線は影響を受けない。手動同士は、たるんだ線に沿った弧長で端が接する場合を許し、重なりは検証エラーとする。確認した範囲は[CoreのC611・C682・C897・C904](../domains/wire/tests/spec_ledger.md)。Webに手動配置の操作は追加していない。

以前のM01直線と光の空中分岐の保存データも読み込み、自動配置を確認した。制作blendを保存せずに各機材の接続マーカーを25 mm動かすと、再出力したGLBでも同じだけ移動した。

| 資料・会話で挙がった残件 | 現在の範囲 |
| --- | --- |
| 光クロージャ筐体と支持線の離隔 | ミラーを評価して左右の口は接続済み。保存済みの制作形状では標準3柱の支持線中心が筐体側面と2か所で交差する。両口を固定して筐体・グランドを調整した別案は交差なし。編集中の原本には未反映 |
| 端子函・クロージャからの引込線 | 今回は光ケーブルの入出線まで。函の枝口から需要家へ引き出す経路は未対応 |
| 余長ループ、短いリード途中のスリーブ・結束・部分被覆 | M01の共通出口の結束と吊架線の巻付けは表示済み。任意の短い区間への配置やクロージャ脇の余長は未対応 |
| 高圧の引通し・引留カバー、低圧の引留金物 | 高圧の線形と細い支持ワイヤーは対応。カバー込みの碍子と低圧専用の引留形状は未制作 |
| 同一径間に複数の異種金具を自動配置 | [手動の非表示・置換と自動配置の競合](wire/models.md#span内モデル玉碍子端子函)はCoreで解決済み。複数の自動候補を同じ線に並べる機能は対象外 |
| 端末キャップ、バインド・テープ | 個別モデルの制作は保留。ゲーム内で外形が変わる場合に対象を見直す |

### その他のblocker

| ID | 操作 | 現状 | 解除条件 |
|---|---|---|---|
| R2 | `ResolveBranchPick`のpure化 | `ResolveBranchPick`は現在、viewerのdraw bridgeから次の生成処理へ渡すpending support nodeも作成する。副作用のない照会APIへ分離するには、bridgeの受け渡し契約を変更する必要がある | `ResolveBranchPick`は解決結果だけを返し、pending support nodeの作成・消費は別の確定操作へ移す。web bridgeとclear/cancel lifecycleを同時に更新し、既存のpending lifecycleテストを通す |
| R3 | road authored profile / reference mesh UV sourceがない | `Mesh`はnormal、uv0、material groupを持つが、現在のUVにはprocedural defaultを使っている。Blender等で制作したgutter/highway reference meshからcross section、V、material groupを取り込む経路はまだない | reference mesh/profile asset importerを追加し、procedural default UVを制作データ由来のメタデータへ置き換えられることを実メッシュで確認する |

## 描画エンジンとの境界

[リポジトリの設計](architecture.md)の「描画エンジンとの境界」に合っていない箇所。Unreal用のadapterはまだない。

| 箇所 | 今の状態 | 直し方 |
|---|---|---|
| 道路の材質 | 路面4種、区画線5種を`common_types.hpp`の`IsKnownSurfaceStyle`と`IsKnownMarkingStyle`が固定する。`emit.cpp`は番号から平らな面かを読む | 種類を登録データにし、性質はstripと境界の役割から決める |
| 区画線の寸法 | 幅を`section.cpp`の`marking_width_m`、横断歩道と停止線を`markings.cpp`が定数で持つ | 線の種類と一緒に登録データで渡す |
| 切土、盛土、擁壁、塀の寸法 | terrainとroadsideの定数 | 街の型を作る段階で登録データへ移す |
| 線の種類ごとの分岐 | wireの`support_policy.hpp`、`ports.cpp`、`registry.cpp`、`curve_parts.cpp`にある | 種類の定義に値を持たせる。電柱の作業で触る単位ごとに移す |
| 質感 | 路面だけが画像。コンクリート、草、区画線の汚れ、空は`web/src/render`のshaderの式 | 画像に置き換える。空と霧は描画先ごとに作る |
| 電線と一部の部品の形 | 管と円柱をviewerが作る | 中心線、太さ、断面はCoreにある。描画先ごとに作るか、共通の生成処理へ移すかをUnrealへ着手するときに決める |
| 地面のmesh | UVがない | 位置から決められるので、adapterで足す |
| `web/wasm/bindings.cpp` | 値の変換のほかに、道路、地面、道端をつなぐ処理を持つ | つなぐ処理をC++の部品に分け、WebとUnrealの両方から使う |

## unsupported保留の一覧

不正入力を恒久的に拒否するpipelineの`unsupported`は、この表に含めない。ここでは、未実装のため保留している操作だけを扱う。viewerでは事前に判別せず、Apply後のerror logでunsupportedを確認する。

| 分類 | 操作 | viewer到達 | 残る条件 | 解除条件 |
|---|---|---|---|---|
| D3. 生成処理が入力を未使用 | `UpdateContextProfile` | viewer未接続 | backbone spanあり | regenerateへの対応ではない。生成処理が`ResolveStyleContext`を実際の出力生成で使うようになった時点で解除する。現在の拒否は、変更が出力へ反映されないまま成功することを防ぐためである |
| R1. Road section not expressible | 断面外端の`BoundaryProfile` | viewer到達可(preset作成時) | `boundaries.size() + 1 == strips.size()` | 境界をgapごと(`strips.size() + 1`個)へ変え、外端も実境界にする。合成ID 1 / 999が消え、`merge_boundary_policies`のindexとjunctionの外端判定が連動する。歩道のない側のL字溝と、`road/architecture.md`の「歩道がない場合」の張り出しがこれで解ける |
| R2. Road connection mapping | 断面styleが異なる道路同士の接続 | viewer到達可 | `AddSegmentConnectedTo`等 | `connection_geometry_from_gates`が`surface_styles`完全一致を要求している。片側だけ溝がある、左右で溝が違う、溝つきと縁石をつなぐ、が通らない。gate間のsurface対応をID/roleで解決してから解除する |

## 正本を別に持つ制限

| 操作 | 制限 | 正本 |
|---|---|---|
| `UpdateCableTemplate` | non-backbone spanを含むdecision差分は状態変更前にunsupported。backbone-only scopeは統一regenerateが所有する | [wire/backbone_operation_semantics.md](wire/backbone_operation_semantics.md) のpost-edit regenerate契約 |
| `UpdateAttachmentTemplate` | 使用中attachmentの構造差分(socket増減/id変更、mode変更、internal path本数/socket参照/kind変更)は、モデル再読込conflictとして解決するまで状態変更前にunsupported | [wire/models.md](wire/models.md) の`UpdateAttachmentTemplate`構造差分 |
| Road archive | 現段階では保存互換を保証しない。バージョンフィールドとmigration分岐を持たず、現行スキーマだけを読み書きする | [road/architecture.md](road/architecture.md) のPersistence target |

既に保留から外したもの: `UpdateBundleTemplate`のfixed count増減、`kTopology` policy差分、range化(`count_rule` fixed/range、`min_count` / `max_count` / `default_count`: 保存済み`conductor_count`が新policy内なら出力不変、外なら状態変更前拒否)、multi-bundle、3点以上route、存続attachment保持、退役attachment拒否、存続manual port保持、退役manual port拒否、`population_rules` / `support_wire_pole_band_id` / `cable_template_id` detail差分、`related_pole_type_id`の定義更新のみ、metadata/name、`UpdateCableTemplate`のbackbone continuity policy decision差分、geometry/render差分、source-edge branch projection追従、`UpdatePoleTypeDefinition`のactive backbone pole構造差分、`ApplyBundleRelatedPoleTypeToExistingPoles`、backbone spanのendpoint socket / branch-down override、`UpdateLayoutSettings`。

E. Docs stale only: `docs/viewer/operations.md`に残っていたbackbone span / active backbone / decision差分の旧unsupported表記は実装とspec ledgerに合わないため削除した。以後はviewerが事前にunsupported判定せず、coreのerrorを表示する。

## 決定済みの制限

- `AddConnectionByPole`、`AddDropFromPole`、`AddDropFromSpan`、`SplitSpan`は公開API、
  実装、専用result/options型を削除済みである。

これらは未解決blockerではない。旧topology操作が必要なら、`SavedBackboneGraph`を更新する新しい操作として別途設計する。

## 検証で確認した事項

| ID | 対象 | 観測した不足 | 次に確認すること |
|---|---|---|---|
| V1・対応済み | Wireの元の状態から初回loadへの派生等価性 | 旧C751は再loadの比較だけで、Span 54の`layout.end.endpoint_node_id`が0から55へ変わる差を見逃していた | 保存処理が採番済みnode IDを一時graphへ反映するよう修正した。C751は元の状態→初回loadの意味値も比較する。モデルのinstance cache全体は比較対象外。根拠は[2026-11監査記録](../domains/wire/tests/audits/2026-11.md)を参照 |
| V2・未対応 | `MovePole`の失敗時の状態不変 | 端の電柱を隣の電柱の位置へ移すとゼロ長として拒否するが、保存状態は変更される。マトリクスの成功経路とC813では検出できない | 失敗前後の正本・派生出力を既存の移動契約で直接比較し、更新全体の原子性を修正する |
| V3・未対応 | ワークスペース読込全体の原子性 | 正常なWireと不正なRoadを含む文書は読込失敗になるが、Wireだけが置き換わり、表示用ストアは旧状態に残る | Core単体の読込契約と区別し、複数ドメインをまたぐ入口全体で失敗時の状態不変を保証する |
| V4・未対応 | 連続生成後の保存・再導出の等価性 | 実WASMのクリック経路で3区間を連続生成すると、保存・再読込で一部のCableRun IDが変わる。座標とモデル配置の差は観測していない | 一括生成に限らず連続操作後の派生値を比較し、run IDを変える再導出範囲と原因を調べる |
| V5・逐次追加に対応済み | 別ルートが共有する取付位置の支持段 | 添付データでは電柱13の高圧支持列が段0へ重なり、別ルートの線の中心間距離が約1.34mmだった。旧共通不変条件も通過した | 同じ名目取付位置の保存済み段をルートのkeyをまたいで予約し、C809と共通不変条件を強化した。同じ構成の再生成では段0・1・2となり、補助曲線を除く高圧線の最短距離は約537mm。既存archiveの自動修復、同一操作で同時追加する同位置の複数Bundle、異なる取付位置間の一般的な衝突回避は対象外。根拠は[2026-11監査記録](../domains/wire/tests/audits/2026-11.md)を参照 |

既にblockerから外したもの: `MovePole`で通常/鋭角閾値を跨ぐ場合の表現再導出。`C813_backbone_move_pole_rederives_pair_representation`が、endpoint Port IDとrow keyを維持したままfixture 1↔2、NodePatch↔jumperを切り替え、通常角へ戻せることを検証する。

### Future architecture evaluation

具体的なmodifiabilityシナリオが必要になった時点でSAAM等のscenario-based evaluationを検討する。今回はframework、スキーマ、placeholder systemを先回りして実装しない。
