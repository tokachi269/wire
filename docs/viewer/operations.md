# Viewer 操作インベントリ

この文書はdesktop viewerの操作を監査し、web viewerへ移す範囲を固定する。desktop viewerの実装をそのまま複製せず、`panels -> store/actions -> bridge -> core`の依存方向で再実装する。

## 判定規則

- そのまま: 現行の責務と呼び出し単位を維持できる。
- 直して移植: 操作の目的は維持するが、暗黙連結、エラー非表示、更新粒度を修正する。
- 捨てる: desktop固有、debug、実験機能、または正本を迂回する操作。
- P1はW4の対象、P2は対象外とする。W2/W3で先に実装する表示・Draw Pathも表ではP1とする。
- `preview`と`commit`は同じcore APIを呼び、`preview`はログへ残さない。

更新クラスごとのdrag時の反映方法を示す。

| 更新クラス | drag policy |
|---|---|
| UI / camera | client内で操作中に反映 |
| `kRedraw` | 操作中に反映、約30 Hz |
| `kReshape` | 操作中に反映、約30 Hz。`UpdateCableTemplate`は`preferred_visible_span_ids`を渡す |
| `kReposition` | 操作中に反映、約15 Hz。release時に最終値を再送 |
| `kRegenerate` / unsupported | drag不可。release時だけcommit |

## 主要 UI

| UI項目 | 呼ぶAPI / action | control | 更新クラス | drag policy | 判定 | 理由 | 優先度 |
|---|---|---|---|---|---|---|---|
| Left/Right Panel / Workspace Width | web layout store | toggle / slider | UI | 操作中に反映 | 直して移植 | desktopのunified/window modeは持たず、左右panelの表示と幅だけを管理する | P1 |
| Camera FOV | renderer camera action | slider | camera | 操作中に反映 | そのまま | renderer所有でcore非依存 | P1 |
| Ground Grid | renderer store | toggle | UI | 操作中に反映 | そのまま | world幾何を変えず、地面に沿う格子の表示だけ切り替える | P1 |
| 天気 | `Daylight.setWeather` | 2択のbutton | UI | 即時 | 追加 | 晴れと曇り。光だけを替え、作った物は変えない。作業データに残す。値は[street_conditions.md](../street_conditions.md#天気と光) | P1 |
| パニーニ投影 | `Daylight.setPanini` | 押すたびに入り切りするbutton | UI | 即時 | 追加 | 出来上がった絵を曲げ、広い画角で端の物が横に伸びるのを抑える。縦の線はまっすぐ、奥へ向かう線は真ん中へ集まる線だけまっすぐ残る。左右の端は動かさず、真ん中を少し拡大する。クリックする位置も同じ式で直す。作業データに残し、初めは切る | P2 |
| Reset Workspace | workspaceキャッシュaction | button | Core + UI | commit | 直して移植 | factory CoreStateと既定UIへ戻し、同じ内容でキャッシュを置換する | P1 |
| Start-Stop Walk | `setWalking` | button | camera | 即時 | 追加 | 上の欄のbuttonで入り切りする。[歩く](#歩く)。作業データには残さない | P1 |
| Walk Speed / Mouse Sensitivity | なし | slider | desktop入力 | - | 捨てる | 速さは歩き方ごとに決める。Shiftで速くなる | P2 |
| Clear Selection | selection action | button | UI | 即時 | そのまま | storeの選択だけを消す | P1 |
| Outliner: Poles / Ports / Spans / Midair SupportNodes | readモデル + selection action | selectable list | UI | 即時 | そのまま | topologyを解釈せず公開viewの項目を表示する | P1 |
| Related entity links | selection action | small button | UI | 即時 | そのまま | 公開inspectionの参照先へ選択を移すだけ | P1 |

## 置き場所

右の欄は、何を触るかで分ける。どの道具を使うかと、どの欄を開くかは別で、道具を替えても欄は替わらない。

| 欄 | 置く物 |
|---|---|
| Wire | 線の引き方、束の置き方、選んだ路線の揺らぎ、たるみ、柱の傾き、細かい設定、テンプレート |
| Road | 断面、支える物、交差点の角、車線の追加、手で置く標示 |
| Houses | 家を建てるか、街の型、建てた区画の数 |
| View | 画角、格子、柱のつながりの重ね表示、柱を立体で描くか、クリックで選ぶ物の種類 |

- 作る物を変えず、見え方か選び方だけを変える設定は、Wireの物でもViewへ置く。
- めったに触らない設定(曲線の細かさ、配置の角度、碍子の寸法、標示の寸法、テンプレート)は畳んでおく。
- 天気とパニーニ投影は、欄を閉じたまま見比べられるよう上の欄に置く。
- サンプルは街を見る場なので、左右の欄、格子、重ね表示を閉じ、晴れで開く。

時間のかかる仕事の進み具合は、画面の下の中央に、済んだ数と全体の数で出す。欄を閉じていても見え、その間も視点の移動と編集は止めない。柱を多くの道へ並べるときは、1本の道ごとに画面を描き直す。

## カメラ

視点は、指した物をつかんで動かす。どの道具を使っている間も同じ操作で動き、引きかけの線は消えない。

| 入力 | 動き |
|---|---|
| ホイール、触板の2本指 | 指している所へ近づく、離れる。指した所は画面の同じ位置に残る |
| 右ボタンのドラッグ、Shift + 中ボタンのドラッグ | つかんだ地面がポインターに付いてくる。高さは変わらない |
| 中ボタンのドラッグ | 指している所を中心に回る |
| W A S D、矢印 | 地面に沿って移動する。離れているほど、画角が広いほど速く、画面の上での速さは画角を変えても同じに見える。Shiftで3倍 |
| Q、E | 画面の中心の周りを左、右へ回る |
| Alt + 左クリック | そこを画面の中心にする |
| Tab | 押している間、3倍に拡大する。回す速さも同じだけ下がる。ポインターが画面の外の欄にあるときは、次のbuttonへ移る普通の働きをする |
| Ctrl + 中ボタンのドラッグ、触板の2本指の開閉 | 近づく、離れる |
| 右クリック(動かさない) | 引きかけの線をやめる。視点は変わらない |
| 触れた1本指、2本指 | 回る、つかんで動かす |

| 条件 | 扱い |
|---|---|
| 指す所に家、塀、車、木がある | そこをつかむ。最後に描いた画面の奥行きから求めるので、物の種類を問わない |
| 指す所が柱から12 px以内 | 奥の地面ではなく柱をつかむ |
| 指す所が空、または離れすぎた地面 | 画面の中心を使う。見ている先が近すぎるときは、地面からの高さの分だけ先を使う |
| 指す所の物が1.4 mより近い | つかまず、奥の地面を使う |
| 地面に近い | 地面から1 mより下へ行かない。それより下を向く回し方では、位置を保って向きだけを変える。道に立って電線を見上げられる |
| 文字の入力中 | キーで動かさない。つまみを触った後は、W A S D Q Eで動き、矢印はつまみを動かす |
| 道の近くまで寄り、さらに近づく | 歩き始める。道から8 m以内で、目の高さが道から3.5 mを切ったときに移る。柱や屋根へ寄るとき、引きかけの線があるときは移らない |

動きは行き先を先に決め、画面がすぐ後から追いつく。

ホイールの1目盛りで進む割合は、40 mより近くでは約17%、400 mより遠くでは約4割とする。同じ割合にすると、街の外から地面まで20目盛り以上かかる。

見ている先までの距離は、最後につかんだ物に合わせて持ち直す。古い値が残ると、遠くでホイールを回してもほとんど動かない。手前をどこから描くかは、この距離ではなく地面からの高さで決める。高い所で手前から描くと、奥行きの目盛りが足りず、道路と地面がちらつく。

## 歩く

街を人の目の高さで見て回る。歩き方は2つあり、途中で替えても立っている所は変わらない。

| 歩き方 | 動き |
|---|---|
| 歩きやすい | 目の高さ1.45 m、毎秒4 mで、揺れない。画角が広いと2倍まで速くなる。向きは遅れずに変わる。Shiftで2.5倍 |
| 手持ちカメラ | 高さ1.4 m、毎秒1.7 mで、手ぶれ補正の付いたスマホで撮った動画のように揺れる。向きは少し遅れて付いてくる。Shiftで2倍 |

手ぶれ補正は向きの揺れをほとんど消すが、レンズごと運ばれる上下と左右の動きは消せない。そのため揺れは位置に残し(歩みで上下に約1.5 cm)、傾きと向きは1度に満たない。1歩ごとに強さが違い、かかとが着くと短く響く。

| 入力 | 動き |
|---|---|
| W、S、上下の矢印 | 前、後ろへ歩く |
| A、D | 左、右へ横歩きする |
| Q、E、左右の矢印 | 左、右を向く |
| マウス | 動かした向きを向く。buttonで始めるか画面をクリックするとマウスを固定する。固定していない間は、どのボタンのドラッグでも見回せる |
| M | 固定したマウスを放し、欄を触れるようにする。もう一度押すと固定する |
| 1本指 | 見回す。触れた所が指に付いてくる |
| 画面の矢印のbutton(指で使う画面だけ) | 押している間、前へ歩く |
| Esc、ホイールで離れる、2本指を閉じる、「終わる」、上の欄のbutton | 終わる |

| 条件 | 扱い |
|---|---|
| 寄って始める | 指していた道の上に、見ていた向きのまま立つ。その向きの8 m以内に敷地があれば、道なりを向く。歩き方は「歩きやすい」 |
| buttonで始める | 画面の中心に最も近い道の真ん中に立ち、見ていた向きに近い方の道なりを向く。8 m以内に敷地があり、反対側が空いていれば反対を向く。道がなければ画面の中心に立つ |
| 終わる | 立っていた所を、歩いていた向きのまま斜め上から見下ろす。高さは始める前と同じで、35 mより低くはしない |
| 始める、終わるときの動き | 1秒ほどで飛んで移る。降りるときは先に真上へ寄り、上がるときは先に高くなるので、家の中を通らない。飛んでいる間も操作は効く |
| 別の窓へ移ってマウスが放れた | 終わらない |
| 家の敷地 | 門や駐車場の空いた所から入れる。高さは敷地の地面に合わせる。家の形をまだ読んでいない敷地には入らず、境目に沿って進む |
| 壁、塀、車 | 30 cm手前で止まり、沿って進む。地面から50 cmから1.5 mまでにある物だけを数える。縁石と段は越え、枝と屋根の下はくぐる。庭木はすり抜ける。立っている所に後から物ができたら、出られる |
| 道の高さ | 道の上では道の高さに、外れたら地面に立つ。立体交差では、いま立っている高さに近い道を選ぶ |
| 引きかけの線 | 消さずに残す。歩く間はクリックで何も作らず、道具の欄も出さない |
| 街が大きい | 立っている所から40 m以内の道と敷地だけを調べる |

## 画面だけを見る

Hで、上の欄、道具、左右のpanel、下の欄を隠し、もう一度Hで戻す。画面の大きさは変えない。文字を打っている間は効かない。作業データには残さない。

## Draw Path

| UI項目 | 呼ぶAPI / action | control | 更新クラス | drag policy | 判定 | 理由 | 優先度 |
|---|---|---|---|---|---|---|---|
| Enable DrawPath Pick | draw store | toggle | UI | 操作中に反映 | 直して移植 | W3ではDraw Path toolの有効状態として扱う | P1 |
| Show Backbone Overlay | renderer store | toggle | `kRedraw`相当 | 操作中に反映 | そのまま | store内の派生出力表示切替だけ。見え方は[draw_interaction.md](../editor/draw_interaction.md#ポインター移動) | P1 |
| Draw branch pick | 画面上の距離 / `ResolveBranchPick` | scene pick | UI | 操作中に反映 | 直して移植 | sceneが公開hit kind/idを渡し、coreがbranch接続点を解決する。JSで近傍topologyを推測しない | P1 |
| Draw Plane Z | draw store | number | UI | 操作中に反映 | 直して移植 | 地面からの高さとして使う。地面がない場所では高さ0からの高さとする | P1 |
| Ground: Raise / Lower / Level / Smooth | `HeightField::Raise` / `Level` / `Smooth` | viewportの筆 | terrain | 操作中に反映 | 追加 | 1回のdragをUndoの1件とする。Levelは描き始めの高さへならす | P1 |
| Ground: Fit roads to ground | `RoadState::FitToGround` | button | road | commit | 追加 | 全道路の高さを今の地面から取り直す。人が決めた高さは保つ | P1 |
| Road: Fence | `RoadsideState::SetFenceAt` | viewportの道の縁 | roadside | commit | 追加 | 縁の1区切りに塀を立てる、種類を変える、消す。変わる範囲を線で示す | P1 |
| Wire: Poles along a road | `plan_row` / `GenerateBackboneBundleVariation` | viewportの道の縁 | `kRegenerate` | commit | 追加 | 選んだ側に柱を並べ、交差点で会った線へつなぐ。立つ場所を先に示す。1回の選択をUndoの1件とする | P1 |
| Path Interval | `GenerateFromBackboneSpec` | number | `kRegenerate` | release commit | そのまま | generation入力 | P1 |
| Clicked Points Only | `GenerateFromBackboneSpec` | toggle | `kRegenerate` | release commit | そのまま | `interval_m`の有無へ変換する | P1 |
| Show Preview | renderer store | toggle | `kRedraw`相当 | 操作中に反映 | そのまま | JSは点列と両端の柱の高さを示すだけで、wire幾何を補完しない | P1 |
| Keep Path After Generate | draw store | toggle | UI | 操作中に反映 | そのまま | action成功後の入力点列保持だけ | P1 |
| Path PoleType | generation action入力 | select | `kRegenerate` | release commit | そのまま | 明示テンプレートidを渡す | P1 |
| Bundle placement / Count / Height / Offset / Spread | `BackboneSpec::bundles` | ordered records | `kRegenerate` | release commit | 直して移植 | Height/Offsetはpole-local絶対値。全category共通。同じBundleTemplateを複数配置でき、行右上の小さい`＋`は配置recordを直後へ複製する。JSでSpan topologyを作らない | P1 |
| Direction Mode / Flip Direction | generation action入力 | select / button | `kRegenerate` | release commit | そのまま | `BackboneSpec`の明示入力 | P1 |
| Generate From Path | `GenerateFromBackboneSpec` | button | `kRegenerate` | commit | 直して移植 | W3のaction。`EditResult.error`を必ず表示する | P1 |
| Undo Last Point / Clear Path | draw store | button | UI | 即時 | そのまま | committed core状態は変更しない | P1 |
| Bundle Population Rules | `UpdateBundleTemplate(population_rules)` | folded rule editor | `kReshape` | number preview / count commit | 直して移植 | populationはBundleTemplateの性質。Draw Pathのglobal toggle/seedは置かず、ruleが空なら追加線なし | P1 |

## Geometry / layout / orientation

| UI項目 | 呼ぶcore API | control | 更新クラス | drag policy | 判定 | 理由 | 優先度 |
|---|---|---|---|---|---|---|---|
| Curve Samples | `UpdateGeometrySettings` | slider | `kReshape` | 約30 Hz | そのまま | curve派生を更新する | P1 |
| Sag Enabled / Sag Factor | `UpdateGeometrySettings` | toggle / number | `kReshape` | 約30 Hz | そのまま | layout endpointは変えずgeom/drawを更新する | P1 |
| Pole Clearance | `UpdateGeometrySettings` | number | `kReshape` | 約30 Hz | 直して移植 | APIが受ける設定値としてのみ扱い、JSでclearanceを解かない | P1 |
| Apply Geometry | `UpdateGeometrySettings` | button | `kReshape` | commit | 直して移植 | webでは各controlのpreview/commit actionへ分解し、Apply buttonは置かない | P1 |
| Angle Correction Enabled / Corner Threshold / Min-Max Side Scale | `UpdateLayoutSettings` | toggle / number | `kRegenerate` | release commit | そのまま | backbone span存在時も統一regenerateで反映する。errorはcore結果を表示する | P1 |
| Apply Layout | `UpdateLayoutSettings` | button | `kRegenerate` | commit | 直して移植 | form commit actionとする。unsupportedを隠さない | P1 |
| Max Tilt | generation入力 / `ApplyPoleTilt` | number | `kReposition` | 約15 Hz | 直して移植 | 新規Draw Pathは`BackboneSpec.pole_placement`、既存pole編集は独立action | P1 |
| Apply Tilt To Selected Poles | `ApplyPoleTilt(selected ids)` | button | `kReposition` | commit | そのまま | 選択対象を明示する | P1 |
| Select Poles / Midair / Spans | selection filter store | toggle | UI | 操作中に反映 | そのまま | core状態変更なし | P1 |
| Apply Tilt To All Poles | `ApplyPoleTilt(all pole ids)` | button | `kReposition` | commit | 直して移植 | 全件対象をactionが明示収集する。Draw Pathの後処理にはしない | P1 |
| Reset All Span Reference Lengths | `ResetAllSpanReferenceLengths` | button | `kReshape` | commit | そのまま | 独立した明示操作 | P1 |

## Cable template

| UI項目 | 呼ぶcore API | control | 更新クラス | drag policy | 判定 | 理由 | 優先度 |
|---|---|---|---|---|---|---|---|
| Cable Template / Name | テンプレートread / `UpdateCableTemplate` | select / read-only text | mixed | release commit | そのまま | stable idで選択する。現行desktopもnameはread-only | P1 |
| Outer Diameter / Bend Stiffness / Min Bend Radius | `UpdateCableTemplate` | number | `kReshape` | 約30 Hz | そのまま | `preferred_visible_span_ids`を必ず渡す | P1 |
| Cable Material | `UpdateCableTemplate` | select | `kRedraw` | 約30 Hz | そのまま | render/visualのみ | P1 |
| Requires Insulator / Insulator Attach Height | `UpdateCableTemplate` | toggle / number | `kRedraw` | commit | そのまま | endpoint detail curveが設定を消費する | P1 |
| Sag Factor | `UpdateCableTemplate` | number | `kReshape` | 約30 Hz | そのまま | geom/drawの再導出 | P1 |
| Cable Continuity | `UpdateCableTemplate` | select | `kRegenerate` | release commit | そのまま | decision差分。現行保留条件を表示する | P1 |
| CurveOffset Straight Supplemental | `UpdateCableTemplate` | toggle | `kReshape` | 約30 Hz | そのまま | explicit supplemental visual setting | P1 |
| Supplemental Lateral / Vertical Offset | `UpdateCableTemplate` | number | `kReshape` | 約30 Hz | そのまま | JSでoffset幾何を作らない | P1 |
| Supplemental Wobble Amplitude / Wavelength / Phase / Endpoint Envelope | `UpdateCableTemplate` | number | `kReshape` | 約30 Hz | そのまま | coreのcurve出力を再取得する | P1 |
| Apply Cable Template | `UpdateCableTemplate` | button | mixed | commit | 直して移植 | webではフィールドの更新クラスに従うactionに分ける | P1 |

## Bundle template

| UI項目 | 呼ぶcore API | control | 更新クラス | drag policy | 判定 | 理由 | 優先度 |
|---|---|---|---|---|---|---|---|
| Bundle Template / Name / Description | テンプレートread / `UpdateBundleTemplate` | select / text | mixed | release commit | そのまま | stable idで編集する | P1 |
| Bundle Cable Template / Related Pole Template / Default Layer | `UpdateBundleTemplate` | select | `kRegenerate` | release commit | 直して移植 | definition更新だけを行いrelated pole適用を暗黙に呼ばない | P1 |
| Midair Node / Midair Branch | `UpdateBundleTemplate` | toggle | `kRegenerate` | release commit | そのまま | branch pick policyが消費する | P1 |
| Span Visual Assembly / Support Band | `UpdateBundleTemplate` | folded editor | `kReshape` | commit | 直して移植 | helix、containment、wander、twistの正本設定 | P1 |
| Apply Bundle Template | `UpdateBundleTemplate` | button | mixed | commit | 直して移植 | `ApplyBundleRelatedPoleTypeToExistingPoles`の自動呼出を禁止する | P1 |
| Apply related pole type | `ApplyBundleRelatedPoleTypeToExistingPoles` | 独立button | `kRegenerate` | commit | 直して移植 | 現行はBundle/Pole Apply後に暗黙実行される。webでは独立操作にしerrorを表示する | P1 |

## Pole template

| UI項目 | 呼ぶcore API | control | 更新クラス | drag policy | 判定 | 理由 | 優先度 |
|---|---|---|---|---|---|---|---|
| Pole Template Name / Description | `UpdatePoleTypeDefinition` | text | definition | release commit | そのまま | stable idのdefinition更新 | P1 |
| Pole Default Height | `UpdatePoleTypeDefinition` | number | `kReposition` | 約15 Hz | そのまま | placement-only差分 | P1 |
| Pole Placement: category Height / Offset / Spread | `UpdatePoleTypeDefinition` | number | `kReposition` | 約15 Hz | そのまま | band配置差分。構造差分を混ぜない | P1 |
| Advanced Port Bands: Band Id / Category / Layer / Side / Role | `UpdatePoleTypeDefinition` | integer / select | `kRegenerate` | release commit | そのまま | identity/placement structure差分 | P1 |
| Advanced Port Bands: Lateral Center-Min-Max / Height Center-Min-Max / Priority / Min Spacing | `UpdatePoleTypeDefinition` | number | mixed | release commit | そのまま |既存構造内の位置差分だけならreposition、その他はcoreの判定に従う | P1 |
| Advanced Port Bands: Allow Multiple / Overflow Policy / Enabled | `UpdatePoleTypeDefinition` | toggle / select | `kRegenerate` | release commit | そのまま | structure/decision差分 | P1 |
| Add / Remove Port Band | `UpdatePoleTypeDefinition` | button | `kRegenerate` | commit | そのまま | active backbone使用時も統一regenerateで反映する。errorはcore結果を表示する | P1 |
| Anchor Slot: Slot Id / Usage / Local XYZ / Priority / Enabled | `UpdatePoleTypeDefinition` | integer / select / number / toggle | `kRegenerate` | release commit | そのまま | support structure差分 | P1 |
| Add / Remove Anchor Slot | `UpdatePoleTypeDefinition` | button | `kRegenerate` | commit | そのまま | active backbone使用時も統一regenerateで反映する。errorはcore結果を表示する | P1 |
| Apply Pole Template | `UpdatePoleTypeDefinition` | button | mixed | commit | 直して移植 | `ApplyBundleRelatedPoleTypeToExistingPoles`の自動呼出を禁止する | P1 |

## Visual / inspection

| UI項目 | 呼ぶcore API / source | control | 更新クラス | drag policy | 判定 | 理由 | 優先度 |
|---|---|---|---|---|---|---|---|
| Enable Insulators | `UpdateVisualSettings` | toggle | `kRedraw` | 約30 Hz | そのまま | visualキャッシュの決定済み値だけを表示する | P1 |
| Support Center Threshold / Arm Extra / Insulator Radius-Length | `UpdateVisualSettings` | number | `kRedraw` | 約30 Hz | そのまま | core visual出力を再取得する | P1 |
| Solid Support Render | renderer store | toggle | `kRedraw` | 操作中に反映 | そのまま | backend表示方式だけ | P1 |
| Apply Visual Cache Settings | `UpdateVisualSettings` | button | `kRedraw` | commit | 直して移植 | webでは各controlのpreview/commitに分解する | P1 |
| Clear Pole Orientation Override | `ClearPoleOrientationOverride` | button | `kReposition` | commit | そのまま | 独立操作、error表示必須 | P1 |
| Clear Span Socket Override A/B | `ClearSpanEndpointSocketOverride` | button | `kRegenerate` | commit | そのまま | backbone spanでも統一regenerateで反映する。errorはcore結果を表示する | P1 |
| Clear Branch Down Offset Override | `ClearSpanBranchDownOffsetOverride` | button | `kRegenerate` | commit | そのまま | backbone spanでも統一regenerateで反映する。errorはcore結果を表示する | P1 |
| Selected entity summary / neutral span出力 | 公開`CoreView` / wasm readモデル | read-only | read | - | 直して移植 | W2/W4では主要id・種類・出力有無に絞り、desktopの全文dumpは移さない | P1 |
| Pole Height Debug: Show Ports / Supports / Bundles | なし | toggle | debug | - | 捨てる | debug canvas専用 | P2 |
| Pole Height marker drag | `SetPortWorldPositionManual` | invisible drag | `kReposition` | - | 捨てる | debug canvasから正本を手動化する操作で通常編集ではない | P2 |
| Show Span AABB / Segment AABB / Visual Curve Controls / Highlight Selected Bundle | renderer debug store | toggle | debug | - | 捨てる | W4はP2 debugを実装しない | P2 |
| Backbone Junction Debug / 検証dump / Stats | 公開query | read-only | debug | - | 捨てる | desktop診断表示。error panelは別途P1として持つ | P2 |

## 監査結果

controlを直接呼ぶ箇所は、次の130件を照合した。

| file | button | slider | 入力 | checkbox | combo | invisible button | 合計 |
|---|---:|---:|---:|---:|---:|---:|---:|
| `viewer/src/panels.cpp` | 20 | 5 | 44 | 25 | 15 | 2 | 111 |
| `viewer/src/draw_path.cpp` | 5 | 0 | 5 | 6 | 3 | 0 | 19 |
| `viewer/src/render_overlay.cpp` | 0 | 0 | 0 | 0 | 0 | 0 | 0 |

`Selectable`はcomboの候補とoutlinerの反復項目なので、独立した操作の数には加算していない。`InputTextString`と動的なラベルを使うrelated link / object listは、それぞれ上表のテンプレートのテキスト入力、related links、outlinerとして監査した。

現在、次の問題を把握している。

- `Apply Bundle Template`は成功後に`ApplyBundleRelatedPoleTypeToExistingPoles`を暗黙実行する。
- `Apply Pole Template`も成功後に同APIを暗黙実行する。
- 後段が失敗すると先行したテンプレート更新は既に成功しているのに、UIは一つのApplyが失敗したように見える。
- web viewerではテンプレート更新とrelated pole適用を別action / buttonにし、各操作の`EditResult.error`を表示する。
- テンプレートの未対応decision/structure差分は [merge_readiness.md](../merge_readiness.md) の条件でunsupportedになり得る。
  `UpdateLayoutSettings`とspan overrideはbackbone spanでも統一regenerateで反映する。事前推測せずcoreのerrorを表示する。

## W4 実装結果

P1で実装済みの機能群は次の通り。

- Draw Path: ground click、pole/bundle選択、count、interval、clicked-only、direction、preview、
  overlay、keep path、undo、clear、generation error。
- camera/workspace: [カメラ](#カメラ)、FOV、panel表示、panel幅。
- geometry/layout/visual: 更新クラスに従うpreview/commit、Esc cancel、error表示。
- orientation: selected/all pole tilt、span reference length reset、selection filter。
- Cable/Bundle/Poleテンプレート: 現在値の読込と明示的な更新。Pole band/anchor slotを含む。
- related pole type: 独立したボタンとし、Bundle/Poleテンプレートの更新から暗黙に呼び出さない。
- outliner/inspection: pole/port/span/midair一覧、主要値、選択解除。
- override clear: pole orientation、span socket A/B、branch down。

P1だが意図的に除外した項目。

- Related entity links: W1の最小inspection境界にlinkを含めていない。ID関係をJSで再構成しない。
- Unified UI toggle: webは単一workspaceを唯一の構成とし、旧window modeを持たない。
- direct object edit: desktop側も無効であり、Draw Pathと明示template/update actionだけを入口にする。

## 描画のまとめ方

街が大きくなっても、1回の編集と1枚の描画が遅くならないように、物の種類ごとにまとめ方を決める。

| 物 | まとめ方 | 編集したとき |
|---|---|---|
| 電線 | 地面の32 m四方ごとに1つの形。1本ずつ描くと描画命令が街で一番多くなり、街全体で1つにすると編集のたびに全部を写す | 変わった升目だけを作り直す |
| 柱と機材、引込線の金具 | モデルごとの位置の一覧を、材質ごとに1つの描画命令へ | 変わったモデルの位置の一覧だけを送る |
| 道路、塀 | Coreが返す区画を、材質ごとに1つの描画命令へ | Coreが作り直した区画だけを入れ替える |
| 庭木 | 木の種類ごとの位置の一覧を、1つの描画命令へ | 変わった一覧だけを送る |
| 地面、家 | 区画、街区ごと | 作り直した分だけを入れ替える |
| 電線の経路の線と丸 | 種類ごとに1つ | 変わった1本だけを送る |

使ってよい時間と三角形の量は[街全体の計画](../city_plan.md#1コマに使ってよい量)で決めている。CPUの時間は描画命令の数で、GPUの時間は三角形の数と画素の数で決まる。描画命令を減らすため、`web/src/render/together.ts`が、同じ材質のメッシュを1つの長い頂点の列へ写し、`WEBGL_multi_draw`の1回の命令で描く。1つの列は約13万頂点までとし、後から来た物は次の列へ入れる。長い列を送り直すと、その間画面が止まるためである。元のメッシュは画面に入れずに持ち、毎コマ、版の番号だけを比べて変わった物を写し直す。選択の当たり判定には元のメッシュを使う。

材質を切り替えるたびに画像と設定を送り直すので、切り替えは描画そのものより高くつく。部品のモデルは同じ塗装や亜鉛めっきをそれぞれ持っているので、読み込んだときに見た目の同じ材質を1つにする(`web/src/render/sharedMaterials.ts`)。共有した材質は、誰も書き換えず、捨てない。家のガラスは電線より先にまとめて描く。奥から順に描くと、ガラスと電線が1つずつ入れ替わるためである。

Firefoxにはこの命令がない。そこで頂点に部品の番号を持たせ、番号から位置の一覧を引く。1個だけ置く物は、列の中で隣り合う限り1回の命令で描ける。複数置く物は、形ごとに1回の命令で描く。材質や頂点の列は切り替えないので、元のメッシュを1つずつ描くより速い。番号は頂点に1つなので、同じ形を別々の場所に置くメッシュは、列の中に頂点を分けて持つ。

庭木は、1つの形を葉の多い順に11の範囲へ分け、木を葉の多い順に並べる。一番少ない葉は全部の木で描き、葉を足す範囲は、それだけの葉が要る手前の木の分だけ描く。葉の量ごとに頂点を分けて持つと、歩くたびに何十MBも送り直して画面が止まる。

画面に入る葉の全部に上限を設ける。ページの1画素につき三角形0.3枚で、30万枚から90万枚までとする。超えるときは、街の葉を一様に、最大2倍まで大きく少なくする。1秒に25%までずつ変えるので、変わる所は見えない。

葉はアルファで抜いた板にしない。板は三角形を減らす代わりに塗る画素を増やす。庭木を全部消しても、4K(RTX 3060)でGPUの時間は14〜16ミリ秒のうち1.5ミリ秒までしか減らず、板にして得られる分はそれより小さい。

柱の機材、引込線の金具、庭木、落ち葉は、今の視界に入る物だけを1つずつ選んで描く。視界は左右上下に11度、4 m(高い所では高さの15%)だけ広く取り、そこから出るまで選び直さない。広く取らないと、画面の端で物が遅れて出る。影は、視界の外の物も落とす。置く場所は一度だけ送り、向きが変わったときは、どれを描くかの番号だけを送る。場所ごと送り直すと、向きを変えるたびに10 MBを超えて画面が止まる。

柱の機材と金具には、遠くで使う粗い形を持たせる。読み込んだモデルから`web/src/render/simplify.ts`が自動で作るので、モデルを足しても手で用意しなくてよい。

| 元の形とのずれ | 使い始める距離(縦920ポイントの画面) |
|---|---|
| なし | 0 m |
| 5 mm | 5 m |
| 2 cm | 21 m |
| 8 cm | 83 m |

- ずれがページの1ポイントに収まる距離から使う。望遠にすると、その分だけ遠くまで細かい形を使う
- 小さい部品も消さない。表面積が元の4分の3より減る所では、それ以上減らさない。減らすと、細い棒が裏表のない帯になり、横から見えなくなる
- 光の向きが面の裏を向く減らし方はしない。その面だけ黒くなる
- 影には、どの距離でも2 cmの形を使う
- 粗い形は、本来の材質がそろった後にワーカーで作る。できるまでは元の形で描く

影は、影の範囲の中にある街をもう一度描くので、1コマの中で一番重い。

| 決めたこと | 値 |
|---|---|
| 影の範囲を動かす刻み | 影の画像の160画素分。歩いても数歩に1回しか描き直さない |
| 視点が速く動いて範囲が移り続ける間 | 近い影は0.12秒、遠い影は0.4秒に1回 |
| 物が増減、移動している間 | 近い影は0.25秒、遠い影は1秒に1回 |
| 何も変わらない間 | 近い影は3秒、遠い影は9秒に1回 |
| 1コマに描く影 | 近い影か遠い影のどちらか1枚 |

隅の暗がりは、ページの画素の縦横それぞれ半分の細かさで計算する。画面の拡大率が150%でもスマホでも、計算する量は増えない。暗がりには細い縁がないので見分けられない。電線と家のガラスは、暗がりを塗った後に描く。暗がりは後ろの物の形から決まるので、先に描くと後ろの暗がりが手前に重なるためである。塗るのと描くのは1回で済ませる。分けると、分けた回数だけ画面全体を写し直し、4Kやスマホではそれだけで街を描く時間の何割にもなる。暗がりを探す点は、画素の中心にそろえる。そろえないと、探す幅が1画素より狭くなる遠くの平らな地面が、囲まれた所と間違えられて帯状に暗くなる。

電線は、升目までの距離で点の数を減らす。減らすのは、減らした線と元の線のずれが画面の1画素より小さくなる所だけにする。遠い線は1画素の幅で薄く描くので、巻き付けのような細かい形は減らしても見え方が変わらない。

| 升目の縁までの距離 | 残す点 |
|---|---|
| 10 mまで | 全部 |
| 10 mから35 m | ずれが6 mm以内になる点 |
| 35 mから120 m | ずれが2 cm以内になる点 |
| 120 mから | ずれが7 cm以内になる点 |

頂点は1つの列を共有し、どの点を結ぶかだけを距離ごとに持つ。切り替えでは結び方の範囲だけを変えるので、近づいても作り直さない。影も同じ形で落とす。

ただし全部の点を持つのは、視点から170 mより近くなった升目だけにする。遠い升目は最も粗い点だけを持ち、200 mより離れた升目は粗い形へ戻す。戻すのは視点がゆっくりのときだけにする。点が多すぎても見え方は変わらない。1 km²の街の全部の点を持つと、線だけで2 GBを超えるためである。

Firefoxの滑らかさは、画面のある窓で測る。画面のない起動(`--headless`)では、描いた絵を1コマごとにメモリへ読み戻して合成するので、実際の半分ほどの値が出る。

視点に合わせて選び直す物は、毎コマ選び直さない。選び直しと送信は、視点を回している間の1コマの半分以上を占めていた。

| 物 | 選び直す間隔 |
|---|---|
| 家、庭木 | 0.18秒 |
| 落ち葉 | 0.25秒 |
| 引込線、支線、段差スロープ | 0.2秒 |

期限を過ぎた物から順に選び直し、1コマに2ミリ秒を超えたら残りは次のコマへ回す。庭木を選び直すのは1回で20ミリ秒かかるので、1コマに2ミリ秒ずつ続きを進める。2秒以内に通り過ぎる速さで視点が動いている家は、詳しい形を読まない。視点がゆっくりになったときに読む。

視界から外れた形は、場所が足りなくなるまでGPUに残す。視点を左右に振ると同じ家と木が何度も出入りするので、そのたびに送り直さない。必要な場所の2.5倍を超えたら詰め直す。捨てた形の場所は、すぐに空ける。

視界の外の家の形は、1コマに1つずつ先にGPUへ送る。視界に入ってから送ると、振り向いたコマに100軒ぶんが重なる。

庭木の形と家のファイルは、別々のワーカーで組み立てる。1回のやり取りで24件までまとめて送り、まとめて返す。Firefoxはページを開いている間、ワーカーからの知らせを1つずつ後回しにするので、1軒ずつ返すと街の家が届くのに7秒かかる。街の全部をまとめたファイルは、ワーカーが自分で読んで開き、ページを開いた最初に頼む。ページ側で読むと、他の準備と順番を争って家が後ろに並ぶ。読んだ家の形を1つの頂点の列へつなぐのも、歩く人が通れない所の地図を作るのもワーカーで行い、画面側は出来上がった物を1コマに4ミリ秒までずつ置く。葉の輪郭は近くの木だけに要るので、初めて近づいた時に頼み、届くまでは輪郭のない葉で描く。落ち葉と引込線は近い所から、コマごとに数ミリ秒ずつ作る。

Coreが作り直さなかった物は同じobjectのまま届く。描画側はobjectが同じなら中身を比べずに使い続けるので、編集のたびに一覧を作り直して渡さない。

シェーダーの翻訳は初めて開く端末では合わせて数十秒ぶんあり、並べて頼んでも数秒かかる。描くときに初めて翻訳すると、1つ0.4〜1.2秒ずつ画面が止まる。そのため開くのに翻訳を待たず、用意のできていない物は軽い仮の材質で描く。形、位置、おおよその色は同じで、編集もできる。

仮の材質は`web/src/render/standIns.ts`が描く間だけ付け替える。ほかの処理からは、いつも本来の材質が付いて見える。色や形をシェーダーの中で作る材質は、`drawnFirstAs`で仮の材質を渡す。渡さなければ、色、画像、面の向きから作る。

翻訳にかかる時間は、1つのシェーダーに入れた分岐と繰り返しの掛け算で延びる。表面のむらは画素ごとに計算せず、開いたときに作る1枚の画像(`web/src/render/surfaceNoise.ts`)から読む。路面の跡は、掘り返し、道に沿うもの、蓋の3つのシェーダーに分ける。同じ計算を並べて書くと、Direct3Dはその数だけ翻訳する。影の17点の読み取りと空の雲のむらは、回数が実行時に決まる繰り返しにして、1回の翻訳で済ませる。

Firefoxはシェーダーを描画と同じ列で1つずつ作るので、まとめて頼むと全部の時間の合計だけ画面が止まる。このブラウザーでは`web/src/render/shaderLine.ts`が1つずつ頼み、できるのを待って画面を描いてから次を頼む。視点を動かしている間は、止まるまで最長4秒待つ。止まっている間に作れば、画面が止まっても見えないためである。視点を動かし続けると、本来の材質がそろうのは遅くなる。本来の材質へは、1つできるごとに替え、広く見える道路と地面を部品より先に頼む。開いた街の電柱と電線が出そろうまでは、頼むのを待つ。先に頼むと、電柱がその後ろに並ぶためである。

見え方は次の順に整う。後ろほど翻訳が重い。

1. 影と仕上げ、仮の材質
2. 地面、街路、部品の本来の材質
3. 隅の暗がり
4. 路面の汚れ
5. 作り込んだ家。家が届いて初めて翻訳を頼み、それまでは仮の家を見せる

ダウンロードを待つのはWASMと画面のコードだけで、残りは画面を出してから届いた順に入れる。空、影、仮の材質はWASMも道路も要らないので、WASMを待つ間に準備する。

| 届いていない物 | その間の見え方と操作 |
|---|---|
| 書体 | 端末の書体で出し、届いたら替える |
| 舗装の画像 | 近い色の小さな模様で描き、届いたら替える。ほかの全部より重いので、部品の後に頼む |
| 柱、標識、引込線の部品 | 「部品を読み込んでいます」と出し、地面だけを見せる。編集は受け付けない。届いたら保存した街を開く |
| 柱の部品（サンプルの街） | 道と家は先に出す。柱はその後に立てる |
| 家を作るプログラム | 道と柱だけで続ける |

読み込めなかった部品があれば、開けなかった理由だけを出す。

保存した街の線と柱の機材は、開いてから視点に近い所の順に描き足す(`state_and_persistence.md`)。1回の量は、画面のほかの処理にかかった時間と同じくらいに合わせる。その間も操作と編集を受け付ける。描き足しただけでは線の通り道は変わらないので、引込線と支線は計算し直さない(`wiresRevision`)。

## Workspace persistence

web viewerは、バージョン付きのworkspace文書をブラウザーのローカルストレージへ自動保存する。文書には、Coreの正本を保存した文字列と、編集中の経路・テンプレート選択・表示・panel配置等のWeb設定をまとめて保持する。次回起動時には、Coreを先にloadしてからWeb設定と派生したsceneを復元する。

保存した道路だけを読めない場合は、道路を初期状態にして残りを復元し、理由を表示する。読めなかった文書は別のキーへ1つだけ残す。

parts、catalog、timing、log等の再取得可能な値は保存しない。

storeの変更は250msのdebounceをかけて保存し、ページを閉じる際は同期的にflushする。`Reset`は起動時のfactory CoreStateと既定Web設定へ戻し、その状態でキャッシュを置換する。サンプルの街では、保存に触れずにサンプルを作り直す。部品の読み込み中と街を作っている間の`Reset`は受け付けない。手動Save/LoadはCore archiveの入出力として残し、Load後の状態は次のキャッシュflushに含める。

### Smoke確認

- Saveで状態を表すテキストを保存し、別操作後にLoadすると保存時のpole / span / curve表示へ戻る。
- バージョン不一致または途中で切れた状態テキストをLoadするとerrorが表示され、現在の表示と状態は変わらない。
