# Road検証

Road検証はリポジトリ共通方針[`../testing.md`](../testing.md)に従う。この文書ではRoad固有の検証機構だけを定義する。

製品コードで編集やloadを行う境界と、代表的なテスト観測点では、製品側の`ValidateGraphInvariants`を使う。テスト側に競合する不変条件を定義しない。`tools/road_arch_lint.py`で安定したRoadのsource構造を検査し、`road_architecture_contract_tests`で実行時不変条件、metamorphic、differential、シナリオを検証する。

`road_tests`と`road_architecture_contract_tests`は、`road_tests 0 5`のように番号と分割数を渡すと、その組だけを実行する。全部の番号を同時に走らせれば、全件を短い時間で確認できる。

検証方法の代表例は、並べ替え時の識別情報の保存を確認する`lane_endpoint_identity_ignores_template_order`、無関係な状態への非干渉を確認する`add_lane_leaves_unrelated_corridors_bit_identical`、状態を持つ操作列の不変条件を確認する`seeded_operation_sequences_preserve_contracts`である。

状態の表を持つ振る舞いは、表の条件を掛け合わせて検証する。テストは結果を状態に分け、表の全てのセルに着いたことを確かめる。着かないセルがあれば失敗とする。期待値はテスト側の独立した式で計算する。例は[交差点の角の状態](operation_semantics.md#交差点の角の状態)を検証する`every_corner_state_keeps_its_shape`である。

これらのテスト名は、参照先を見つけるための手掛かりである。汎用的な検証方針や必須メタデータとしては扱わない。

## 編集操作で確かめること

編集操作を足すか変えるときは、次の性質を契約テストで確かめる。

| 性質 | 確かめ方 |
|---|---|
| 変わった範囲だけの作り直しが、全体と一致する | `state.derived()`と`generate_road(state.graph())`を比べる |
| 保存して開いても同じ形になる | `Load(Save())`の派生結果を比べる |
| 拒否した操作が何も変えない | 前後の`Save()`の文字列を比べる |
| 面に隙間と段差がない | 契約テストの`tears`で、操作した所とその先の継ぎ目を調べる |
| 引き方によらない | 引いた向き、corridorの向き、左右、車線の向きを掛け合わせる |

最初に失敗したテストは、失敗の値を出して、生成の誤りか期待値の誤りかを分けてから直す。buildが失敗しても前の実行ファイルは残るので、build成功を確かめてから結果を読む。

## 画面での確認

テストの合格は、見た目の合格ではない。形を変えたら、横、真上、近くから見る。継ぎ目、交差点の口、変化の始まりと終わり、引く向きを逆にした場合を含める。

- WASMが今のsourceのものか先に確かめる。`web`で`node scripts/wasm-source-hash.mjs`の結果と`src/wasm-generated/source-hash.txt`を比べる。
- 画面には利用者の道路が保存されている。始める前に区間の番号を控え、終わったら自分が引いた道だけを消す。ランプは本線より先に消す。
- 地面に埋もれて見えたら、真上からも見て、同じ場所へ普通の道を引いて比べる。山を切り通した道は、手前の地面に隠れるだけのことがある。
- 地面のデータがない場所では、道路が仮の平面に埋もれる。地面を編集した範囲の中で見る。
