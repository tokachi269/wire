# Road検証

Road検証はリポジトリ共通方針[`../testing.md`](../testing.md)に従う。この文書ではRoad固有の検証機構だけを定義する。

製品コードで編集やloadを行う境界と、代表的なテスト観測点では、製品側の`ValidateGraphInvariants`を使う。テスト側に競合する不変条件を定義しない。`tools/road_arch_lint.py`で安定したRoadのsource構造を検査し、`road_architecture_contract_tests`で実行時不変条件、metamorphic、differential、シナリオを検証する。

`road_tests`と`road_architecture_contract_tests`は、`road_tests 0 5`のように番号と分割数を渡すと、その組だけを実行する。全部の番号を同時に走らせれば、全件を短い時間で確認できる。

検証方法の代表例は、並べ替え時の識別情報の保存を確認する`lane_endpoint_identity_ignores_template_order`、無関係な状態への非干渉を確認する`add_lane_leaves_unrelated_corridors_bit_identical`、状態を持つ操作列の不変条件を確認する`seeded_operation_sequences_preserve_contracts`である。

状態の表を持つ振る舞いは、表の条件を掛け合わせて検証する。テストは結果を状態に分け、表の全てのセルに着いたことを確かめる。着かないセルがあれば失敗とする。期待値はテスト側の独立した式で計算する。例は[交差点の角の状態](operation_semantics.md#交差点の角の状態)を検証する`every_corner_state_keeps_its_shape`である。

これらのテスト名は、参照先を見つけるための手掛かりである。汎用的な検証方針や必須メタデータとしては扱わない。
