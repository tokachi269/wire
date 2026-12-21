# Main merge readiness

この文書は、mainへmergeする前のゲートを示す。現在の保留、blocker、検証で見つかった不足は[status.md](status.md)にある。

[支持腕と通信線の取付](status.md#支持腕と通信線の取付)では、指定した縦配置と金具への接続を維持する。共有腕とクランプの隙間は保留中。

柱上機材のBlender制作移行は段階実装中である。M01は制作blendとGLBの往復・外部socket追従を検証済み。分岐と結束を含む3例を[Web viewerで確認した](status.md#m01の接続金具)。固定配線の全数確認と複数の装柱パターンへの展開は段階実装中。残る確認は[status.mdの柱上機材](status.md#柱上機材の制作移行)、制作契約は[wire/pole_fittings.md](wire/pole_fittings.md)を参照する。

柱間の空中分岐は、低圧・光ケーブルの吊架と独立した線の交差を[通常表示と拡大で確認した](status.md#柱間の空中分岐)。玉碍子・光クロージャの自動配置と、残る線上機材は[区間置換の確認結果](status.md#架空地線と光クロージャ)にまとめた。同じ線で手動指定と重なる自動配置の扱いは[線上モデルの規約](wire/models.md#span内モデル玉碍子端子函)に従う。光クロージャの筐体と支持線の離隔は上記の確認結果に残している。

## 必須の確認

- Coreの既定テストが通る
- backbone acceptanceが通る
- viewerのテストが通る
- viewer applicationがbuildできる
- `tools/arch_lint.py`が通る
- `tools/test_family_lint.py`が通る
- `git diff --check`が通る
- working treeが意図した状態である
- 正本のsave -> loadで、再保存したbyte列と、再導出したlayout / curve / bounds / visualがbit-exact roundtripのテストを通る

実行コマンドは[command_cheatsheet.md](command_cheatsheet.md)を参照する。

## architecture条件

- `SavedBackboneGraph`がtopology authorityである
- pair/open/rowの決定者が一箇所である
- layout/geom/drawが上流判断を再実行しない
- viewer/inspectionが状態を補正しない
- v1/recalc/materializationへのfallbackがない
- post-edit regenerateと通常生成の`GenerateFromBackboneSpec`は、入力、識別情報、binding、構造条件を満たさない要求を状態変更前にunsupportedとして拒否する。後半の派生幾何処理で失敗した場合も、本状態を変更しない
- post-editの成功時に古い出力を残さない
- Wire Coreが他ドメインの型へ依存しない
- Bundleのテンプレートを識別するには`BundleTemplateId`を使い、`BundleKind`はcategory/tagとしてだけ使う

## merge可能条件

必須の確認が全て通った時点で、source上はmerge可能と判断する。実画面の最終確認とmainとの競合確認は別途行う。
