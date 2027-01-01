# docs

現行の正本は次のとおり。作業履歴と過去の計画はGitで確認する。docsに作業日記を追加しない。

| 範囲 | 入口 | 内容 |
|---|---|---|
| リポジトリ共通 | [architecture.md](architecture.md) | authority、依存方向、トランザクション契約 |
| 検証 | [testing.md](testing.md) | 契約中心の検証方針、evidence、lintとの分担 |
| 命名 | [architecture_naming.md](architecture_naming.md) | ドメインをまたぐ動詞の定義 |
| merge判断 | [merge_readiness.md](merge_readiness.md) | mainへmergeする前のゲート |
| 現在の状況 | [status.md](status.md) | 保留、blocker、検証で見つかった不足 |
| Wire | [wire/architecture.md](wire/architecture.md) | Wireの設計文書への入口 |
| Road | [road/architecture.md](road/architecture.md) | Roadの設計文書への入口 |
| 街の条件と見た目 | [street_conditions.md](street_conditions.md) | 年代、手入れ、緑の量と、汚れ、路面の跡、落ち葉や草の決め方 |
| 見た目の質を上げる進め方 | [looks.md](looks.md) | 実物との比べ方、作り物に見える原因と直し方、終わりの目安 |
| Roadの計画と進め方 | [road/street_design.md](road/street_design.md) | 段階の状態、次にやること、後回しの一覧 |
| 都市全体の計画 | [city_plan.md](city_plan.md) | 住宅街から都市全体へ広げるために要る物、順番の案、先に決めること |
| Terrain | [terrain/architecture.md](terrain/architecture.md) | 地面の高さの設計文書 |
| Roadside | [roadside/architecture.md](roadside/architecture.md) | 道路の縁に立つ物の設計文書 |
| 敷地と家 | [houses/architecture.md](houses/architecture.md) | 家を作る`roof_generator`をWebへつなぐ設計文書 |
| Viewer | [viewer/operations.md](viewer/operations.md) | viewer操作契約とlayout |
| 描画の共通契約 | [editor/draw_interaction.md](editor/draw_interaction.md) | RoadとWireが共有するイベント契約 |
| エージェント手順 | [engineering/agent_harness.md](engineering/agent_harness.md) | 開発支援の共通手順 |
| 実行コマンド | [command_cheatsheet.md](command_cheatsheet.md) | 実績あるローカル実行コマンド |

完了した調査の記録は[history/](history/README.md)にある。正本と混ぜない。

各ドメインの文書一覧は入口文書の参照先に従う。索引をここと各ディレクトリで二重に持たない。
