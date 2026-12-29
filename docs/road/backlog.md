# Road backlog

現在の標準機能から外した項目。目的と再開条件だけを残す。詳細設計と未実装型はここに書かない。段階として進めている物は[street_design.md](street_design.md)の段階表と後回しの一覧にあり、ここには載せない。現行の契約は`architecture.md` / `operation_semantics.md` / `supported_operations.md`を見る。

| 項目 | 目的 | 再開条件 |
|---|---|---|
| 手動線マーキング | 自動白線で表現できない個別の線を引く | どの線が自動で出せてどれが出せないかを実際の断面で確認してから。標準UI・公開APIから外し、保存フィールドだけ残している |
| 手動面マーキング | ゼブラ等の面を個別に置く | 同上 |
| 動かして横切った道をつなぐ | nodeや曲線を動かして新しく横切った場所も交差点にする | 動かした道が重なったまま残って困る場面が出てから。動かす途中の形ごとにつなぐと元へ戻せないので、離したときだけつなぐ |
| 区間途中の部分削除 | segment内の範囲を消す | segment単位の通常削除では足りない場面が実際に出てから再検討する。この操作は保存対象ではないため、公開経路も削除済み |
| raw lane topology編集 | 曖昧なjunctionで車線接続を明示指定する | junctionの自動解決が曖昧になる実例を集めてから。どの車線からどの車線へ接続するかを、UIで明示的に選べる形で設計する。`lane_connections` / `boundary_continuations`はjunction生成が内部利用するため保存フィールドは残る |
| 車線どうしの分岐と合流のつながり | どの車線からどの車線へ入るかを保存する | 車の通り道を作るとき。形としての分岐と合流は、ランプをつなぐ操作で作れる。境界のIDを利用者に選ばせていた以前の操作は削除した |
| 白線幅の所有権移動 | style IDから物理幅を導く表をWebへ移す | 幅の保存場所を決めてから移行する。現在のarchiveにはstyle IDだけを保存し、物理幅はCore内の`marking_width_m`で決めている。現段階では、スキーマ変更後に旧archiveとの互換性を保証しない |
| wire製品カタログの所有権移動 | 電柱型・束・ケーブル・取付テンプレートをWebへ移す | roadの断面と同じ扱いにする。`CoreState()`は4つのcatalogを自動登録し、Webの`defaultBundlePreset.ts`は固定ID 101/102/104を仮定している。archiveには定義を保存するため、Load互換は維持できる。wireテスト内の457箇所のCoreState生成と、4種のWASM入力スキーマが移行対象となる |

## 端部構造

L字溝・縁石・median edgeは、`BoundaryProfile`のcontourとして実装済みである。契約は`architecture.md`の「Boundary profile」に従う。edge datumはcontourのlateral 0に置き、L字溝の道路側垂直面をそこへ合わせる。

埋設部・基礎の下面を表すstructural envelope、面ごとの勾配の扱い、socket、蓋やgratingのinstanceは、まだ設計していない。下面が必要になった場合はcontourをもう1本追加する。閉曲線・hole・booleanへは範囲を広げない。

## 却下

再提案する場合は、ここに書いた理由が変わったことを示す。

- 車両のroute choice・右左折判断: 交通対応時の導出物。既存のlane幾何pathへ交通判断を混ぜない
- アウトインアウト: 道路境界を動かす場合と車両経路だけを動かす場合を分けられていない
- `BoundaryProfile`の丸み種別: 未使用のjoin欄を先に置かない。丸み編集を実装するときに追加する
- `NodeConnectionPolicyOverride`の追加値: Auto / ForcePassThrough / ForceCorner / ForceJunction以外を先に定義しない
- 高架壁と地上curbの自動変換: 明示的な構造切替がなければunsupportedのままにする
- 交通・信号・7方向以上の交差点・複雑車線分岐・短距離多重遷移・排水計算: 全てのphaseで対象外

## 保存互換性

現段階のRoad archiveは現行スキーマだけを読み書きし、旧スキーマとの後方互換を保証しない。バージョンフィールドとmigration機構は持たず、保存互換を保証する段階になった時点で改めて導入する。
