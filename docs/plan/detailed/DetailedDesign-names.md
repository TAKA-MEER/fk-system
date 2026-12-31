# 名前辞書

[DetailedDesign.md](DetailedDesign.md) の詳細。**この文書に無い名前を実装で作ってはいけない。**

> **`DD-1`**: 名前を発明する余地をゼロにする。必要な名前が無いと分かったら、
> **実装する前にこのファイルへ行を足す。**

**2026-11-04: 自律測定の移動（[-auto.md](DetailedDesign-auto.md)）の名前を足した。** **2026-11-12: 画面（[-web.md](DetailedDesign-web.md)）の名前を足した（案。「案」と書いた行はユーザーの確認待ち）。**接頭辞・名前空間・ポート・コンテナ名（§0・§6）は **2026-11-05 ユーザー承認**。

---

## 0. 命名規則

**th-system と同じ構成で作る**（2026-11-04 ユーザー決定。[Spec-open.md](../spec/Spec-open.md) `FK-A2`）ので、th-system [DetailedDesign-names.md](../../../../th-system/docs/plan/detailed/DetailedDesign-names.md) §0 に揃える
（パッケージ接頭辞だけを本システム用に決める）。

| 対象 | 規則（2026-11-05 ユーザー承認） | 例 |
| --- | --- | --- |
| パッケージ | `fk_<領域>` | `fk_auto` |
| トピック・サービス | **`/fk/<領域>/<名前>`**（th と同じ ROS 2 のドメインに居るので、th の名前空間とぶつからないよう `/fk/` を前に付ける） | `/fk/auto/state` |
| 指示（画面 → 機能側） | `<領域>.<名前>`（th の `ui.*`・`meas.*` と同じ形） | `auto.start` |
| 段・理由 | 段は大文字スネーク、理由キーは小文字スネーク | `GOAL` ／ `no_path` |
| パラメータ | 小文字スネーク。単位を接尾辞に付ける | `blocked_wait_s` |
| 作業パケット | `WP-<領域>-<番号>` | `WP-AUTO-01` |

## 1. 関連システム側の名前（参照のみ・こちらでは発明しない）

`FK-A1` で結合すると決まったら、結合に関わる相手側の名前を出典つきで載せる。**正は相手の文書とコード。**
**th-system とのやり取り（自律測定と、お立会試験の停止命令の間）の名前と形は th-system が書き、本システムが確かめる**（2026-11-04 ユーザー決定）。

| 相手 | 正 | 状態 |
| --- | --- | --- |
| th-system | th [DetailedDesign-measure.md](../../../../th-system/docs/plan/detailed/DetailedDesign-measure.md)（通り道 §1・名前の一覧 §2・型 §3・画面 §4・入口の分離 §5）。型は th `th_ws/src/th_system_msgs` を取り込み、版 `interface_version` で照合する | **2026-11-04 本システムが確かめ、ユーザーが承認。**自己位置を見失ったときに目的地を取り消して返すことを th に頼み、th が反映した（th `6f1ca35`。[Spec-open.md](../spec/Spec-open.md) §1.2）。版は `"1"` のまま（th は実装前の案の直しでは上げない） |

| hve-system（昇降部） | hve [DetailedDesign-names.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-names.md)（2026-11-05 に案から移された）と [DetailedDesign-protocol-modules.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-protocol-modules.md)。作業パケットは hve の段階 6（`WP-LIFT-13`・`14` ほか）。今の実物は hve [DetailedDesign-protocol.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-protocol.md) §2。`busy_label` は UTF-8 で 48 バイトまで（超えると無しの扱い）。本システムは名前 `fk`・`operator: auto`・`busy_label`「測定操作中」で繋ぐ | **2026-11-05 本システムが確かめた。**頼み（測定機構の欄は分からないとき `null`）は hve が反映（hve `6411a6f`）。ss も確かめ、hve が作業パケットに切った（hve `2f415d3`・`7a5fe5a`）。**hve が実機に入れたと知らせるまで、この名前で実装しない・今の昇降部で上昇させない**（hve の指示） |

| ss-system | ss [DetailedDesign-locate.md](../../../../ss-system/docs/plan/detailed/DetailedDesign-locate.md)（口の振る舞い）と ss [DetailedDesign-names.md](../../../../ss-system/docs/plan/detailed/DetailedDesign-names.md) §0・§3（名前）。アクション・後片付けの完了・状態の 3 つ。型は ss の `ss_ws/src/ss_msgs` を読み取り専用で取り込み、版は状態の `interface_version` で照合する | **2026-11-05 本システムが確かめ、ss が記録した**（ss `9cd9764`）。ss の後片付けの上限は暫定 30 s（結果を返してから数える）。**型 `ss_msgs` は ss の `main` に入った**（ss `cf23438`。2026-11-05。2026-11-11 に ss の名前辞書と欄まで一致することを確かめた）。**2026-11-16 に版 `"2"` を確かめた**（ss `8760b4e`。理由 `ceiling_unknown`・`camera_pose_unknown`、結果の `cleanup_limit_s`、後片付けの上限が固定でなくなる。本システムの扱いは [-auto.md](DetailedDesign-auto.md) §2.4）。**ss の実装と型は版 `"2"` になった**（ss `98bd053`。2026-11-16。結果の `float32 cleanup_limit_s`・`INTERFACE_VERSION = "2"` を ss の `main` で確かめた。相手は偽の hve）。**ss の型は版 `"3"` になった**（ss `fa2593c`。2026-11-18。`PanelTop` の最後に `bool depth_measured`・`INTERFACE_VERSION = "3"` を ss の `main` で確かめた。ほかの型は版 2 から変わらない。扱いは [Spec-auto.md](../spec/Spec-auto.md) §3）。**本物の口（`WP-AUTO-06`）は ss `fa2593c` 以降の `ss_msgs` を取り込んで作り、それより前の版との両対応はしない。**ss の補足: 向きが読めないまま依頼を受けたときは何も動かさず `camera_pose_unknown`・`cleanup_limit_s` 0・`lift_restored: false` で返る。上昇中にカメラモジュールが再起動しても `camera_pose_unknown` で終わる（本システムは `lift_restored` を判断に使わないので影響なし） |

**名前は写さない**（写しは先方が直ったときに古いまま残る）。hve の名前で本物の口（WP-AUTO-05）を作るのは、hve が実機に入れたと知らせてから。それまで [-auto.md](DetailedDesign-auto.md) §1.3 の昇降機の口は抽象のまま（偽物で試験する）。

## 2. パッケージ・ノード・Python の名前

| パッケージ | 中身 |
| --- | --- |
| `fk_msgs` | 本システムの型（§4） |
| `fk_auto` | 自律測定の移動。モジュール `fk_auto.core`（純関数）・`fk_auto.ports`（口）・`fk_auto.runner`（状態機械）。ノード **`auto_runner`** |
| `fk_sim` | 試験用。ノード **`fake_th`**（th の約束どおりに振る舞う偽の th）。**案**: ノード **`auto_runner_sim`**（`auto_runner` に偽の昇降機・偽の ss・測定機構なしの口を渡して起こす。画面を通して動かす試験と手で試す用。本番の起動には入れない。[-web.md](DetailedDesign-web.md) §1.4） |
| `fk_web` | 本システムの画面（React・Vite。[-web.md](DetailedDesign-web.md)。ROS 2 のパッケージではなく、ビルドした静的ファイルを `fk_robot` から配信する） |
| `fk_bringup` | launch と設定（`params.yaml`） |

| Python の名前 | 意味 |
| --- | --- |
| `Snapshot` | 状態機械が core に渡す「いまの様子」（th・昇降機・ss・測定機構の口から集めたもの） |
| `ThPort`・`LiftPort`・`SsPort`・`ArmPort` | 口（[-auto.md](DetailedDesign-auto.md) §1.3） |
| `FakeTh`・`FakeLift`・`FakeSs`・`NoMechanism` | 偽の口（ROS 2 なしの試験用）。`NoMechanism` は最初の版の測定機構の口（測定機構なし） |
| `Runner` | 状態機械（`fk_auto.runner`。ROS なし）。**th への指示と昇降機への命令は `Runner` の中の 1 つの送り口だけが出し、送るたびに `gate` を通す**（昇降機を下げ続ける間も 1 回ごと。2026-11-11） |
| `ThModel` | th の振る舞いの ROS なしのモデル（th Spec-modes.md `SM-3.1.2-120`〜`-142`・th DetailedDesign-measure.md §3.1・§3.2）。**`FakeTh` と `FakeThNode` が同じものを使う**（偽物どうしで th の振る舞いがずれないように。2026-11-11） |
| `FakeThNode` | ノード `fake_th` のクラス（`fk_sim.fake_th`）。WP-AUTO-01 では `FakeTh` と名付けていたが、偽の口とぶつかるので改める（2026-11-11） |
| `PanelWorker` | 自律測定の盤前の作業（5 点測定）の状態機械（`fk_auto.panel_work`。ROS なし。`ArmPort` を実装する。2026-12-09。[-panel.md](DetailedDesign-panel.md)）。純関数は `panel_points`・`point_stand`・`panel_raise_mm`（`fk_auto.core`） |
| `RosSsPort` | ss の口の ROS 2 の実装（`fk_auto.ros_ss`。2026-11-18 WP-AUTO-06。[-auto.md](DetailedDesign-auto.md) §2.5） |
| `SS_INTERFACE_VERSION` | 取り込んだ ss の型の版（`"6"`）。`/ss/locate/status` の版と比べる。`fk_ws/ss_ref` を進めるときに一緒に見直す |
| `FakeSsNode` | ノード `fake_ss` のクラス（`fk_sim.fake_ss`。ss の口を ROS 2 で真似る。振る舞いは `fk_auto.fakes.FakeSs`） |
| `RosThPort` | th の口の ROS 2 の実装（`fk_auto.auto_runner` に置く。rclpy を使うので `ports.py` に置かない。2026-11-11） |
| `to_map`・`front_edge`・`is_confident`・`group_rows`・`order_panels`・`stand_pose`・`stand_blocked`・`ss_result_valid`・`can_run`・`classify_skip`・`classify_halt`・`gate`・`drive_watch` | 純関数（[-auto.md](DetailedDesign-auto.md) §3・§4） |
| `CMD_LIFT_LOWER`（`"lift.lower"`）・`CMD_SS_REQUEST`（`"ss.request"`） | `gate` に渡す「昇降機を下げる」「ss への依頼」（`fk_auto.core` の定数。外へは出さない。2026-11-11 WP-AUTO-02） |
| `TH_INTERFACE_VERSION` | 取り込んだ th の型の版（`"1"`。th [DetailedDesign-measure.md](../../../../th-system/docs/plan/detailed/DetailedDesign-measure.md) §1.2）。生存確認に載せ、`/measure/status` の版と比べる。**`fk_ws/th_ref`（§7）を進めるときに一緒に見直す**（2026-11-11） |

外に出る文字列（段・理由・指示・パラメータ・トピック・型の欄）はこの文書にあるものだけを使う。**Python の中だけの名前（関数の引数・dataclass の欄・内部の列挙・試験の名前）は実装者が決めてよい**（2026-11-11）。パラメータを dataclass で受けるときは、欄の名前を §5 の名前に揃える。

## 3. トピック・サービス（本システム側）

| 名前 | 種別・型 | 向き | QoS・頻度 |
| --- | --- | --- | --- |
| `/fk/auto/command` | サービス `fk_msgs/AutoCommand` | 画面 → `auto_runner` | 操作のたび |
| `/fk/auto/state` | トピック `fk_msgs/AutoState` | `auto_runner` → 画面 | reliable・transient_local・depth 1。`state_period_ms` ごと＋変化時 |
| `/fk/auto/layout` | トピック `fk_msgs/Layout` | `auto_runner` → 画面 | reliable・transient_local・depth 1。変化時 |
| `/fk/auto/results` | トピック `fk_msgs/PanelResults` | `auto_runner` → 画面 | reliable・transient_local・depth 1。変化時 |

th 側の名前（`/measure/*`・`/map`・`/ui/active_screen`・`/safety/estop_ui` ほか）は §1 の th の文書のとおり。

## 4. 型・指示・段・理由（`fk_msgs`）

### 4.1 型

| 型 | 中身 |
| --- | --- |
| `AutoCommand.srv` | `string command` / `string[] panel_ids`（`auto.start` だけ）/ `bool arm_confirmed`（`auto.finish` だけ。画面で腕の確認が済んだ）→ `bool accepted` / `string reject_reason` |
| `AutoState.msg` | `std_msgs/Header header` / `string phase` / `string panel_id`（いま向かっている・作業中の盤）/ `string[] queue`（残りの順）/ **2026-11-23**: `string side`（いまの訪問の側。`front` / `back`。訪問が無ければ空）/ `string[] queue_side`（`queue` と同じ並びの側。[-auto.md](DetailedDesign-auto.md) §2.6）/ `string halt_reason` / `string gate_reason`（関門で止めている理由。無ければ空）/ `bool lift_at_bottom` / `bool lift_readable` / `bool arm_stowed` / `bool mechanism_attached` / `bool reentry_required` / `string th_mode` / `string th_state` / `string th_reject_reason`（th が最後に指示を拒否した理由。th の理由キーのまま。無ければ空。2026-11-11 に足した。**th の `/measure/command` が見えない・応答が得られないときは、本システムが `th_unreachable` を入れる**）/ **案**: `bool goal_valid` / `float64 goal_x` / `float64 goal_y` / `float64 goal_yaw`（いま向かっている立ち位置。`meas.goal` に出したもの。map フレーム。向かっていなければ `goal_valid` が false。画面の配置図に出す。2026-11-12 [-web.md](DetailedDesign-web.md) §8。**型に入れたら dg-system へ知らせる**〈dg は観客向けの表示でいまは th の `measure_goal` から取り、入れば読む。2026-12-09 dg と約束〉） |
| `Panel.msg` | `string panel_id` / `float64 x` / `float64 y`（天面の中心。map フレーム [m]）/ `float64 front_yaw`（正面の向き。盤から外向き [rad]）/ `float32 width_m` / `float32 depth_m` / `float32 top_height_m` / `float32 pos_std_m` / `float32 yaw_std_deg` / `int32 lugs`（ss の確からしさ。使った吊り金具の数。ss の名前に揃えた）/ `bool confident`（しきい値を満たすか）/ `bool ss_front_known`（ss が「正面が分かっている」と返した）/ `float64 ss_front_yaw`（そのときの ss の正面の向き。参考）/ `bool front_doubt`（ss の正面と、機体に向いていた辺が違う）/ `string row_id` / `bool depth_measured`（奥行きを測れた。2026-11-18。[-auto.md](DetailedDesign-auto.md) §2.5） |
| `Layout.msg` | `std_msgs/Header header` / `string map_instance_id` / `Panel[] panels` / `float32[] unseen_from_rad` / `float32[] unseen_to_rad`（見ていない方向。map フレーム。ss が返す「実際に見た方位角の範囲」の残り）/ `string survey_reason`（配置図が空・途中で終わった理由。ss が返した終わり方（ss names §3 の `reason`。`completed` のときは空）のまま。結果が来ない・使える結果が得られないときは `ss_failed`。2026-11-11 に足した。ss が依頼を断ったときは `ss_rejected`（2026-11-18））/ **案**: `float64 survey_x` / `float64 survey_y`（全周を ss に依頼した時点の機体の位置。map フレーム。見ていない方向の扇の中心。2026-11-12 [-web.md](DetailedDesign-web.md) §8） |
| `PanelResult.msg` | `string panel_id` / `string result`（`DONE` / `SKIPPED`）/ `string reason` / **2026-11-23**: `string side`（`front` / `back`。訪問の側。[-auto.md](DetailedDesign-auto.md) §2.6。背面側が `SKIPPED` なら奥の 2 隅は「届かず」） |
| `PanelResults.msg` | `std_msgs/Header header` / `PanelResult[] results` |

### 4.2 指示（`auto.*`。画面 → `auto_runner`）

| 指示 | 意味 | 受ける段 |
| --- | --- | --- |
| `auto.begin` | 画面が開いた（配置図を作り始める） | `IDLE`（th が `AUTO_MEASURE` のとき） |
| `auto.start` | 選んだ盤で開始 | `SELECT`・`FINISH` |
| `auto.stop` | 停止（→ `meas.stop`） | 走っている間 |
| `auto.run` | 走行（→ `can_run` を通れば `meas.start`） | `PAUSED` |
| `auto.abort` | 中止 | `GOAL`・`RECHECK`・`AT_PANEL`・`PAUSED` |
| `auto.rescan` | もう一度探す | `SELECT`・`FINISH`（指示待ちで腕が格納位置） |
| `auto.finish` | 終了（→ `meas.finish`） | いつでも |

| `reject_reason` | 意味 |
| --- | --- |
| `phase_not_accepting` | いまの段では受けない |
| `lift_not_bottom`・`arm_not_stowed`・`ss_busy`・`state_unreadable`・`reentry_required`・`version_mismatch` | 関門が通さない（[-auto.md](DetailedDesign-auto.md) §4.1） |
| `arm_not_confirmed` | 腕が格納位置にないのに `arm_confirmed` が無い |
| `bad_argument` | 盤が空・知らない盤 |

### 4.3 段と理由

| 種類 | 名前 |
| --- | --- |
| 段（`phase`） | `IDLE` / `PREPARE` / `SURVEY` / `SELECT` / `LOWER` / `GOAL` / `RECHECK` / `AT_PANEL` / `FINISH` / `PAUSED` / `REENTRY` / `HALTED` |
| 飛ばす理由（`PanelResult.reason`） | `no_path`（経路の再計算をしても解けない）/ `stand_blocked`（正面側の床が塞がっていて立てない）/ ~~`stand_mismatch`~~（2026-11-23 WP-AUTO-08 で外した）/ `top_not_found`（天面が見つからない）/ `arm_space_blocked`（腕が振れる範囲が左右とも塞がっている。測定機構の口が返す）/ `no_mechanism`（測定機構が付いていない）/ `ss_failed`（ss の結果が時間内に来ない・使える結果が得られない）/ `camera_too_low`（ss が撮る高さまでカメラを上げられない。天井が近い・上端）/ `ceiling_unknown`（ss が天井までの距離が分からず上がれない。2026-11-16。ss の版 2 で `camera_too_low` から分かれた） |
| 関門と見張りの理由（`AutoState.gate_reason`。`AutoCommand` の `reject_reason` にも使う） | §4.2 の `lift_not_bottom`・`arm_not_stowed`・`ss_busy`・`state_unreadable`（th の様子・昇降機の高さ・腕の状態・ss の状態のどれかが読めない）・`reentry_required`・`version_mismatch` に加えて、**2026-11-11 に足した**: `th_not_waiting`（ss への依頼で th が `WAIT` でない）/ `arm_link_lost`（測定機構があるのに腕の制御器と通信できない。止める理由と同じキー）/ `not_listed`（関門の表に無い指示。[-auto.md](DetailedDesign-auto.md) §4.1）/ `lift_drift`（走っている間に昇降機が下端から `lift_drift_stop_mm` 以上離れた。見張り §4.2）/ **2026-11-16 に足した**: `camera_pose_unknown`（盤前の認識し直しで ss が「カメラの向きが分からない」を返して一時停止している。ss の理由と同じキー。[-auto.md](DetailedDesign-auto.md) §2.4） |
| 止める理由（`halt_reason`） | `arm_stuck`（腕が出たまま動けない）/ `lift_not_lowered`（昇降機を下げられない）/ `state_unreadable`（昇降機の高さか腕の状態が読めない）/ `ss_cleanup_timeout`（ss の後片付けの完了が来ない）/ `ss_link_lost`（ss と通信できない）/ `arm_link_lost`（腕が出ている間に腕の制御器と通信できない） |

### 4.4 配置図の ID（2026-11-11）

| 名前 | 形 |
| --- | --- |
| `command_id`（th への指示） | **`auto_runner` の起動ごとに変わる接頭辞 ＋ `-c` ＋ 通し番号**（例 `k3f9a2-c12`。接頭辞は起動時刻のミリ秒を 36 進にしたもの）。th は終わった id も th が動いている間は覚えていて重複を `bad_argument` で拒否するため（2026-11-24。[-auto.md](DetailedDesign-auto.md) §2.7） |
| `panel_id` | `P` ＋ 3 桁の通し番号（`P001`）。**`auto_runner` が起きている間は使い回さない**（探し直し・入り直しで配置図を作り直しても、前の結果の盤と混ざらない）。盤前で認識し直して位置を直しても同じ盤は同じ ID |
| `row_id` | `R` ＋ 通し番号（`R1`）。配置図を作るたびに振り直す |

## 5. パラメータ（`fk_bringup` の `params.yaml`。`auto_runner`）

| 名前 | 単位 | 値 | 出どころ |
| --- | --- | --- | --- |
| `heartbeat_period_ms` | ms | 200 | 先方（th の生存確認 5 Hz。th DetailedDesign-measure.md §3.4） |
| `runner_stall_ms` | ms | 500 | 暫定（状態機械がこれより長く回らなければ生存確認を止める） |
| `runner_period_ms` | ms | 100 | 暫定（状態機械を回すタイマーの周期。`runner_stall_ms` より十分短く。2026-11-11 に足した） |
| `estimate_timeout_s` | s | 10.0 | 暫定（盤前の作り直しの計算を待つ上限。過ぎたらその訪問を `top_not_found`。2026-12-03 足した。WP-AUTO-28） |
| `diag_dir` | — | "" | 暫定（調べ物の記録を書くフォルダ。空なら書かない。sim の調べ物用。2026-12-03。WP-AUTO-29） |
| `diag_map` | — | false | 暫定（調べ物の記録に、作り直しごとの `/map` の写しも書くか。2026-12-03。WP-AUTO-29） |
| `state_period_ms` | ms | 500 | 暫定 |
| `th_status_stale_ms` | ms | 500 | 暫定（th の状態は 10 Hz。これより古ければ th の様子が読めないとみなし、動く指示を出さない） |
| `lift_state_stale_ms` | ms | 500 | 暫定（昇降部の配信は 100 ms（hve の仮値）。その 5 回分。hve も足りると確かめた）。これより古い値は使わず、昇降部へ何も送らない |
| `lift_reconnect_ms` | ms | 3000 | 暫定（昇降部の `state` がこれだけ届かなければ繋ぎ直す。`lift_state_stale_ms` より短くしない。無線は 0.4〜1 秒止まることがあり、古いだけで繋ぎ直すと繋ぎ直しを繰り返す（hve のカメラモジュールで約 40 分に 507 回）。hve protocol-modules §3.2 の勧め。2026-12-11 fk のユーザー決定） |
| `lift_cmd_period_ms` | ms | 100 | 先方（hve の勧め。昇降部は 600 ms 命令が途切れると止まる） |
| `lift_host` | — | `hve-lift.local` | 先方（hve の mDNS の名前）。引けなければ IP を設定で与える（直書きしない） |
| `lift_port` | — | 80 | 先方（hve の昇降部の HTTP・WebSocket のポート。シミュレーションの偽物は 18080）。2026-11-24 ユーザー決定 |
| `lift_lower_speed_mmps` | mm/s | 100 | 暫定（2026-11-24 ユーザー決定。昇降部の設定の下降の初期値と同じ。昇降部は設定の範囲に丸めない） |
| `mechanism_bypass` | — | `true` | デモ特例 `W-1`（2026-11-14 ユーザー決定。測定機構を搭載するまで既定でバイパス。[-auto.md](DetailedDesign-auto.md) §2.3） |
| `lift_drift_stop_mm` | mm | 50 | 暫定（[Spec-auto.md](../spec/Spec-auto.md) §4・`FK-V5`） |
| `no_lower_move_max_m` | m | 0 | 暫定（`FK-V5`。毎回下げる） |
| `lift_lower_timeout_s` | s | 60 | 暫定（下端まで下げきるのを待つ上限。超えたら `lift_not_lowered`） |
| `stand_distance_min_m` | m | 0.389 | 先方（th Spec-measure §4.4。盤面から機体の中心まで） |
| `stand_margin_m` | m | 0.5 | `FK-V7`（2026-11-25 ユーザー決定。面から機体の中心まで 0.389＋0.5＝0.889 m 以上） |
| `arm_reach_m` | m | 1.76 | 先方（[Spec.md](../spec/Spec.md) §1.3。腕を起こしたとき機体の中心から測定器まで。2026-11-14 ユーザー決定）。`needs_back`。2026-11-23 |
| `front_approach_min_m` | m | 0.58 | 先方（[Spec-auto.md](../spec/Spec-auto.md) §1。前後の並進で寄れる盤面から機体の中心までの距離。th の障害物の停止。実機では未確認）。`needs_back`。2026-11-23 |
| `corner_inset_m` | m | 0.15 | [Spec.md](../spec/Spec.md) §1.3（四隅は天面の隅から内側 150 mm を狙う。2026-12-28 に 0.10 から改めた。`WP-PANEL-17`）。`needs_back`。2026-11-23 |
| `panel_depth_max_m` | m | 2.04 | 先方（[Spec-auto.md](../spec/Spec-auto.md) §3。背中合わせの盤の奥行きは 1400〜2040 mm になりうる）。奥行きが分からない盤の背面側の立ち位置・`match_back`・`merge_back`。2026-11-23 |
| `reroute_max` | 回 | 3 | 暫定（仕様は「何回か」） |
| `skip_retry_moved_m` | m | 0.1 | 暫定（2026-12-14。[-auto.md](DetailedDesign-auto.md) §2.11。`top_not_found` で飛ばした盤は、中心がこれだけ動いていれば試し直す。`WP-AUTO-45`） |
| `skip_retry_yaw_deg` | 度 | 10 | 暫定（2026-12-14。同上。正面の向きがこれだけ変わっていれば試し直す） |
| `blocked_wait_s` | s | 5 | 暫定（`BLOCKED` がこれだけ続いたら経路の再計算を出す） |
| `progress_min_m` | m | 0.3 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10「止まっては進む」。`BLOCKED` の間にこれだけ進んでいれば経路の再計算の回数を 0 に戻す） |
| `look_wait_s` | s | 8 | 暫定（2026-12-03。[-auto.md](DetailedDesign-auto.md) §2.10「見回し」。`path_unknown` がこれだけ続き進んでいなければ見回す） |
| `look_turn_deg` | ° | 30 | 暫定（同。見回しで回る角度。死角はそれぞれ 15° ほどの幅） |
| `look_max` | 回 | 2 | 暫定（同。1 つの目的地につき見回す回数の上限） |
| `ss_result_timeout_s` | s | 300 | 暫定（ss へ制限時間として渡す。ss は過ぎたら「時間切れ」で後片付けして返す） |
| `ss_status_stale_ms` | ms | 1000 | 先方（ss の勧め。ss の状態は 200 ms ごと。その 5 回分。届かなければ `ss_link_lost`） |
| `ss_pos_std_max_m` | m | 0.15 | 暫定（盤を「確か」とみなす位置の標準偏差の上限。ss の配置図向けの精度の目標 ±15 cm に揃えた） |
| `ss_yaw_std_max_deg` | ° | 5 | 暫定（同じく向き。ss の目標 ±5° に揃えた） |
| `ss_cleanup_timeout_s` | s | 210 | 暫定（**結果が届かないまま**後片付けの完了を待つときの上限。結果の `cleanup_limit_s` が有限でない・負のときもこれ。超えたら `ss_cleanup_timeout`。2026-11-16 までは、いつもこの固定値（60 s）で待っていた。**ss の `cleanup_limit_s` の最大（暫定 200 s。ss が切り詰めて保証する。ss `32e7789`）＋ `ss_cleanup_margin_s`**。ss が最大を見直したら合わせる） |
| `ss_cleanup_margin_s` | s | 10 | 暫定（2026-11-16。結果が届いたあとは、結果を受けてから「結果の `cleanup_limit_s` ＋ これ」だけ後片付けの完了を待つ。超えたら `ss_cleanup_timeout`） |
| `ss_max_distance_m` | m | 0 | 先方（0 は ss の既定 5.0 m。ss DetailedDesign-locate.md §1）。全周・盤前とも。2026-11-11 に足した |
| `recheck_match_max_m` | m | 0.3 | 暫定（盤前で認識し直したとき、配置図の盤の中心からこの距離以内で最も近い矩形をその盤とみなす。無ければ見つからない（`top_not_found`）。ss の配置図向けの精度 ±15 cm の 2 倍。隣の盤を取り違えないため。2026-11-11 に足した） |
| `recheck_span_rad` | rad | 3.1416 | 暫定（盤前で認識し直すときに ss へ渡す方向の幅 π。機体の前の半分で、開始は −π/2。盤前では盤は真正面にある。2026-11-11 に足した） |
| `ss_retry_max` | 回 | 2 | 暫定（ss の結果が使えないとき依頼し直す上限） |
| `ss_pose_tol_m` | m | 0.02 | 暫定（ss の依頼の間に機体が動いていないとみなす差） |
| `ss_pose_tol_rad` | rad | 0.02 | 暫定（同上） |
| `row_yaw_tol_rad` | rad | 0.17 | 暫定（約 10°。同じ列とみなす正面の向きの差） |
| `lug_layout` | — | `false` | 2026-12-02（[-auto.md](DetailedDesign-auto.md) §2.9。`true` で ss の金具から盤を推定する。ss が金具を返す版が入ったら既定を `true` にし、この設定ごと消す） |
| `lug_conf_min` | — | 0.5 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた） |
| `lug_merge_m` | m | 0.5 | 2026-12-14 改める（`WP-AUTO-44`。[-auto.md](DetailedDesign-auto.md) §2.9。同じ金具の候補にする丸い範囲。以前は 0.08 で同じ金具かどうかを決めていたが、決めるのは `lug_merge_chi2` に移した。距離の方向の誤差は 2 倍の誤差で 30 cm 近くになるため広げた） |
| `lug_merge_always_m` | m | 0.02 | 2026-12-13（[-auto.md](DetailedDesign-auto.md) §2.9 の「まとめ方」。`WP-AUTO-40`。sim で同じ金具の位置の差は 12 mm 以内、継ぎ目の 2 個は 35 mm 以上だった） |
| `lug_merge_yaw_k` | — | 2.0 | 2026-12-13 ユーザー決定（[-auto.md](DetailedDesign-auto.md) §2.9 の「まとめ方」。`WP-AUTO-41`。向きの差をこの倍数 × hypot(2 つのばらつき) と比べる。`lug_merge_yaw_deg`・`lug_merge_yaw_std_max_deg` はこれで使わなくなる） |
| `lug_merge_chi2` | — | 9.0 | 2026-12-14（`WP-AUTO-44`。[-auto.md](DetailedDesign-auto.md) §2.9 の「まとめ方」。マハラノビス距離の 2 乗の上限〈3σ〉） |
| `lug_cov_floor_m` | m | 0.015 | 2026-12-14（`WP-AUTO-44`。同。比べるときに台帳の共分散の各軸に足す σ。無いと誤差なしの sim で同じ金具が 17 組に分かれた） |
| `lug_sigma0_m` | m | 0.01 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。金具の位置の重みの σ の距離によらない分。sim で近くの誤差が約 1 cm） |
| `lug_sigma_k` | 1/m | 0.012 | 2026-12-14 改める（`WP-AUTO-44`。[-auto.md](DetailedDesign-auto.md) §2.9 の「重み」。距離の方向の σ の d² の係数。sim に見下ろしの角 0.5°・昇降機 20 mm の誤差を入れたとき、距離の方向の誤差は 3 m で中央値 6 cm・4 m で 12 cm だった。以前は向きを分けない σ で 0.001） |
| `lug_sigma_bearing0_m` | m | 0.005 | 2026-12-14（`WP-AUTO-44`。同。方位の方向の σ の距離によらない分） |
| `lug_sigma_bearing_k` | — | 0.006 | 2026-12-14（`WP-AUTO-44`。同。方位の方向の σ の d の係数。同じ誤差で方位の方向の誤差は 1〜4 m で中央値 1〜2 cm だった） |
| `lug_line_tol_m` | m | 0.05 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。金具の線からの外れ） |
| `lug_line_gap_max_m` | m | 2.0 | 暫定（2026-12-03。[-auto.md](DetailedDesign-auto.md) §2.9 段 1。線に沿って隣り合う金具の間がこれを超えたら線を切る。列の金具の間は 1.5 m ほどまで） |
| `lug_face_support_min` | 割合 | 0.6 | 暫定（2026-12-03。[-auto.md](DetailedDesign-auto.md) §2.9 段 1。線の金具のうち、外向きに `lug_face_max_m` 以内に塞がったマスがあるものの割合の下限） |
| `lug_face_max_m` | m | 0.3 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。外向きを地図で確かめる距離） |
| `lug_pair_min_m` | m | 0.3 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。1 面の金具の対の間隔の下限） |
| `lug_pair_max_m` | m | 1.4 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。幅 1.5 m までの盤。ss の大きな盤と揃える） |
| `lug_between_max_m` | m | 0.4 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。隣の盤の金具との隙間の上限） |
| `lug_match_along_m` | m | 0.1 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。手前と奥の金具を同じ盤とみなす、列に沿った位置の差） |
| `lug_match_width_m` | m | 0.1 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。手前と奥の対の間隔の差） |
| `lug_front_inset_m` | m | 0.135 | 2026-12-13 ユーザー（金具の座の中心は盤の前面〈背面〉から 135 mm。[-auto.md](DetailedDesign-auto.md) §2.9 段 4・段 5。それまでは前と横を 1 つの値 0.1 で兼ねていた） |
| `lug_side_inset_m` | m | 0.025 | 2026-12-13 ユーザー（金具の座の中心は隣の盤〈盤の横の縁〉から 25 mm。§2.9 段 4 の幅） |
| `top_height_default_m` | m | 2.35 | 2026-12-31 ユーザー決定（それまでコードに直に書いていた値を設定に出した。天面の高さ。金具の高さが読めない盤と、ss への依頼〈口の版 6〉に使う。**0 より大きく 2.9 以下**。外れていれば起動しない: 低い値だと腕を上げる高さが足りなくなり、ss は 2.9 m を超える依頼を拒否するため） |
| `lug_inside_check_m` | m | 0.2 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。盤でない物を除くとき、対の内側の地図を見る距離） |
| `lug_ring_above_top_m` | m | 0.04 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。リングの中心の天面からの高さ） |
| `panel_depth_min_m` | m | 0.5 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.9。現場を再現した sim の値を丸めて置いた。手前と奥の金具の線の距離の下限） |
| `explore_cluster_m` | m | 0.5 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。境のマスをまとめる距離） |
| `explore_clear_m` | m | 0.95 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。候補のまわりに塞がったマスが無い距離。th の発進前の確認の距離 0.689 m ＋ sim の th の到着の許容差 0.25 m。0.89 → 0.72 → 0.95 と改めた。0.72 だと盤の間の中に止まって th が発進を断った） |
| `explore_known_m` | m | 0.5 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。立ち位置からこの距離以内に空きのマスがあれば地図の中とみなす） |
| `explore_view_step_m` | m | 0.5 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。見通しの候補を拾う格子） |
| `explore_view_range_m` | m | 6.0 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。見通しで数える距離。th の LiDAR の地図に写る距離ほど） |
| `explore_view_rays` | 本 | 72 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。見通しで数える光線の数） |
| `explore_view_min_cells` | マス | 40 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。見通しの候補にする、見える分からないマスの数の下限） |
| `explore_view_sep_m` | m | 1.5 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。見通しの候補どうしの間隔の下限） |
| `explore_row_front_m` | m | 1.0 | 暫定（2026-12-09。[-auto.md](DetailedDesign-auto.md) §2.10。列の端の見通しの点を、端の盤の正面の面から正面の向きにどれだけ離すか） |
| `explore_row_end_m` | m | 0.6 | 暫定（2026-12-09。同。列の端から最初の点までの、列に沿った距離） |
| `explore_row_step_m` | m | 0.5 | 暫定（2026-12-09。同。列の端の先に並べる点の間隔） |
| `explore_row_range_m` | m | 3.0 | 暫定（2026-12-09。同。列の端から最も遠い点までの、列に沿った距離の上限） |
| `panel_raise_margin_mm` | mm | 40.0 | spec（仮）（2026-12-13 に 200 から。昇降機の上端 845 mm に収める。2026-12-09。[-panel.md](DetailedDesign-panel.md) §3。「十分に上げる」の余裕） |
| `panel_cover_height_mm` | mm | 150.0 | spec（2026-12-09。[-panel.md](DetailedDesign-panel.md) §3。排気口のカバーの高さ） |
| `arm_bottom_at_lift_bottom_mm` | mm | 1700.0 | 暫定（腕の取り付けが未定。実機で決める）（2026-12-09。[-panel.md](DetailedDesign-panel.md) §3。昇降機が下端にあるときの、起こした腕の下端の床からの高さ） |
| `panel_align_tol_m` | m | 0.03 | 暫定（2026-12-09。[-panel.md](DetailedDesign-panel.md) §2.1。中心線からのずれをこれ以下なら直さない） |
| `panel_move_tol_m` | m | 0.02 | 暫定（2026-12-09。[-panel.md](DetailedDesign-panel.md) §2.2。並進の残りをこれ以下なら出し直さない） |
| `panel_move_retry_max` | 回 | 2 | 暫定（2026-12-09。[-panel.md](DetailedDesign-panel.md) §2.2。並進の残りを出し直す回数） |
| `panel_cover_step_m` | m | 0.05 | 暫定（`FK-V6`）（2026-12-09。[-panel.md](DetailedDesign-panel.md) §2.1。排気口のカバーで一度に下げる量） |
| `panel_cover_back_max_m` | m | 0.30 | 暫定（`FK-V6`）（2026-12-09。[-panel.md](DetailedDesign-panel.md) §2.1。1 点で下げてよい合計） |
| `panel_reaim_max` | 回 | 3 | 暫定（2026-12-09。[-panel.md](DetailedDesign-panel.md) §2.3 の `AIM`。1 点で向き直しの段へ戻ってよい回数） |
| `explore_min_move_m` | m | 0.5 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。今の位置からこれより近い候補は使わない） |
| `explore_tried_m` | m | 0.5 | 暫定（2026-12-02。[-auto.md](DetailedDesign-auto.md) §2.10。試した候補からこの距離以内の候補は外す） |
| `explore_max_goals` | 回 | 12 | 暫定（2026-12-02 に 8。**2026-12-09 に 12**: 列の端の見通しの点〈最大 6 個〉と裏側の点が加わり、8 では境の候補まで届かなかった。[-auto.md](DetailedDesign-auto.md) §2.10。訪問ごとに出す中継の目的地の上限） |
| `row_gap_max_m` | m | 0.3 | 暫定（同じ列とみなす隣との隙間） |
| `footprint_half_m` | m | 0.275 | 先方（th の機体の外形 0.55 m 角の半分。th [DetailedDesign-measure.md](../../../../th-system/docs/plan/detailed/DetailedDesign-measure.md) §3.5）。`stand_blocked` が立ち位置に置く機体の形（正方形）。2026-11-11 に足した |
| `map_occupied_min` | — | 1 | 暫定（`/map` のマスの値がこれ以上なら塞がっているとみなす。slam_toolbox は 0・100・−1 しか出さないので、0 より大きければ塞がっている。−1（分からない）は塞がっていないとみなす（[-auto.md](DetailedDesign-auto.md) §3 `stand_blocked`）。2026-11-11 に足した） |

腕が振れる範囲の大きさは測定機構の側の値（[DetailedDesign.md](DetailedDesign.md) §2）。

### 5.1 偽の th（`fk_sim` の `fake_th`）

試験でだけ使う。th の約束（th [DetailedDesign-measure.md](../../../../th-system/docs/plan/detailed/DetailedDesign-measure.md)）どおりに振る舞うための値。2026-11-11 に足した。

| 名前 | 単位 | 既定 | 出どころ |
| --- | --- | --- | --- |
| `interface_version` | — | `"1"` | 先方（th の版）。試験で食い違いを作るときに変える |
| `measure_link_timeout_ms` | ms | 1000 | 暫定（th の名前に揃えた。th の値は実装時に決まる（th §3.4 の (b)）。決まったら揃える） |
| `status_period_ms` | ms | 100 | 先方（th の `/measure/status` は 10 Hz。th §2） |
| `nav_time_ms` | ms | 1000 | 暫定（目的地の指示を受けてから、走って向きを合わせ終えるまで。2026-11-11 に足した） |

## 6. コンテナ・ポート

| 名前 | 値 | 出どころ |
| --- | --- | --- |
| コンテナ | `fk_robot` | 2026-11-05 ユーザー承認（th の `th_robot` に揃えた） |
| `fk_rosbridge_port` | 9091 | 2026-11-05 ユーザー承認（th の 9090 と分ける。WP-AUTO-01 で th が使うポートと重ならないことを確かめる） |
| `fk_web_port` | 8091 | 2026-11-05 ユーザー承認（同上） |
| `th_rosbridge_port` | 9090 | 先方（th の rosbridge。th `th_bringup/launch/bringup.launch.py`）。画面がつなぐ（[-web.md](DetailedDesign-web.md) §1.1） |
| `th_web_port` | 5173 | 先方（th の画面。th `README.md`）。「終了」のあと移る先 |
| 画面の接続先の上書き（試験用） | URL の問い合わせ `fk_rosbridge_port`・`th_rosbridge_port`・`th_web_port`（値はポート番号）。無ければ上の値。ホストは `location.hostname` | 2026-11-12（[-web.md](DetailedDesign-web.md) §1.1・§7） |
| 画面の在席の申告 | `screen_id` は `S-60`、`client_id` は `fk-` ＋ 乱数 | 先方（th DetailedDesign-measure.md §4） |
| 試験用のポート（`sim.launch.py` の引数 `th_rosbridge_port`・`fk_rosbridge_port`・`web_port`） | 19090・19091・18091 | **案**・暫定（実機の 9090・9091・8091 と分ける。th の実機が同じ PC で動いていても混線しない） |
| ワークスペース | リポジトリの `fk_ws/`（`fk_ws/src/<パッケージ>`） | 2026-11-05 ユーザー承認（th の `th_ws/` に揃えた） |
| th の型と UDP プロファイル | `../th-system` の `th_ws/src/th_system_msgs` と `th_ws/scripts/vibe_measure/fastdds_udp.xml` を、**`fk_ws/th_ref` に書いたコミットから**取り出して使う（§7。写してコミットしない。th の作業ツリーの今のブランチに頼らない。2026-11-11） | th DetailedDesign-measure.md §1 |
| `ROS_DOMAIN_ID`（試験） | 78 | 暫定（2026-11-11。実機の 10 と、th の試験が使う 77 と分ける。th `CLAUDE.md` 2026-09-23） |

## 7. ファイル・ディレクトリ

**th-system の `th_ws/` の作りに揃える**（2026-11-11）。パスはリポジトリ直下から。

| パス | 中身 | git |
| --- | --- | --- |
| `fk_ws/Dockerfile` | `ros:humble-ros-base` が元。th の `th_ws/Dockerfile` に揃え、要るものだけ入れる | 入れる |
| `fk_ws/docker-compose.yml` | サービス・コンテナ `fk_robot`（`network_mode: host`・`ROS_DOMAIN_ID=10`・FastDDS は UDP だけ） | 入れる |
| `fk_ws/th_ref` | 取り込む th のコミット（全桁 1 行。いまは th `feat/era3-measure` の `a33dd9a`） | 入れる |
| `fk_ws/scripts/import_th.sh` | ホストで回す。`fk_ws/th_ref` のコミットから th の型と UDP プロファイルを `git archive` で取り出す（th の場所の既定は `../th-system`） | 入れる |
| `fk_ws/ss_ref` | 取り込む ss のコミット（全桁 1 行。いまは ss `main` の `19ae81e`。版 6）。2026-12-31 | 入れる |
| `fk_ws/scripts/import_ss.sh` | ホストで回す。`fk_ws/ss_ref` のコミットから ss の型を `git archive` で取り出す（ss の場所の既定は `../ss-system`、環境変数 `SS_REPO`） | 入れる |
| `fk_ws/src/ss_msgs/` | 取り込み先（ss の型） | **入れない**（`.gitignore`） |
| `fk_ws/ss_import/` | 取り出したコミット `ss_ref`（`fk_ws/ss_ref` と合っているかを `test.sh` が見る） | **入れない**（`.gitignore`） |
| `fk_ws/src/fk_auto/fk_auto/ros_ss.py` | `RosSsPort`（WP-AUTO-06） | 入れる |
| `fk_ws/src/fk_sim/fk_sim/fake_ss.py` | ノード `fake_ss`（クラス `FakeSsNode`。WP-AUTO-06） | 入れる |
| `fk_ws/src/th_system_msgs/` | 取り込み先（th の型） | **入れない**（`.gitignore`） |
| `fk_ws/th_import/` | 取り込み先: UDP プロファイル `fastdds_udp.xml` と、取り出したコミット `th_ref`（`fk_ws/th_ref` と合っているかを `test.sh` が見る） | **入れない**（`.gitignore`） |
| `fk_ws/scripts/test.sh` | コンテナの中で、取り込みが `th_ref` と合っているかの確認・`colcon build`・試験 | 入れる |
| `fk_ws/src/fk_msgs/` | §4.1 の型 | 入れる |
| `fk_ws/src/fk_auto/fk_auto/core.py` | 純関数と `Snapshot`（WP-AUTO-02） | 入れる |
| `fk_ws/src/fk_auto/fk_auto/auto_runner.py` | ノード `auto_runner`（と `RosThPort`） | 入れる |
| `fk_ws/src/fk_auto/fk_auto/runner.py` | 状態機械 `Runner`（ROS なし。WP-AUTO-03） | 入れる |
| `fk_ws/src/fk_auto/fk_auto/ports.py` | 口の抽象（`ThPort`・`LiftPort`・`SsPort`・`ArmPort`）と `NoMechanism`（ROS なし。WP-AUTO-03） | 入れる |
| `fk_ws/src/fk_auto/fk_auto/fakes.py` | `ThModel`・`FakeTh`・`FakeLift`・`FakeSs`（ROS なし。`fake_th` ノードも `ThModel` を使う。WP-AUTO-03） | 入れる |
| `fk_ws/src/fk_auto/test/` | 試験。`conftest.py` がホストの pytest から `fk_auto` を import できるようにする | 入れる |
| `fk_ws/src/fk_sim/fk_sim/fake_th.py` | ノード `fake_th`（クラス `FakeThNode`。振る舞いは `fk_auto.fakes.ThModel`） | 入れる |
| `fk_ws/src/fk_sim/test/` | `fake_th` を相手に ROS 2 で通す結合試験（コンテナの中で回す） | 入れる |
| `fk_ws/src/fk_bringup/config/params.yaml` | §5 の値（ノード名 `auto_runner` の下） | 入れる |
| `fk_ws/src/fk_bringup/launch/fk.launch.py` | 実機用の起動（`auto_runner`。**案**: 本システムの rosbridge（`fk_rosbridge_port`）・画面の配信（`fk_web_port`）も） | 入れる |
| `fk_ws/src/fk_web/` | **案**。画面（`package.json`・`vite.config.js`・`index.html`・`COLCON_IGNORE`・`src/`・`test/unit/`・`e2e/`）。ホストでビルドし、`dist/` をコンテナから配信する（[-web.md](DetailedDesign-web.md) §1.4）。`src/view/` は表示を決める純関数、`src/parts/` は描画、`src/ros/` は rosbridge のつなぎ、`src/i18n/` は文言（[-web.md](DetailedDesign-web.md) §1.3） | 入れる（`node_modules/`・`dist/` は入れない） |
| `fk_ws/th_import/web/` | **案**。取り込み先: th の画面の部品（[-web.md](DetailedDesign-web.md) §1.2 の表。`import_th.sh` が `th_ref` のコミットから取り出す）。`fk_web` は別名 `@th` で読む | **入れない**（`.gitignore`） |
| `fk_ws/src/fk_auto/fk_auto/witness.py` | お立会試験の仮の流れの状態機械 `WitnessRunner`（ROS なし。[-witness.md](DetailedDesign-witness.md)。2026-12-06） | 入れる |
| `fk_ws/src/fk_auto/fk_auto/ws_arm.py` | 腕の制御器の口の本物 `WsArmPort`（`/ws/pc`。2026-12-06） | 入れる |
| `fk_ws/src/fk_auto/fk_auto/witness_web/` | 仮の画面（`auto_runner` が `fk_web_port` で配信。2026-12-06。`fk_web` ができたら置き換える） | 入れる |
| `firmware/arm/` | **アームの制御器のファーム**（2026-12-04。PlatformIO。中身は [-arm.md](DetailedDesign-arm.md) §7。判定は `lib/arm_core/`、値の名前は `ARM_*`（同 §8）） | 入れる（`include/secrets.h` と `.pio/` は入れない） |
| `firmware/tipcam/` | **先端のカメラの試し撮りのファーム**（2026-12-31。PlatformIO。[-tipcam.md](DetailedDesign-tipcam.md)。判定は `lib/tipcam_core/`、値の名前は `TIPCAM_*`、env は `tipcam`・`native`。`include/secrets.h` と `.pio/` は入れない） | 入れる |
| `docs/plan/detailed/mockup/index.html` | 画面のモックアップ（見た目の正。th の CSS を `th_ref` のコミットから写してある。写しはここだけ） | 入れる |
| `fk_ws/src/fk_sim/launch/sim.launch.py` | **案**。試験用の起動（`auto_runner_sim`・`fake_th`・rosbridge 2 本・画面の配信を試験用のポートで。[-web.md](DetailedDesign-web.md) §1.4） | 入れる |
| 画面の試験の様子の差し込み | **案**。Playwright の試験で `window.__fkTestState` に様子を入れると、rosbridge につながずに描く（th の `__thTestState` と同じ形） | — |

## 8. シミュレーション環境（案。2026-11-22。[-sim.md](DetailedDesign-sim.md)）

**2026-11-22 ユーザーの続行承認で、`WP-SIM-01` の分（記述・生成器・試験）はこの名前で実装する。**残り（`sim_render`・compose・Dockerfile）は使う作業パケットで見直す。

| 名前 | 種類 | 意味 |
| --- | --- | --- |
| `fk_ws/src/fk_sim/scenes/<名前>.yaml` | ファイル | 広報版のシーンの記述（`visibility: public` だけ） |
| `visibility` | 記述の欄 | `public` ／ `site` |
| `fk_sim.scene` | Python のモジュール | 生成器（記述の読み込み・ワールド・正解）。Blender のバッチのスクリプトは `fk_ws/src/fk_sim/blender/build_scene.py` |
| `sim_out/scenes/<名前>/` | ディレクトリ（git に入れない） | 生成器の出力 `world.world`・`scene.glb`・`scene.json` |
| `sim_render` | ノード（`fk_sim`） | 描画サービス |
| `fk_ws/sim/docker-compose.yml` | ファイル | サービス `sim_th`・`sim_hve`・`sim_ss`・`sim_fk` |
| `fk_ws/sim/Dockerfile` | ファイル | `sim_hve` の像（Blender 4.2・pyrender・hve の偽物の依存） |
| `scene` | 起動の引数 | 記述のパス |
| `fk_ws/src/fk_sim/test_scene/` | ディレクトリ | 生成器の試験（ROS 2 なし。`fk_sim/test/conftest.py` が rclpy を読むので分ける）。`test.sh` も回す |
| `public_room` | 記述の名前 | 最初の広報版の記述（架空の部屋） |
| `fk_sim.render` | Python のモジュール | 描画の芯（機体の位置・昇降機の高さ・カメラの向き → 1280×720 の JPEG）。ROS 2 と hve の口を読まない（`WP-SIM-02`）。つなぐ部分（hve の観察・天井の差し込み・絵の URL・Gazebo の位置）は `sim_render` ノード（`WP-SIM-03`） |
| `sim_render` のパラメータ（`WP-SIM-03`。2026-11-22） | ROS 2 のパラメータ | `scene_dir`（生成器の出力）・`frame_port`（絵を渡す HTTP。18100）・`camera_host`（hve のカメラの偽物。`127.0.0.1:18000`）・`lift_host`（hve の昇降部の偽物。`127.0.0.1:18080`）・`pose_source`（`gazebo` ／ `fixed`）・`robot_entity`（Gazebo の機体の名前。`th_robot`＝th の `gazebo.launch.py` の `-entity`）・`fixed_x`・`fixed_y`・`fixed_yaw`（`fixed` のとき）・`ceiling_period_ms`（150。hve の求めは 200 以下）・`ceiling_sensor_offset_m`（天井の距離計の、カメラの高さからの差。0） |
| `/frame` | HTTP のパス | `sim_render` が絵を返す口（hve の `--frame-url` に渡す。`http://127.0.0.1:18100/frame`） |
| ポート（シミュレーション） | — | 昇降部の偽物 18080（hve `fake_lift_server.py` の既定）・カメラの偽物 18000（hve `使い方.md` §5.1）・映像 8080（hve の `params.toml` の `video_port`。カメラのソフトが取りに行く先で固定）・`frame_port` 18100 |
| `fk_ws/sim/th_sim_ref` | ファイル（`WP-SIM-04`） | シミュレーションで動かす th のコミット（全桁 1 行。いまは th `feat/era3-measure` の `fc4e2876`＝`gui` 引数が入ったもの）。型の取り込み `fk_ws/th_ref` とは別 |
| `fk_ws/sim/import_th_sim.sh` | ファイル | ホストで回す。`th_sim_ref` のコミットから th の `th_ws` を `git archive` で `fk_ws/sim/th_src/`（git に入れない）へ取り出す（th の作業ツリーに触れない） |
| `fk_ws/sim/sim_up.sh`・`sim_down.sh` | ファイル | 一式を起こす・止める（compose の `sim_th`・`sim_hve` と、ss の `scripts/ss.sh start`）。止めるのは自分が起こしたものだけ |
| `tools/sim_locate_check/` | ディレクトリ | 機体を置き直して ss に依頼し、結果を `scene.json` の正解と比べる道具 |
| `fk_ws/sim/hve_up.sh` | ファイル | `sim_hve` の中で hve の偽物 3 つ（昇降部・カメラ・映像）と `sim_render` を起こす（LF・BOM なし） |
| `SS_REPO` | 環境変数（既存） | 描画が ss の `geometry.camera_T`・`project` と `locator.yaml` を読む先（既定 `../ss-system`。写さない） |
| `BLENDER` | 環境変数 | 生成器が使う Blender の実行ファイル（無ければ `.glb` を作らず止まる） |
