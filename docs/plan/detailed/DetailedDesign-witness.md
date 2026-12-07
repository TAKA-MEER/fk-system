# 詳細設計 — ss が無い間のお立会試験の仮の流れ（本システムの側）

spec [Spec-arm.md](../spec/Spec-arm.md) §5 の実装。アームの制御器の側は [-arm.md](DetailedDesign-arm.md) §13。
**状態: 2026-12-06 初版。**ss-system の調整が終わるまでの仮（[EXCEPTION-LEDGER.md](../EXCEPTION-LEDGER.md) `W-2`）。コードの該当箇所に `WAIVER(demo): W-2` を置く。
th の名前と形は th [DetailedDesign-measure.md](../../../../th-system/docs/plan/detailed/DetailedDesign-measure.md)（作業ブランチ `feat/era3-measure`。停止命令 P2・旋回 P3・腕の範囲 P4 が入っている。**実機の th をこのブランチで動かすこと**）。昇降部の名前と形は hve [DetailedDesign-protocol-modules.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-protocol-modules.md)。

---

## 0. 結論

| 項目 | 決めたこと |
| --- | --- |
| 置き場 | **今のノード `auto_runner` の中**に、状態機械 `WitnessRunner`（`fk_auto.witness`。ROS なし）を足す。th の生存確認・th の口・昇降機の口（`fk` の接続は 1 本）を自律測定の `Runner` と共有する。**どちらか一方しか動かない**（§1.2） |
| 腕の制御器との口 | 新しい口 `ArmCtlPort`。本物 `WsArmPort` は `ws://fk-arm.local/ws/pc`（[-arm.md](DetailedDesign-arm.md) §13.1） |
| 昇降機 | 今の `WsLiftPort` に **`goto(target_mm)`** を足す（上げる操作はこの流れの中だけ。天井は昇降部がカメラモジュールの距離計で判定する。カメラモジュールが繋がっていなければ昇降部が `CEILING_STALE` で拒み、流れは止まる） |
| 画面 | **仮の画面**。`auto_runner` が標準ライブラリの HTTP で `fk_web_port`（8091）に配信する 1 枚のページ（§4）。本来の画面（`fk_web`。[-web.md](DetailedDesign-web.md)）ができたら置き換える |
| 関門 | th・昇降機・腕への指示は、自律測定と同じく純関数の関門（`fk_auto.core`）を通してから出す（§3） |
| 止まったとき | 止めて人を待つ。**自分から再開しない。**画面の「続ける」で人が再開する（§2.3） |

---

## 1. 構成

### 1.1 口

| 口 | 足すもの |
| --- | --- |
| th（`ThPort`） | **腕が振れる範囲の問い合わせ**: `check_clearance(request_id, sides, region)` を非同期で出し、結果を `poll_clearances()` で取り出す（サービス `/measure/check_arm_clearance`。th §3.5）。`send()` は今のまま（`meas.turn`・`meas.stop`・`meas.done`） |
| 昇降機（`LiftPort`） | `goto(target_mm)`（呼ばれている間、新しい `press` の `goto` を `lift_cmd_period_ms` ごとに送り続ける。`ceiling` は載せない）・`goto_status()`（`state.goto.status` と理由。`ARRIVED`／`NOT_ARRIVED`／`PREEMPTED`／`null`）・`LiftStatus` に**高さ** `height_mm` を足す（読めなければ `None`） |
| **腕の制御器（`ArmCtlPort`。新しい）** | 読む: 繋がっているか・状態の最後の値（`state`・`stowed`・`deployed`・`meas`・`meas_ready`・`equip`・`tip`・角度・止めた理由）と受けた時刻。出す: `goto("deploy"\|"stow")`・`measure(range_target_mm, lower_max_mm)`・`stop()`。`hello` と `ping`（200 ms）は口が自分で出す |

### 1.2 自律測定との住み分け

- `WitnessRunner` が動き出せるのは、th が `AT_PANEL` で `WORKING`、かつ `Runner` の段が `IDLE` のときだけ。`Runner` は今までどおり `AUTO_MEASURE` のときだけ動く（モードが違うので同時には動かない。念のため、`WitnessRunner` が `IDLE` でない間は `Runner` に自律測定を始めさせない）。
- 昇降機の口は 1 本を共有する（hve の `fk` の接続は 1 本）。

---

## 2. 状態機械（`fk_auto.witness.WitnessRunner`）

`step(now_ms)` で回し、口から集めた様子（`Snapshot` に腕の制御器の様子を足したもの）を関門に渡して、返った判断だけを口に流す（`Runner` と同じ作り）。

### 2.1 段

| 段 | すること | 次へ |
| --- | --- | --- |
| `IDLE` | 画面の「測定」を待つ。押されたら**始める前の確かめ**（§3 の「始める」） | 通れば着いたときの位置・向き（`yaw0`）・昇降機の高さ（`h0`）と画面の 3 つの値を覚えて `CLEAR_SIDE` |
| `CLEAR_SIDE` | 腕が振れる範囲を `LEFT`・`RIGHT` で問い合わせる（範囲は §5 の `witness_arm_region`） | `LEFT` が `CLEAR` なら左、でなければ `RIGHT` が `CLEAR` なら右。**両方とも `CLEAR` でなければ（`UNKNOWN` も）何も動かさず `IDLE` に戻り、画面に「腕を振る範囲が空いていません」**（`meas.done` は送らない。人が「停止を解く」） |
| `TURN_OUT` | `meas.turn`（§2.2） で `yaw0 ± 90°` へ | 向きが合ったら `LIFT_UP` |
| `LIFT_UP` | 昇降機を画面で決めた高さへ `goto` | `ARRIVED` で `CHECK_DEPLOY` |
| `CHECK_DEPLOY` | 直前の問い合わせ（`CURRENT`） | `CLEAR` で `DEPLOY`。でなければ止まる（§2.3） |
| `DEPLOY` | 腕の制御器に `goto deploy` | `deployed` で `TURN_FRONT` |
| `TURN_FRONT` | `meas.turn` で `yaw0` へ | 向きが合ったら `MEASURE`（`meas_ready` でなければ飛ばして `TURN_BACK`。画面に「先端の機器が付いていないので当てる手順を飛ばしました」） |
| `MEASURE` | 腕の制御器に `measure`（画面の 2 つの値と、指示ごとに増やす `id`） | **`meas.id` が今の `id` のときだけ**（前の結果を読まない。2026-12-06 確認で足した）`meas.result` が `done`・`not_reached`・`no_contact` で `TURN_BACK`（結果を画面に出す）。`stopped`・`fault`・`rejected` は止まる（§2.3） |
| `TURN_BACK` | `meas.turn` で `yaw0 ± 90°`（`TURN_OUT` と同じ側） | 向きが合ったら `CHECK_STOW` |
| `CHECK_STOW` | 直前の問い合わせ（`CURRENT`） | `CLEAR` で `STOW` |
| `STOW` | 腕の制御器に `goto stow` | `stowed` で `TURN_HOME` |
| `TURN_HOME` | `meas.turn` で `yaw0` へ | 向きが合ったら `LIFT_HOME` |
| `LIFT_HOME` | 昇降機を `h0` へ `goto` | `ARRIVED` でも、拒まれた・着かなかったときも `DONE`（**戻せなかったことを画面に出す**。spec Spec.md §1.1.1 の順 7） |
| `DONE` | `meas.done` を送る | th の `DONE` で `IDLE`（画面に「測定を終えました」） |

### 2.2 旋回

- **向きの目標から角度を出す**: `angle = wrap(目標 − 今の yaw)`（今の yaw は `/measure/status`）。`DONE` のあと `|wrap(目標 − yaw)|` が `witness_turn_tol_rad` を越えていれば、残りを出し直す（`witness_turn_retry_max` 回まで。越えたら止まる）。
- 結果が `CANCELLED`（th が止めた・途絶・フォルト・締め切り）なら止まる（§2.3）。**th は回り直さない**ので、「続ける」で今の向きから残りを出し直す。

### 2.3 止まる・続ける・中止

**止まる**（`HALT`。どの段からでも）: 画面の「止める」・各段の締め切り（§5）・関門を通らない・th の拒否や `CANCELLED`・昇降機の `NOT_ARRIVED`／`PREEMPTED`・腕の制御器の `FAULT`・測定の流れの `stopped`／`fault`／`rejected`・**腕の制御器と切れた（`witness_arm_stale_ms`）**・th の状態が `WORKING`／`ADJUST` でなくなった。

- 止まるときに出すもの: 昇降機を止める（`stop()`）・腕の制御器へ `stop`・th が `ADJUST` なら `meas.stop`（th が受けなければ何もしない。旋回は th の締め切りか人の非常停止で止まる）。
- 画面に、止まった段・理由・**人がすること**（例: 腕が出ているなら「腕の画面で格納し、向きを戻してから th の『停止を解く』」）を出す。
- **`MEASURE` で止まって先端が下がったまま（`tip_clear` が `false`）なら、画面に「腕の画面で先端を上げてから『続ける』」と出し、「続ける」は関門（`meas.turn` の `tip_clear`）で通らない。**
- **「続ける」**（人が押す）: 止まった段からやり直す（**`DEPLOY`・`STOW` で止まったときは、直前の問い合わせ `CHECK_DEPLOY`・`CHECK_STOW` からやり直す**。2026-12-07 `WP-WIT-05`）。旋回は今の向きから、昇降機・腕は同じ指示を新しく出す。**`MEASURE` で止まったときは、昇降機を `LIFT_UP` の高さへ `goto` してから `TURN_BACK` へ**（腕の制御器は自分から上げ戻さないため）。続ける前に、その段の関門をもう一度通す。
- **「中止」**: `IDLE` に戻る。何も動かさず、`meas.done` も送らない（人が腕を格納し、「停止を解く」で解く）。

---

## 3. 関門の足し（`fk_auto.core`。自律測定の §4.1 の表に足す）

| 出すもの | 通す条件（どれか 1 つでも欠ければ出さない） |
| --- | --- |
| 始める（画面の「測定」） | th が `AT_PANEL`/`WORKING`・様子が読める・自己位置が有効／腕の制御器と繋がり、`stowed`・`FAULT`／`ESTOP` でない／昇降機の高さが読める／自律測定の `Runner` が `IDLE`／画面の 3 つの値が範囲内（§5） |
| `meas.turn`（この流れ） | th が `AT_PANEL`/`WORKING`／腕の制御器と繋がっている／**腕が `stowed`、または `deployed` で測定の流れが `idle`・先端が止まっている・`meas.tip_clear` が `true`**（spec §1「先端を上げていれば」。2026-12-06 確認で足した）／昇降機が動いていない／**腕が `stowed` でなければ、昇降機の高さが読めて `LIFT_UP` の高さ − `witness_height_tol_mm` 以上**（spec Spec-arm §1「十分に上げられないときは旋回しない」。2026-12-07 `WP-WIT-05`） |
| `meas.done` | th が `AT_PANEL`/`WORKING`／**腕が `stowed`**（腕の制御器から読めて） |
| `meas.stop` | いつでも通す |
| 昇降機の `goto`（`LIFT_UP`） | th が `WORKING`（`ADJUST` でない）／腕が `stowed`／腕の制御器と繋がっている／**向きが側の向き（`yaw0 ± 90°`）から `witness_turn_tol_rad` 以内**（2026-12-07 `WP-WIT-05`） |
| 昇降機の `goto`（「続ける」で `MEASURE` のあと上げ戻す） | 腕が `deployed` で測定の流れが `idle`・先端が止まっている |
| 昇降機の `goto`（`LIFT_HOME`） | 腕が `stowed` |
| 腕の `goto deploy` | th が `WORKING`／昇降機が `LIFT_UP` の高さから `witness_height_tol_mm` 以内／直前の問い合わせが `CLEAR` で `witness_clear_max_age_ms` 以内／**向きが側の向きから `witness_turn_tol_rad` 以内**（2026-12-07 `WP-WIT-05`） |
| 腕の `goto stow` | th が `WORKING`／直前の問い合わせが `CLEAR` で `witness_clear_max_age_ms` 以内／**向きが側の向きから `witness_turn_tol_rad` 以内**（2026-12-07 `WP-WIT-05`） |
| 腕の `measure` | th が `WORKING`／`deployed`・`meas_ready`／向きが `yaw0` から `witness_turn_tol_rad` 以内 |
| 腕・昇降機の `stop` | いつでも通す |

**腕が `stowed` でない間に腕の制御器と切れたら、昇降機も動かさない**（spec Spec-arm §1。`HALT` に入り、「続ける」は繋がるまで押せない）。

---

## 4. 仮の画面

- `auto_runner` の中で、標準ライブラリの `ThreadingHTTPServer` を `fk_web_port` で立てる。ページは `fk_auto` のパッケージの資源（`witness_web/index.html` ほか。外部のライブラリを使わない）。HTTP のスレッドは指示を受け箱に積むだけで、`WitnessRunner` は ROS の実行器の周期で受け箱を読む（スレッドをまたいで口を呼ばない）。
- 読み書き: `GET /api/witness`（段・止まった理由と人がすること・結果・th の状態・昇降機の高さ・腕の状態と `equip`・`meas_ready`・既定の値）／`POST /api/witness/start`（3 つの値）・`/stop`・`/continue`・`/abort`。
- **画面に出すもの**: 「測定」「止める」「続ける」「中止」・3 つの値の入力（昇降機を上げる高さ・天面までの距離・下げる量の上限。既定は §5）・段の一覧と今の段・th の状態・昇降機の高さ・腕の状態・**先端の機器が付いていなければ「当てる手順を飛ばします」を押す前から**・測定の結果（「値を保存しました」／「届きませんでした」／「当たりませんでした」）・**「ss が無い間の仮の流れです（盤の位置を確かめません）」を常に**。
- **在席**: ページが th の rosbridge（`th_rosbridge_port`）へ素の WebSocket（rosbridge の JSON）で繋ぎ、前面にある間 `/ui/active_screen` を 2 Hz で送る（`screen_id` は `S-21`、`client_id` は `fk-` ＋ 乱数。th §4）。**送らないと th は使用中 0 台で速度上限が停止になり、旋回が動かない。**

---

## 5. 値（`params.yaml` の `auto_runner` の下。仮）

| 名前 | 値 | 意味 |
| --- | --- | --- |
| `witness_arm_region` | x 0〜**2.0** m・y −0.275〜+0.275 m | 腕が振れる範囲（**2026-12-07 ユーザー決定で 2 m**。腕の 1760 mm より長くとる。[DetailedDesign.md](DetailedDesign.md) の「腕が振れる範囲」と同じ） |
| `witness_turn_tol_rad` | 0.035（約 2°） | 向きが合ったとみなす |
| `witness_turn_retry_max` | 2 | 残りを出し直す回数 |
| `witness_raise_height_mm` | 既定なし（画面で毎回入れる。0 < 値 ≤ `witness_raise_height_max_mm`） | 腕を起こす前に上げる高さ。**昇降機の下端からの位置**（昇降部の `goto` の `target_mm` そのもの）。画面の欄名と昇降機の高さの表示に「下端から」と書く（hve の画面の「カメラの高さ（床から）」と取り違えないため。spec Spec-arm §5。2026-12-07） |
| `witness_raise_height_max_mm` | 2500 | 上の上限（仮。昇降機の上端に合わせて実機で決める） |
| `witness_range_target_mm` | **180**（60〜400。2026-12-06 ユーザー決定） | 大まかに下げて止める天面までの距離（腕の制御器へ渡す） |
| `witness_lower_max_mm` | 400（1〜600） | 大まかに下げる量の上限（同上） |
| `witness_height_tol_mm` | 20 | 昇降機が上げた高さにあるとみなす |
| `witness_clear_max_age_ms` | 2000 | 直前の問い合わせの古さの上限 |
| `witness_arm_stale_ms` | 1000 | 腕の制御器の状態が来ないと切れたとみなす |
| `witness_turn_timeout_ms`／`witness_lift_timeout_ms`／`witness_arm_move_timeout_ms`／`witness_measure_timeout_ms` | 30000／60000／30000／120000 | 各段の締め切り |
| `arm_ctl_host`／`arm_ctl_port` | `fk-arm.local`／80 | 腕の制御器 |

---

## 6. 試験

- **ホスト**（`fk_auto/test/`。偽の th・昇降機・腕の制御器で `WitnessRunner.step()` を回す）: 一通り（左が空き／左が塞がり右が空き／両方塞がり → 何も動かさない）・`meas_ready` でないとき `MEASURE` を飛ばす・`not_reached`・`no_contact` で先へ進む・**各段で止まる条件のそれぞれ**（止めるとき昇降機と腕へ `stop`、th が `ADJUST` なら `meas.stop`）・「続ける」（旋回は今の向きから残り・`MEASURE` のあとは上げ戻してから）・「中止」で `meas.done` を出さない・`LIFT_HOME` で戻せなくても `meas.done`・関門の各行（通る直前と通らない側。**呼び出し側で関門の結果が効いていること**）・旋回の出し直しの回数の境界・腕と切れたら昇降機を動かさない・`Runner` と同時に動かない。
- **画面**: HTTP の読み書き（範囲の外の値を受けない）と、ページの描き分け（止まった理由・飛ばす表示）を Node の試験で。
- **コンテナ**（`fake_th` を `AT_PANEL`/`WORKING`・`meas.turn`・`check_arm_clearance`・`meas.done` に対応させ、偽の腕の制御器・偽の昇降部を相手に、`auto_runner` を起こして一通り）。
- **実装管理担当の変異チェック**: 関門の「腕が `stowed`」（`meas.done`）を外す・両方塞がりで止める条件を外す・止めるときの昇降機の `stop` を外す・腕と切れたときに昇降機を止める条件を外す、で落ちること。

## 7. 作業パケット

| WP | 中身 | 依存 |
| --- | --- | --- |
| `WP-WIT-01` | 口の足し（`ThPort.check_clearance`・`LiftPort.goto`・`ArmCtlPort` の抽象）・偽物（`FakeTh` の停止命令と旋回と範囲の問い合わせ・`FakeLift` の `goto`・`FakeArmCtl`）・関門の足し（§3）・`WitnessRunner`（§2）・ホストの試験 | — |
| `WP-WIT-02` | 本物の口（`RosThPort` の問い合わせ・`WsLiftPort.goto` と高さ・`WsArmPort`）・`auto_runner` への組み込み（§1.2）・仮の画面（§4）・`params.yaml`・`fake_th` の対応とコンテナの試験・`docs/使い方.md` に「お立会試験の仮の流れ」 | `WIT-01`・（結合は `WP-ARM-05` の形） |

---

## 8. 中間発表までの特例（spec Spec-arm §5.1。`W-3`・`W-4`。2026-12-06）

アームの制御器の側は [-arm.md](DetailedDesign-arm.md) §14。**コードの該当箇所に `WAIVER(demo): W-3`／`W-4` を置き、中間発表が済んだらこの節ごと消す。**

### 8.1 当てずに止める（`W-3`）

- 腕の制御器の `meas_ready` は「距離計が付いている」に緩まる（[-arm.md](DetailedDesign-arm.md) §14.1）。`TURN_FRONT` で飛ばす条件は今のまま（`meas_ready` でなければ飛ばす）。
- 腕の制御器の **`meas_touch`** を口で読む（`ArmCtlPort` の状態に足す）。
- 仮の画面: `meas_touch` が `false` なら、押す前から「**当てずに天面から 180 mm で止めます（中間発表までの特例）**」（数は `witness_range_target_mm`）。結果 `done` で `meas.touched` が `false` なら「値を保存しました（当てていません）」。

### 8.2 格納の確かめ（`W-4`）

- 段 **`STOW_CONFIRM`** を足す: `STOW` のあと、腕の制御器の `equip.stow_sw` がオフなら、`stowed` を待たずに `STOW_CONFIRM` へ。
  - 腕の制御器の `stow_confirm_wait` が `true` になったら、画面に「**腕が格納位置にあることを目で確かめて『格納を確かめた』を押してください**」とボタンを出す。**人を待つ間は締め切りを設けない**（「止める」「中止」は効く）。
  - 押されたら関門（下）を通して `stow_confirm` を出し、`stowed` で `TURN_HOME`。出してから `witness_arm_move_timeout_ms` のうちに `stowed` にならなければ止まる（§2.3）。
  - 腕の制御器の `stow_confirm_rejected` を受けたら止まる。
- **`IDLE` でも同じボタンを出す**（`stow_sw` オフで起動したあとは `stowed` が `false` なので、「測定」の始める前の確かめが通らない。人が確かめて押せば通る）。
- 関門 **`stow_confirm`**: 腕の制御器と繋がっている／`stow_confirm_wait` が `true`／段が `IDLE` か `STOW_CONFIRM`／昇降機が動いていない。
- 口: `ArmCtlPort.stow_confirm()`。`ArmCtlPort` の状態に `stow_confirm_wait`・`stow_confirmed`・`stow_confirm_rejected` を足す。

### 8.3 試験と作業パケット

- **ホスト**: `stow_sw` オフで `STOW` → `STOW_CONFIRM` → ボタンまで `TURN_HOME` へ進まない（**旋回の指示を出さない**）→ 押して `stowed` で `TURN_HOME`・`stow_sw` オンなら `STOW_CONFIRM` を通らない・関門の各行（通る直前と通らない側）・`IDLE` で押して始められるようになる・`STOW_CONFIRM` の待ちで締め切らない・押したあとの締め切り・`stow_confirm_rejected` で止まる・`meas_touch` が `false` の結果の出し分け。
- **実装管理担当の変異チェック**: `stow_sw` オフでも `STOW_CONFIRM` を飛ばして `TURN_HOME` へ進む・関門の `stow_confirm_wait` を外す、で落ちること。
- **`WP-WIT-03`**（依存 `WP-WIT-01`）: §8 の判定（口の足し・`FakeArmCtl` の対応・関門・`WitnessRunner` の段・ホストの試験）。**仮の画面のボタンと `POST /api/witness/stow_confirm`・表示は `WP-WIT-02` に含める**（`WP-WIT-02` は `WP-WIT-03` のあと）。

### 8.4 仮の画面の直し（`WP-WIT-04`。2026-12-07）

`WP-WIT-02` のマージのあと、画面を開いて見つかったもの:

| 直すもの | 中身 |
| --- | --- |
| ページのスクリプトが動かない | `index.html` の `<script>` の中に `#` のコメントがあり、文法の誤りでスクリプトが丸ごと動かない。**ページのスクリプトは `index.html` に書かず、別のファイル（`page.js`）に移し、試験で文法を確かめる** |
| 入れた値が戻る | 0.5 秒ごとの更新で「天面までの距離」「下げる量の上限」を既定値で上書きしている。**既定値を入れるのは最初の 1 回だけ** |
| 在席 | §4 のとおり**前面にある間だけ**送る（`document.visibilityState`）。rosbridge のポートは `defaults.th_rosbridge_port` を使う。切れたら 1 秒後につなぎ直す |
| 「下端から」 | 欄名を「昇降機を上げる高さ（下端から mm）」、表示を「昇降機の高さ（下端から）」にする。`docs/使い方.md` にも、hve の画面の高さ（カメラの高さ・床から）とは違うことを書く |

---

## 9. 腕まわりの守りの直し（`WP-WIT-05`。2026-12-07）

実機なしの見直し（2026-12-07。偽物の口で再現した）で見つかったもの。**どれも腕を当てうる・腕を出したまま止まって戻せなくなる穴**なので、実機で腕を動かす前に入れる。

| # | 見つかったこと | 直し |
| --- | --- | --- |
| 1 | `LIFT_UP`・`CHECK_DEPLOY`・`DEPLOY` で止まり、その間に向きが変わる（人のジョグなど）と、「続ける」で**盤に正対したまま腕を起こす**。腕を起こす関門が向きを見ておらず、直前の問い合わせの範囲（1.0 m）は盤の面まで届かない。格納も同じ（盤の上へ腕が下りる） | §3 の表のとおり、昇降機の `goto`（`LIFT_UP`）・腕の `goto deploy`・`goto stow` の関門に**側の向き**（`yaw0 ± 90°`。`WitnessCtx` に渡す）の確かめを足す（理由 `yaw_mismatch`）。**`DEPLOY`・`STOW` で腕が動いている間も、向きが外れたら止まる** |
| 2 | 測定のあと、昇降機が `LIFT_UP` の高さより低いまま（人が昇降部の画面で下げた・腕の制御器の上げ戻しの戻り先が低いなど）でも、**腕を起こしたまま `TURN_BACK` の旋回を出す**（再現: 400 mm 低いまま） | §3 の表のとおり、`meas.turn` の関門に「腕が `stowed` でなければ高さが `LIFT_UP` の高さ − `witness_height_tol_mm` 以上」を足す（理由 `lift_too_low`。高さが読めなければ `state_unreadable`）。止まったあとの「続ける」は、`TURN_FRONT`・`TURN_BACK` で腕が `deployed` かつ高さが足りなければ、`MEASURE` のあとと同じく**昇降機を `LIFT_UP` の高さへ `goto` してから旋回する** |
| 3 | `DEPLOY`・`STOW` は関門を通した `goto` を**毎回の `step` で出し直す**。関門は直前の問い合わせが 2 秒以内を求めるので、**腕が 2 秒より長くかけて動くと必ず `clearance_not_clear` で止まり**、「続ける」も問い合わせをやり直さないので通らない（腕が半分出たまま戻せない）。腕の制御器へは `goto` が 100 ms ごとに届く | `goto deploy`・`goto stow` は**段に入って 1 回だけ**関門を通して出し、あとは `deployed`・`stowed` を待つ（締め切り・切れた・`FAULT`・向き〈#1〉で止まる）。`W-4` の `STOW` の分かれ（`stow_sw` オフ）も同じ 1 回の出し方にそろえる。「続ける」は §2.3 のとおり問い合わせからやり直す |
| 4 | 腕が振れる範囲が前に 1.0 m で、腕（1760 mm）より短い | §5 のとおり **2.0 m**（2026-12-07 ユーザー決定） |

- **試験**（ホスト。偽物の口で `WitnessRunner.step()` を回す）: 上の #1〜#3 を再現した場面をそのまま試験にする（#1: `LIFT_UP` で止めて向きを `yaw0` に戻し「続ける」→ `goto deploy` が出ない／#2: `MEASURE` のあと高さを 400 mm 下げて `done` → 旋回が出ない・止まる・「続ける」で上げてから回る／#3: 腕が 5 秒かけて動く → 止まらずに `TURN_FRONT`・`goto` は 1 回だけ／`DEPLOY` で止めて「続ける」→ 問い合わせから通る）。関門の各行の通る直前と通らない側。
- **実装管理担当の変異チェック**: 関門の向きの確かめを外す・`meas.turn` の高さの確かめを外す・`goto` を 1 回にする印を外す・「続ける」で問い合わせへ戻す行を外す、で落ちること。
