# 詳細設計 — 自律測定の盤前の作業（5 点測定）

[DetailedDesign.md](DetailedDesign.md) の詳細。**自律測定で `AT_PANEL` に渡された盤前の作業（測定機構の口 `ArmPort` の向こう）を、実装できる形に落とす。**
正は [Spec-arm.md](../spec/Spec-arm.md) §1・§2（盤前の手順 順 1〜9 と手順の決まり）・[Spec.md](../spec/Spec.md) §1.1.2・§1.3（四隅は天面の隅から内側 150 mm）・[Spec-auto.md](../spec/Spec-auto.md) §1「回り込み」。
移動の側（`AT_PANEL` に入るまで・結果の受け方・背面側の訪問）は [-auto.md](DetailedDesign-auto.md) §2.2・§2.6・§2.9。お立会試験の仮の流れ（[-witness.md](DetailedDesign-witness.md)）と部品を共有する。

> 2026-12-09 初版（実装管理担当。ユーザーから判断を任された回）。spec の決め事: 「十分に上げる」の余裕 200 mm・腕を起こしたまま前へ進むときの腕の先は確かめない（台帳 `W-5`）・排気口のカバーは流れまで作り値は仮・アームの制御器の偽物で sim の一式まで確かめる（Spec-arm §2「手順の決まり」）。

---

## 0. 結論

| 項目 | 決めたこと |
| --- | --- |
| 置き場 | **新しい状態機械 `PanelWorker`**（`fk_auto.panel_work`。ROS なし）。**`ArmPort` を実装する**（`Runner` から見ると今の `NoMechanism` の代わり）。`auto_runner` が `mechanism_bypass` が `false` のときに `NoMechanism` の代わりに作り、`Runner` と同じ周期で `step(now_ms)` を回す |
| 使う口 | th（`ThPort`: `meas.turn`・`meas.translate`・`check_clearance`）・昇降機（`LiftPort`: `goto`・`stop`・高さ）・腕の制御器（`ArmCtlPort`: `goto`・`measure`・`stop`）。**口は `Runner`・`WitnessRunner` と共有する**（腕の制御器の `/ws/pc` は 1 本だけ） |
| 盤の位置 | `Runner` が `RECHECK` で認識し直した盤（地図の座標）。`PanelWorker` は作るときに渡された「盤の ID → 盤」の引き方（`Runner` の今の盤の表を読む関数）で読む。順 1（ss に盤の位置を確かめる）は `RECHECK` が済ませている |
| 関門 | th・昇降機・腕への指示は、お立会試験と同じく純関数の関門（`fk_auto.core`）を通してから出す（§4） |
| 止まったとき | 昇降機・腕を止め、`ArmResult(HALT)` を返す（`Runner` は `HALTED`。人が直す）。**自分から再開しない** |
| 確かめ方 | ホストの試験（偽の th・昇降機・腕の制御器）と、**sim の一式にアームの制御器の偽物（`/ws/pc` を話す）を入れて**一通り（§6）。実機の腕では確かめない（別の段） |

---

## 1. 測る点と機体の位置

### 1.1 訪問の座標

訪問ごとに、盤の**近い面**（機体の側の面）を基準にした座標を使う。

- `n`: 近い面の外向きの単位ベクトル（正面側の訪問は `front_yaw` の向き、背面側の訪問はその逆）。`w`: `n` を左へ 90° 回したもの。
- `P_n`: 近い面の中央。正面側は 盤の中心 ＋ `front_half_m`·`n`。背面側は 盤の中心 ＋ （奥行き − `front_half_m`）·`n`（奥行きは §2.6 の `_depth_m`。測れていなければ `panel_depth_max_m`）。
- 点・機体の位置は `(s, t)` で書く: 地図の位置 ＝ `P_n` ＋ `s`·`n` ＋ `t`·`w`。`s` は面から外向き（盤の上は負）、`t` は幅の向き。
- 奥行き `D`（測れていれば `_depth_m`）・幅 `W`（`front_length_m`）・内側へ `c`（`corner_inset_m`）・腕 `R`（`arm_reach_m`）。

### 1.2 測る点（`panel_points`）

| 名前 | `(s, t)` | 機体から見て |
| --- | --- | --- |
| `center` | `(−D/2, 0)` | 天面の中央 |
| `near_left`／`near_right` | `(−c, −(W/2 − c))`／`(−c, +(W/2 − c))` | 手前の左／右（機体は `−n` を向くので、機体の左は `−w`） |
| `far_left`／`far_right` | `(−(D − c), −(W/2 − c))`／`(−(D − c), +(W/2 − c))` | 奥の左／右 |

**訪問ごとに測る点**（[-auto.md](DetailedDesign-auto.md) §2.6 の「盤前の作業に渡すもの」・§2.9）。並べる順は Spec-arm §2 順 7 の「中央 → 手前の左右 → 奥の左右」:

| 訪問 | 測る点 |
| --- | --- |
| 正面側・奥行きが分かる・`needs_back` が偽 | `center`・`near_left`・`near_right`・`far_left`・`far_right` |
| 正面側・奥行きが分かる・`needs_back` が真 | `center`・`near_left`・`near_right`（奥の 2 隅は背面側で） |
| 正面側・奥行きが分からない | `near_left`・`near_right` |
| 背面側 | `near_left`・`near_right`（＝正面から見て奥の 2 隅）。**その盤の正面側の訪問で `center` を測っていなければ `center` も**（先頭に） |

### 1.3 点ごとの機体の位置（`point_stand`）

機体は中心線（`t = 0`）の上に立ち、腕の先（機体の中心から `R` 先）が点に来るように向く。

- 機体の位置 `s_r = s_p + √(R² − t_p²)`、向きは機体から点への向き（`(s_p − s_r, t_p)` の向き）。
- **届かない**: `|t_p| ≥ R`、または `s_r < front_approach_min_m`（面に近すぎる。今の `needs_back` と同じ値）。その点は結果を `unreachable` にして飛ばす。

---

## 2. 状態機械（`fk_auto.panel_work.PanelWorker`）

`step(now_ms)` で回す。様子（`Snapshot` と腕の制御器の様子）を関門に渡し、返った判断だけを口へ流す（`WitnessRunner` と同じ作り）。

### 2.1 段

| 段 | すること（Spec-arm §2 の順） | 次へ |
| --- | --- | --- |
| `IDLE` | `start_work` を待つ。受ける条件: 腕の制御器と繋がり `stowed`・`FAULT`／`ESTOP` でない・昇降機の高さが読める・盤が引ける | 受けたら測る点を決め（§1.2）、`ALIGN` |
| `ALIGN`（順 2） | 腕は格納のまま。**最初の点の `s_r`、中心線上**へ動く（§2.2 の「動き」）。`|t|` が `panel_align_tol_m` を越えていれば、中心線上の目標へ向いて進み、`−n` を向き直す。**（2026-12-14 足した。`WP-PANEL-16`）目標が後ろ側（目標への向きと今の向きの差が 90° を越える）なら、目標と反対の向きへ回って後ろへ（`BACKWARD`）進む**（旋回を 90° 以内にする。誤差を入れた sim で、盤の推定が 0.8 m ずれ、中心線上の目標がほぼ真後ろになり、その場で 160° 近く回るうちに段の締め切りを越えて全体が止まった）。**`ALIGN` の締め切り（`witness_turn_timeout_ms`）は、旋回・並進を 1 つ出すたびに数え直す**（`ALIGN` は旋回・並進・向き直しを何度か繰り返す段で、段に入ってからの時間で切ると、動けているのに止まる）。越えていなければ `−n` を向いて前後の並進だけ。**並進が要らなくても、向きが `−n` から `witness_turn_tol_rad` を越えてずれていれば向き直す**（2026-12-09。th の走行は着いた向きを細かく揃えず、sim で 26° ずれて着いた。`CLEAR_SIDE` の問い合わせは今の向きから ±90° 回した範囲なので、ずれたまま問うと盤の面にかかって `BLOCKED` になる） | 着いて**向きも揃ったら** `CLEAR_SIDE`。**並進を th が拒んだ（`corner_obstacle` など）ら `SKIPPED`・`arm_space_blocked`**（測るスペースが無い。spec の「届かず」） |
| `CLEAR_SIDE`（順 3） | `LEFT`・`RIGHT` を問い合わせる（範囲は `witness_arm_region`） | 空いた側へ `TURN_OUT`。**両方とも `CLEAR` でなければ `SKIPPED`・`arm_space_blocked`** |
| `TURN_OUT` | `−n` ± 90° へ旋回 | `LIFT_UP` |
| `LIFT_UP`（順 4） | 昇降機を「十分に上げる」高さ（§3）へ `goto`。**向きの確かめ（§4 の関門）は最初の `goto` を出すときだけ効かせる。同じ目標の出し直しが `yaw_mismatch` で通らないときは止めずに出さずに待つ**（2026-12-09。止まっている機体の向きの推定が流れるだけで盤ごと止まった。向きは `CHECK_DEPLOY` で取り直す。ほかの理由で通らなければ今のとおり止まる。締め切りは効く） **昇降部が `goto` を `NOT_ARRIVED`・理由 `CEILING_STALE`（天井の距離計の値が無い・古い）で終えたときは止めず、天井の値が読める（昇降部の状態の `ceiling.ok`）のを待って同じ目標の `goto` を出し直す。1 盤で `panel_lift_stale_retry_max`（2）回まで。越えたら・ほかの理由なら今のとおり `lift_not_arrived` で止まる。段の締め切りは効く**（2026-12-09。sim で、カメラモジュールの距離計の一時の `READ_ERROR` で昇降部が上昇を止め、盤ごと止まった〈11 回中 2 回〉。天井の値が無ければ昇降部が上昇を拒むので、待って出し直しても安全は下がらない）。| `ARRIVED` で `CHECK_DEPLOY` |
| `CHECK_DEPLOY` | **向きが横向き（`TURN_OUT` の向き）から `witness_turn_tol_rad` を越えてずれていれば、先に横向きへ向き直す**（腕は格納のまま。2026-12-09。sim で昇降機を上げる約 24 秒の間に止まったまま自己位置の向きが 0.025 rad 流れ、`DEPLOY` の向きの確かめで止まった）。揃ってから直前の問い合わせ（`CURRENT`） | `CLEAR` で `DEPLOY`。でなければ止まる |
| `DEPLOY` | 腕の制御器に `goto deploy` | `deployed` で `TURN_FRONT` |
| `TURN_FRONT`（順 5） | `−n` へ旋回 | `MOVE` |
| `MOVE`（順 7） | 今の点の `s_r` へ前後の並進（`−n` を向いたまま。§2.2） | `AIM` |
| `AIM` | 今の点の向きへ旋回 | `MEASURE`。**`MEASURE` の `measure` を出す前・`MOVE` の並進を出す前に、関門が向きのずれ（`yaw_mismatch`）だけで通らなければ、止めずに向き直しの段（`MEASURE` は `AIM`、`MOVE` は `TURN_FRONT`）へ戻る。1 点につき `panel_reaim_max`（3）回まで。越えたら止まる**（2026-12-09。sim で、th が旋回の「済み」を返した 0.1 秒後に向きが 0.024 rad 動き、`measure` の関門で止まった。腕は起きているが何にも触れていない段なので、向き直しても安全） |
| `MEASURE`（順 6） | 腕の制御器に `measure`（`witness_range_target_mm`・`witness_lower_max_mm`・指示ごとに増やす `id`）。**`meas_ready` でなければ測らず、点の結果を `not_ready`** | `meas.id` が今の `id` の `meas.result` で: `done`・`not_reached`・`no_contact` → 点の結果にして次の点（`TURN_FRONT` から。最後なら `TURN_STOW`）。**`cover` → `COVER_BACK`**。`stopped`・`fault`・`rejected` → 止まる |
| `COVER_BACK`（排気口のカバー） | 今の向きのまま `BACKWARD` へ `panel_cover_step_m` 並進（その点で下げた量の合計が `panel_cover_back_max_m` まで） | `DONE` で `MEASURE` へ（同じ点を測り直す）。**限りに届いた・th が拒んだら、点の結果を `cover` にして次の点** |
| `TURN_STOW`（順 8） | 腕を起こした側（`TURN_OUT` と同じ側）へ旋回 | `CHECK_STOW` |
| `CHECK_STOW` | 直前の問い合わせ（`CURRENT`） | `CLEAR` で `STOW`。でなければ、反対の側へ旋回してもう一度（1 回だけ）。それでも空かなければ止まる（人を待つ） |
| `STOW` | 腕の制御器に `goto stow` | `stowed` で `ArmResult(DONE)`（点ごとの結果を付ける）→ `IDLE`。**昇降機は下げない**（`Runner` の `LOWER` が下げる。[-auto.md](DetailedDesign-auto.md) §2.1） |

### 2.2 動き（旋回・並進）

- **旋回**は [-witness.md](DetailedDesign-witness.md) §2.2 と同じ（向きの目標から `angle = wrap(目標 − 今の yaw)`。合わなければ `witness_turn_retry_max` 回まで残りを出し直す。`CANCELLED` は止まる）。 **旋回の済み（th の `DONE`）のあと、向きが許容差の内に `panel_turn_settle_ms`（500 ms）続いてから「合った」とする。その間に外れたら残りを回す（**盤の作業では `panel_turn_retry_max`（5）の数に入れる。お立会試験の `witness_turn_retry_max`（2）とは分ける**）**（2026-12-09 WP-PANEL-11: 0.04 rad ほどの小さな旋回は th の旋回が行き過ぎる・止まった直後に自己位置の向きが跳ぶため、残りを回すと +0.039 → −0.035 と往復し、2 回では足りず `turn_not_aligned` で止まった〈WP-PANEL-09 のあと 3 回中 2 回〉。許容差は緩めない。腕が何にも触れていない間の旋回なので回数を増やしても安全は下がらない）（2026-12-09。sim で、旋回の済みの直後に機体が 0.04 rad ほど揺り戻し、`AIM` →`MEASURE` の関門の `yaw_mismatch` →WP-PANEL-07 の向き直しが 1 秒に 3 回続いた。待つだけなので安全は下がらない。旋回しなくても今の向きが許容差の内なら待たずに合ったとする〈止まっている機体〉）。
- **並進**は `meas.translate`。`−n` を向いた機体の今の `s` から目標の `s` を引いた差が正なら `FORWARD`、負なら `BACKWARD`、距離はその絶対値。`DONE` のあと差が `panel_move_tol_m` を越えていれば残りを出し直す（`panel_move_retry_max` 回まで）。差が `panel_move_tol_m` 以下なら出さない。
- **腕の範囲の問い合わせ**（`CLEAR_SIDE`・`CHECK_DEPLOY`・`CHECK_STOW`。th の `check_clearance`）は、**th の状態の配信が `ADJUST` のあいだは出さずに待つ**（th は `ADJUST` の間の問い合わせを `state_not_accepting` で断る。旋回・並進の `DONE` のあと配信が `WAIT` に変わるまでのずれは WP-PANEL-04 と同じ）。**出したあと `panel_clear_retry_ms` のあいだ答えが無ければ（断られた・届かなかった・サービスがまだ見えなかった）、新しい id で出し直す**。古い id の答えがあとから届いても使わない。段の締め切り（`witness_arm_move_timeout_ms`）は変えない（2026-12-10 `WP-PANEL-12`。sim で旋回の直後に出した `CLEAR_SIDE` の問い合わせが断られ、1 回しか出さないので 30 s 待って `arm_stuck` で止まった。10 面の回で 2 回）
- 今の `(s, t)` と向きは、th の `/measure/status` の位置と向き（地図の座標）を §1.1 の座標へ直して出す。**腕を起こしている間は、中心線からのずれ（`t`）を直さない**（旋回して横へ進む動きを腕を起こしたまま入れない。ずれは記録だけする）。
- 腕を起こしたまま前へ進むとき、腕の先が何にも当たらないかは確かめない（台帳 `W-5`。コードの並進の箇所に `WAIVER(demo): W-5` を置く）。
- **昇降機の口の `goto` の決まり**（2026-12-09 追記。本物の `WsLiftPort` と偽物 `FakeLift` で食い違っていた）: `goto(target)` は**同じ行き先なら、着いた・着かなかったの結果が出たあとも新しい指示にしない**（結果をそのまま返す。呼び続けてよい）。行き先が変わったとき・`stop()` のあと・**`goto(target, new=True)` で明示したときだけ**新しい指示（新しい `press`）にする。上げ戻し・上げ直し（一時停止のあと・中止・§3 の点ごと）は、その意図の最初の 1 回だけ `new=True` で出す。以前の `WsLiftPort` は結果が出たあとの同じ行き先の呼び出しを毎回新しい指示にして結果を消したので、毎周期 `goto` を呼ぶ `PanelWorker`・お立会試験の `WitnessRunner` は本物の昇降部では `ARRIVED` を見られなかった（ホストの試験は `FakeLift` だけで、`WsLiftPort` の結合試験は hve の偽物が見えない環境では skip だった）。

### 2.3 止まる・一時停止・中止

- **止まる**（どの段からでも）: 各段の締め切り（`witness_*_timeout_ms`）・関門を通らない・th の拒否や `CANCELLED`（`ALIGN` と `COVER_BACK` の並進の拒否は上の表のとおり）・昇降機の `NOT_ARRIVED`／`PREEMPTED`・腕の制御器の `FAULT`／`ESTOP`・測定の流れの `stopped`／`fault`／`rejected`・腕の制御器と切れた（`witness_arm_stale_ms`）・th が「座っている」（下の §4 の注）か `ADJUST` でなくなった（一時停止を除く）。止まるときは昇降機へ `stop`・腕の制御器へ `stop`・th が `ADJUST` なら `meas.stop` を出し、`ArmResult(HALT, arm_stuck)` を返す。
- **th の結果と状態の配信のずれでは止まらない**（2026-12-09 追記。sim で発覚）: th は旋回・並進の `DONE` を返したあと、状態の配信が `ADJUST` から `WAIT`（`WORKING`）へ変わるまで少し遅れる。そのあいだに次の旋回・並進を出そうとして関門の「th が座っている」が `ADJUST` のせいで通らないときは、**止まらずに待つ**（出さずに次の周期でもう一度。段の締め切りは効く）。`ADJUST` 以外の理由（`PAUSE`・`ESTOP` など）で通らないときは今のとおり止まる。お立会試験（`WitnessRunner`）も同じ。
- **一時停止**（`set_paused(True)`。th の `PAUSE`）: 昇降機・腕の制御器へ `stop` を出して待つ。`set_paused(False)` で、止まっていた段の頭から出し直す（旋回・並進は今の位置から残り。**`MEASURE` の途中だったら、昇降機を「十分に上げる」高さへ `goto` してから同じ点を測り直す**）。
- **中止**（`cancel_work`）: **動いている途中のものは止めずに終わらせてから**格納する（2026-12-09 改。WP-PANEL-01 の検証で直した）。測定の流れが動いていれば終わるのを待つ（`done`・`not_reached`・`no_contact`・`cover` はその点の結果にする。`stopped`／`fault`／`rejected` なら止まる）。腕が起き上がる途中なら起き上がりきるのを待つ。旋回・並進が動いていれば終わるのを待つ。そのあと、腕が起きていれば `TURN_STOW` → `CHECK_STOW` → `STOW`（昇降機が「十分に上げる」高さに無ければ先に `goto`）。格納できて腕が止まっていれば `ArmResult(CANCELLED)`。**中止の間も段の締め切りを効かせ**、越えたら止まる。理由: ファームは測定の流れを `stop` でやめると先端を下げたままにし（`tip_clear` が `false`。人が腕の画面で上げるまで戻らない。[-arm.md](DetailedDesign-arm.md) §13.2）、先端が下がっている間は旋回できない（§4）。起き上がりの途中で止めると、格納も展開もできない姿勢で残る。初版の「測定の流れ・昇降機を止めてから格納」では、中止がほぼ必ず止まる（人を待つ）になっていた。

### 2.4 結果

- `ArmResult` に **`points`**（`(名前, 結果)` の並び）を足す。結果は `done`／`not_reached`／`no_contact`／`cover`／`unreachable`／`not_ready`。
- `Runner` は `DONE` の記録の理由の欄に `points` を短く書き（例 `center=done near_left=cover …`）、ログにも出す。画面に出すのは後の作業（[-web.md](DetailedDesign-web.md)）。
- **背面側の `center` の要否**（§1.2）のため、`PanelWorker` は盤ごとに「正面側で `center` を測ったか」を持つ（`Runner` が配置図を作り直したら捨てる。[-auto.md](DetailedDesign-auto.md) §2.6 の「入り直し」と同じ時）。

---

## 3. 「十分に上げる」高さ

`raise_mm = 天面の高さ ＋ panel_cover_height_mm ＋ panel_raise_margin_mm − arm_bottom_at_lift_bottom_mm`（昇降機の下端からの位置。`goto` の `target_mm`）。

- 天面の高さは盤の `top_height_m`（0 なら設定 `top_height_default_m`）。
- `arm_bottom_at_lift_bottom_mm` は**昇降機が下端にあるときの、起こした腕の下端の床からの高さ**。腕の取り付けが決まっていないので仮の値（§5）。
- `raise_mm` が `witness_raise_height_max_mm` を越えたら、その盤は `SKIPPED`・`arm_space_blocked`（十分に上げられないときは旋回しない。spec §1）。
- 腕を起こしたあとの旋回・並進の関門（§4）は、昇降機の高さが `raise_mm − witness_height_tol_mm` 以上を求める。
- **点ごとに上げ直す**（2026-12-09 追記。WP-PANEL-02 の結合試験で分かった）: 測定の流れは昇降機を下げてから始めの高さへ `goto` で戻すが、昇降部は着いたとみなす幅（偽物で 10 mm）の手前で止まるので、点を重ねると少しずつ下がり、数点で関門の `raise_mm − witness_height_tol_mm` を割って止まる。**1 点を測り終えて次の点へ向く前（`TURN_FRONT` の頭）に、昇降機が `raise_mm − witness_height_tol_mm / 2` より下なら、`raise_mm` へ上げ直してから進む**（新しい `goto`。関門は一時停止のあとの上げ戻しと同じ行）。**最後の点のあと格納へ向く前（`TURN_STOW` の頭）も同じ**（2026-12-13 追記。`WP-PANEL-14`。カバーを場所で判定する sim で、最後の点でカバーに 2 回かかると上げ戻しのたびに約 9 mm ずつ下がり、格納へ向く旋回の関門が `lift_too_low` で止めた）。

---

## 4. 関門（`fk_auto.core`。お立会試験の §3 の表と同じ形で足す）

| 出すもの | 通す条件（どれか 1 つでも欠ければ出さない） |
| --- | --- |
| `meas.turn`・`meas.translate`（この流れ） | th が座っている／腕の制御器と繋がっている／**腕が `stowed`、または `deployed` で測定の流れが `idle`・先端が止まっている・`tip_clear`・昇降機が動いていない・昇降機の高さが読めて `raise_mm − witness_height_tol_mm` 以上** |
| 昇降機の `goto`（`LIFT_UP`） | th が座っている／腕が `stowed`／腕の制御器と繋がっている／向きが側の向き（`−n` ± 90°）から `witness_turn_tol_rad` 以内 |
| 昇降機の `goto`（一時停止・中止のあと上げ戻す） | 腕が `deployed` で測定の流れが `idle`・先端が止まっている |
| 腕の `goto deploy`／`goto stow` | th が座っている／直前の問い合わせが `CLEAR` で `witness_clear_max_age_ms` 以内／向きが側の向きから `witness_turn_tol_rad` 以内／（`deploy` は）昇降機が `raise_mm` から `witness_height_tol_mm` 以内 |
| 腕の `measure` | th が座っている／`deployed`・`meas_ready`／向きが今の点の向きから `witness_turn_tol_rad` 以内 |
| 腕・昇降機の `stop`・`meas.stop` | いつでも通す |

**「th が座っている」は `AUTO_MEASURE`/`WAIT` か `AT_PANEL`/`WORKING`**（2026-12-09、WP-PANEL-01 の実装エージェントの指摘で直した。初版は `AT_PANEL`/`WORKING` だけだったが、`Runner` の `AT_PANEL` は th のモードを変えず、自律測定の盤前の作業は th では `AUTO_MEASURE`/`WAIT` のまま行う。th の `meas.turn`・`meas.translate` はどちらでも受ける。th [DetailedDesign-measure.md](../../../../th-system/docs/plan/detailed/DetailedDesign-measure.md) §3.1）。

---

## 5. 値（`params.yaml` の `auto_runner` の下。仮）

お立会試験の値（`witness_turn_tol_rad`・`witness_turn_retry_max`・`witness_range_target_mm`・`witness_lower_max_mm`・`witness_height_tol_mm`・`witness_clear_max_age_ms`・`witness_arm_stale_ms`・各段の締め切り・`witness_arm_region`・`witness_raise_height_max_mm`）と、移動の値（`arm_reach_m`・`corner_inset_m`・`front_approach_min_m`・`panel_depth_max_m`）を使う。足すのは次だけ（名前は [-names.md](DetailedDesign-names.md) §5）。

| 名前 | 値 | 出どころ |
| --- | --- | --- |
| `panel_raise_margin_mm` | 40 | spec（2026-12-13 ユーザー決定。仮。200 から。hve の昇降機の上端 845 mm〈`WP-LIFT-26`〉に収める。上げる高さは 2350＋150＋40−1700＝840 mm） |
| `panel_cover_height_mm` | 150 | spec（排気口のカバーの高さ） |
| `arm_bottom_at_lift_bottom_mm` | 1700 | **暫定**（腕の取り付けが決まっていない。昇降機の動ける範囲で「十分に上げる」高さに届く値にした。実機で決める） |
| `panel_align_tol_m` | 0.03 | 暫定（中心線からのずれをこれ以下なら直さない） |
| `panel_move_tol_m` | 0.02 | 暫定（並進の残り） |
| `panel_move_retry_max` | 2 | 暫定 |
| `panel_cover_step_m` | 0.05 | 暫定（`FK-V6`。一度に下げる量） |
| `panel_cover_back_max_m` | 0.30 | 暫定（`FK-V6`。1 点で下げてよい合計） |
| `panel_turn_retry_max` | 5 | 暫定（盤の作業の旋回で残りを回す回数。お立会試験は `witness_turn_retry_max`） |
| `panel_lift_stale_retry_max` | 2 | 暫定（天井の値の一時の読み失敗で `goto` を出し直す回数） |
| `panel_turn_settle_ms` | 500 | 暫定（旋回の済みのあと向きが落ち着くのを待つ。sim の揺り戻しは 0.5 s ほど） |
| `panel_reaim_max` | 3 | 暫定（1 点で向き直しの段へ戻ってよい回数。§2.3 の `AIM` の行） |
| `panel_clear_retry_ms` | 3000 | 暫定（腕の範囲の問い合わせの答えを待つ間。越えたら出し直す。§2.2。2026-12-10 `WP-PANEL-12`） |

---

## 6. アームの制御器の偽物と sim

- **測定の流れの結果に `cover` を足す**（「測る点に排気口のカバーがあって当てなかった」）。[-arm.md](DetailedDesign-arm.md) §13.1 の `meas.result` の値に足すが、**カバーとみなす基準はアームの制御器の側で後で決める**（`FK-V6`）。ファームはまだ `cover` を出さない。本システムの口（`ArmCtlStatus.meas_result`）は受けられるようにする。
- **偽物 `fk_sim.fake_arm`**: `/ws/pc` を話す WebSocket のサーバ（`hello`・`ping`・`goto`・`measure`・`stop`・`stow_confirm` を受け、状態を 100 ms ごとに配信。欄はファームと同じ）。`goto` は `fake_arm_move_s` 秒で `deployed`／`stowed`。`measure` は `lower` → `saved` → `raise_back` を各 `fake_arm_phase_s` 秒で進めて `done`（昇降機は動かさない）。**`cover` を返す回数を設定で選べる**（カバーの流れを sim で通すため）。`meas_ready` は `true`。
- **カバーを場所で判定する（2026-12-13 `WP-PANEL-13`）**: 回数の選び（上）だけでは、どの点がカバーに当たるかが実物と合わない（実物のカバーは四隅の点にかかることがある。大きさは現場再現版のシーンにだけ書く）。そこで偽物は、シーンの記述に `covers`（[-sim.md](DetailedDesign-sim.md) §2）があれば、`measure` を受けたときの**機体の真の位置**（Gazebo の `/get_entity_state`。描画サービスと同じ取り方）から測定器の先の位置（機体の中心から向きの方へ `fake_arm_tip_forward_m` ＝ 1.76 m）を出し、**先の円（半径 `fake_arm_tip_radius_m` ＝ 0.02 m）がどれかのカバーの天板の長方形にかかれば `cover` を返す**。位置が取れないときはかからない扱いにして 1 回だけ警告を出す。回数の選びはそのまま残し、どちらかが当たれば `cover`。
- sim の一式（`fk_ws/sim`）に、偽物を `sim_fk` の中で立てる選び（既定は今までどおり腕なし・`mechanism_bypass: true`）を足す。選んだときは `mechanism_bypass: false`・`arm_ctl_host`／`arm_ctl_port` を偽物へ向ける。

---

## 7. 試験

- **純関数**: `panel_points`（訪問ごとの表の 4 行・名前と座標を手で書く）・`point_stand`（`s_r` と向き・届かない 2 つ）・「十分に上げる」高さ・関門の各行（通る直前と通らない側）。
- **状態機械**（偽の th・昇降機・腕の制御器で `PanelWorker.step()` を回す）: 5 点の一通り（点ごとの旋回の角度と並進の向き・距離を座標で確かめる）・`ALIGN` で中心線からのずれを直す／直さない・両側が塞がって `SKIPPED`・`ALIGN` の並進の拒否で `SKIPPED`・`cover` で下げて測り直す／限りで `cover`／th の拒否で `cover`・`not_reached`・`no_contact`・`not_ready` で先へ進む・止まる条件のそれぞれ（昇降機と腕へ `stop`）・一時停止から続ける（`MEASURE` の途中なら上げ戻してから）・中止で格納して `CANCELLED`・格納の側が塞がって反対の側・背面側で `center` を足す／足さない。
- **`Runner` との配線**: `mechanism_bypass: false` で `PanelWorker` が作られ、`AT_PANEL` で `start_work` が呼ばれ、`DONE` の `points` が記録に載る。`true` では今までどおり。
- **sim**（実装管理担当）: 偽物を入れた一式で、1 面の盤を 5 点測って次へ進む・カバーの流れ・背面側へ回って残りの 2 隅。
- **実装管理担当の変異チェック**: 腕を起こしたあとの旋回・並進の関門の高さの条件を外す・両側が塞がっても進む・`cover` の限りの比較を外す・止まるときの昇降機の `stop` を外す・`point_stand` の `√` の中の `t²` を外す、で落ちること。

---

## 8. 作業パケット

| パケット | 中身 | 依存 |
| --- | --- | --- |
| **WP-PANEL-01** | §1〜§5 の全部（純関数・`PanelWorker`・関門・`ArmResult.points`・`Runner` の記録・`auto_runner` の配線・値）と §7 のホストの試験。`ArmCtlStatus` が `cover` を受ける | `WP-AUTO-34` |
| **WP-PANEL-02** | §6 の偽物と sim の選び・コンテナの結合試験（`fake_th` と偽物で 1 面を 5 点） | WP-PANEL-01 |
| **WP-PANEL-03** | §2.2 の昇降機の口の `goto` の決まり（`WsLiftPort`・`FakeLift`・`PanelWorker`・`WitnessRunner`）と §3 の点ごとの上げ直し。WP-PANEL-02 の結合試験の継ぎ目を外せるようにする | WP-PANEL-01 |
| **WP-PANEL-12** | §2.2 の「腕の範囲の問い合わせ」（`ADJUST` の間は出さない・`panel_clear_retry_ms` で出し直す・古い id の答えを使わない）と値 1 つ（2026-12-10） | WP-PANEL-11 |
| **WP-PANEL-13** | §6 の「カバーを場所で判定する」（偽物・シーンの記述の `covers` の読み・sim の一式の配線）（2026-12-13） | WP-PANEL-12 |
| **WP-PANEL-14** | §3 の点ごとの上げ直しを、格納へ向く前（`TURN_STOW` の頭）にも入れる（2026-12-13） | WP-PANEL-13 |
| **WP-PANEL-16** | §2 の `ALIGN` の行の 2026-12-14 の文（後ろ側の目標へは反対向きに回って後ろへ進む・締め切りを動きごとに数え直す）（2026-12-14） | WP-PANEL-15 |
| **WP-PANEL-17** | 四隅の狙いを内側 150 mm にする（2026-12-28 ユーザー決定。Spec.md §1.3）。`corner_inset_m` を 0.10 → 0.15（`core.Params` の既定値と `params.yaml` の両方。既定値を縛る試験も直す）。`panel_points`・`needs_back` の式は変えない | WP-PANEL-16 |
