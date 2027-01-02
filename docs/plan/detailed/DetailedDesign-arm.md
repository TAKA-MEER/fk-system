# 詳細設計 — アームの制御器のファーム（腕を起こす・格納する）

spec [Spec-arm.md](../spec/Spec-arm.md) §1・§3 の実装。機構の案は [arm.md](../arm.md)（spec ではない）。
**状態: 2026-12-04 初版。同日、画面の操作・電源・展開位置のスイッチ・使えるピンをユーザーの決定で直した。最初の版は「腕の画面から手動で腕を起こす・格納する」まで**（2026-12-04 ユーザー決定）。
測定と本システムからの指示は §13 で足した。本システムの非常停止の無線はまだ無い。
**2026-12-05: 付いている機器の切り替え（§11）と先端の手動操作（§12）を足した**（spec §4。ハードウェアが段階的に組み上がるので先回りして作る。ユーザー決定）。
**2026-12-06: 本システムからの指示と測定の流れ（§13）を足した**（spec §5。ss が無い間のお立会試験の仮の流れ。ユーザー決定）。
**2026-12-07: ファームのネットワーク経由の更新（§15）を足した**（spec §6。ユーザー決定）。

- **`FD-6`: 機器名に依存しない。**ドライバ・センサの違いは `hal` に閉じ込め、判定（`arm_core`）は機器を知らない。
- 昇降部との取り決めは hve [DetailedDesign-protocol-arm.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-protocol-arm.md)（確かめ済み。hve `WP-LIFT-18` で昇降部に入った）。ここでは写さず、アームの制御器が守ることだけ書く。

---

## 0. 結論

| 項目 | 案 |
| --- | --- |
| 道具 | **hve の昇降部と同じ**: PlatformIO・`espressif32@7.0.1`・`esp32dev`・Arduino。画面は `web/` を gzip して埋め込む（hve `firmware/lift/scripts/embed_web.py` と同じ形）。試験は `env:native`（Unity） |
| 置き場 | `firmware/arm/`（[-names.md](DetailedDesign-names.md) §7） |
| 判定 | `lib/arm_core/`（Arduino を含まない純粋な C++）。**ドラムの出力・止める判定・状態の移り・基準合わせの計算はすべてここ**で、`native` の試験で縛る |
| 制御 | 目標の角度へ。台形の加速 → 一定 → 近づいたら比例で減速 → 不感帯で停止。保持はモータを切ってドラム（ウォームギヤ）に任せ、ずれが閾値を越えたら戻す（§3） |
| 出力の上限 | **デューティ 50 %**（24 V で 12 V 相当。`ARM_DUTY_MAX`）。コードの定数で、画面からは上げられない |
| 止める条件 | spec §3 の条件（§4 の 8 つの理由）。止めたら `FAULT` に入り、モータを切る。解くのは腕の画面の「解除」だけ |
| 画面 | **基本は「展開」「格納」の切り替え**（押すと目標まで動く。「止める」で止まる）。**予備に押している間だけ動くボタン**（`hold` を 100 ms ごとに送り、300 ms 来なければ止める）。画面との接続が切れたら（`ping` が 1000 ms 来ない）どちらでも止める。基準合わせ・非常停止・解除（§5） |
| 付いている機器 | **腕の画面で機器ごとにオン／オフ**（NVS に保存。初めては全部オン）。付いていない機器の判定は外し、代わりの守りを入れる（§11） |
| 先端 | 28BYJ-48＋ULN2003 を押している間だけの寸動で上下。下げる向きは接触で止める。距離計 GP2Y0E03 は表示だけ（§12） |
| 本システム（2026-12-06） | `/ws/pc` で本システムの指示（展開・格納・測定・止める）を受ける。**測定の流れ**: 距離計で決めた距離まで昇降機を大まかに下げる → 先端を接触まで下げる → 下げた分だけ上げる → 昇降機を上げ戻す（§13） |
| 昇降部 | `/ws/module` に `role: arm` で繋ぎ、`arm` を 100 ms ごとに送る。**格納位置から起こす前に `state.arm` が `link: true`・`out: true` になるのを待つ**（§6） |

---

## 1. 機器と配線（仮）

**ピンは基板の配線図（2026-12-06 ユーザー提示。ESP32 DevKit を載せたユニバーサル基板）に合わせた。**配線を替えたら `src/config.h` だけを直す。先端のピンは §12.1。
**載っているモジュールは ESP32-WROVER（PSRAM 付き）**（2026-12-15 実機で判明）。`16`・`17` は使えない（§1.1）。

| もの | つなぎ方 | ピン | 備考 |
| --- | --- | --- | --- |
| モータドライバ（いまは MD10C） | PWM と向き | PWM `GPIO19`・DIR `GPIO18` | LEDC 20 kHz・10 bit。**起動時は PWM を 0 にしてから DIR を出力にする** |
| 腕の角度（ロータリポテンショメータ） | アナログ | `GPIO34`（ADC1） | **ADC2 のピンは Wi-Fi と同時に使えないので ADC1（GPIO32〜39）に限る**。11 dB 減衰 |
| 格納位置のスイッチ | デジタル | `GPIO25`（腕のリミットスイッチのコネクタの 1 番ピン） | **NC（常時閉）で配線し、断線を「押された」と読む**（安全側。`ARM_SW_ACTIVE_OPEN`）。内部プルアップ |
| 展開位置のスイッチ（起こし過ぎ） | デジタル | `GPIO26`（同 2 番ピン。3 番ピンは GND） | 同上。**水平を少し越えた位置（ストッパーより手前）で押されるように付ける**（2026-12-04 ユーザー決定） |

- 34〜39 は入力専用でプルアップが無いので、スイッチには使わない。
- **モータの 24 V は機体の電源で、機体の非常停止ボタンで切れる**（2026-12-04 ユーザー決定）。**アームの制御器もこの 24 V を 5 V に下げて取るので一緒に切れ**（2026-12-15 ユーザー決定。電池をやめた）、ドラムはその場で保つ。解くと起き直し、自分からは動かない。

### 1.1 使えるピン（配線しやすいものを選ぶため。`esp32dev`＝ESP32-WROOM-32 の場合）

| 用途 | 使えるピン | 理由・注意 |
| --- | --- | --- |
| **腕の角度**（アナログ入力） | `32`・`33`・`34`・`35`・`36`(VP)・`39`(VN) | ADC1 だけ（ADC2＝`0,2,4,12〜15,25〜27` は Wi-Fi と同時に使えない） |
| **スイッチ 2 つ**（内部プルアップの入力） | `4`・`13`・`14`・`16`・`17`・`18`・`19`・`21`・`22`・`23`・`25`・`26`・`27`・`32`・`33` | `34〜39` は内部プルアップが無い（外付けの抵抗を付ければ使える） |
| **ドライバの PWM・DIR**（出力） | `4`・`13`・`16`・`17`・`18`・`19`・`21`・`22`・`23`・`25`・`26`・`27`・`32`・`33` | 起動の瞬間にパルスが出る `1`・`3`・`5`・`14`・`15` は避ける（モータが一瞬回りうる） |
| **使わない** | `6〜11`（内蔵のフラッシュ）・`0`・`2`・`12`・`15`（起動のモードを決めるピン。`12` は起動時に High だと起動しない）・`1`・`3`（USB のシリアル） | — |

- `16`・`17` は WROVER（PSRAM 付き）では使えない。**いまの基板は WROVER なので外す**（2026-12-15。先端の IN2・IN3 をここに当てて信号が出なかった）。
- **先端のピンの候補は §12.1.1**（2026-12-06。先端の上下は 28BYJ-48＋ULN2003 の 4 本、接触のスイッチ 1 本、距離計は I2C の `21`・`22`）。
- MD10C の入力は 3.3 V の信号で動く。
- 向き: `DIR=1` で巻き取る（腕が起きる）を仮とし、`ARM_DIR_RAISE` で反転できる。**実機の最初の通電は、腕を外すか線を緩めて、向きを確かめてから**（`docs/使い方.md` に書く）。

---

## 2. 角度と基準合わせ

- 角度は **0° = 真下に垂れた、90° = 水平** とする。
- 2 点で直線にする: **格納位置**（格納位置のスイッチが押されている。角度は `stow_angle_deg`、仮 30°。人が測って画面で入れる）と **水平**（人が水準器で合わせ、ストッパーに当たっていない所）。
  それぞれ画面の「今を格納位置にする」「今を水平にする」で生の ADC 値を記録し、NVS に保存する。
- **基準合わせが済んでいない（NVS に無い・2 点の差が `ARM_CAL_MIN_SPAN` 未満）間は、角度で動かない。**画面の寸動（§5）だけを、最小のデューティで受ける。止める条件のうち角度に依らないもの（スイッチ・時間切れ・非常停止）は効く。
- 読み: 5 回の中央値 → 指数移動平均（`ARM_ANGLE_EMA`）。生の値が `ARM_ADC_RAIL_LO`／`HI` の外なら、**角度の検知の故障**（線が外れた・短絡）。

---

## 3. 動かし方（`arm_core` の `drum_step`）

入力: 目標の角度・今の角度・前回の出力・経過時間。出力: デューティ（符号つき。正で起こす）。

1. 誤差 `e = 目標 − 今`。`|e| ≤ ARM_DEADBAND_DEG` なら **0**（到着）。
2. 大きさ: `ARM_DUTY_MAX` と `ARM_DUTY_MIN + (ARM_DUTY_MAX − ARM_DUTY_MIN) · |e| / ARM_SLOW_ZONE_DEG` の小さい方（近づいたら比例で減速）。
3. 加速の上限: 前回から `ARM_DUTY_RAMP_PER_S` 以上は増やさない（減らすのは即時）。
4. 向きの先のスイッチが押されていれば 0（§4 の止める条件にもなる）。

保持（`HOLD`）: モータを切る。`|e| > ARM_REHOLD_DEG` になったら `MOVING` に戻して目標へ戻す。
格納は「格納位置の角度まで動かし、`stow_angle_deg + ARM_STOW_CREEP_DEG` より下では `ARM_DUTY_MIN` で、格納位置のスイッチが押されるまで下ろす」。**格納では不感帯で止めない**（スイッチが基準の角度より下で押されることがある。行き過ぎて角度が下がっても上へ戻さず、下ろし続ける。下がり過ぎは `SW_MISMATCH` が止める）。
**加速の上限は向きによらず効く**（0 から下ろし始めるときも、向きが変わるときも。向きが変わるときは一度 0 を通す）。
**上限・最小・減速を始める誤差は、起こす向きと下ろす向きで別の値にする**（2026-12-07 ユーザー: 展開・格納を今の倍くらいの時間に。実機で、下ろす向きは重力で速くなり、45° より下では同じデューティでも毎秒約 60° になって格納位置の当たりで跳ね返った）。2. の式の `ARM_DUTY_MAX`・`ARM_DUTY_MIN`・`ARM_SLOW_ZONE_DEG` を、起こす向きは `ARM_DUTY_MAX_RAISE`・`ARM_DUTY_MIN`・`ARM_SLOW_ZONE_DEG`、下ろす向き（格納と、展開の途中から下げる動き）は `ARM_DUTY_MAX_LOWER`・`ARM_DUTY_MIN_LOWER`・`ARM_SLOW_ZONE_LOWER_DEG` に置き換える。格納の最後の低速区間は `ARM_DUTY_MIN_LOWER`。**`ARM_DUTY_MAX`（0.50）はどの向きでも越えない絶対の上限のまま**。寸動は今のまま `ARM_DUTY_MIN`。

## 4. 止める条件（`arm_core` の `check_faults`）

**どれも、モータを切って `FAULT` に入り、理由を残す。**自分から動き直さない（spec §3）。
格納する向きで格納位置のスイッチが押されたのは**到着**（止めて `IDLE`）。それが格納位置の角度より上で起きたら `SW_MISMATCH`。

| 理由 | 条件（値は §8） |
| --- | --- |
| `LIMIT_DEPLOY` | 展開位置のスイッチが押された（起こし過ぎ）。**起こす向きの出力はその時点で 0** |
| `ANGLE_RANGE` | 生の値がレールの外、または角度が `[ARM_ANGLE_MIN, ARM_ANGLE_MAX]` の外 |
| `ESTOP` | 画面の非常停止（後の版で本システムの非常停止も） |
| `STALL` | デューティが `ARM_DUTY_MIN` 以上のまま `ARM_STALL_WINDOW_MS` の間に角度の変化が `ARM_STALL_MIN_DEG` 未満 |
| `TIMEOUT` | 1 回の動き（押し始めから、または保持から戻し始めてから）が `ARM_MOVE_TIMEOUT_MS` を越えた |
| `SW_MISMATCH` | 格納位置のスイッチが押されているのに角度が `stow_angle_deg + ARM_SW_TOL_DEG` より上／展開位置のスイッチが押されているのに角度が `90 − ARM_SW_TOL_DEG` より下／**格納位置のスイッチが離れていて、角度が `stow_angle_deg − ARM_SW_TOL_DEG` より下**（スイッチの故障） |
| `LIFT_LINK` | 起こす向きに動いている間に、昇降部の `state.arm.link` が `true` でなくなった・`state` が `ARM_LIFT_STATE_TIMEOUT_MS` 届かない（§6。**格納する向きでは止めない**） |
| `UI_LINK` | 押している間だけ動く操作（寸動も）で `hold`／`jog` が `ARM_UI_HOLD_TIMEOUT_MS` 届かない／**どの操作でも、動いている間に画面の `ping` が `ARM_UI_LINK_TIMEOUT_MS` 届かない**（画面との接続が切れた） |

`UI_LINK` と「手を離した」は `FAULT` にしない（止めて `IDLE` に戻る。通常の止め方。`HOLD` に戻すとずれで動き出すため）。
**`SW_MISMATCH`・`ANGLE_RANGE` は動いていないとき（`IDLE`・`HOLD`）も毎周期確かめる。**`LIMIT_DEPLOY` は起こす向きの出力が出ているときだけ（止まっていて押されているのは `SW_MISMATCH` の側で見る）。`HOLD` の間は画面の `ping` を見ないが、ずれを戻し始めたら見る（画面が切れていれば戻さずに止まる）。

## 5. 状態と腕の画面

状態: `BOOT` → `IDLE`（格納位置） ⇄ `PRECHECK`（昇降部の確かめ待ち） → `MOVING` ⇄ `HOLD`、どこからでも `FAULT`・`ESTOP`。

**画面**（腕の制御器が配信する。`/` と `/ws/ui`）:

| 操作 | 送るもの | 振る舞い |
| --- | --- | --- |
| **展開**（基本。1 回押す） | `{"t":"goto","pos":"deploy"}` | 目標 90° へ、着くまで動く。格納位置からなら先に §6 の確かめ。着いたら保持 |
| **格納**（基本。1 回押す） | `{"t":"goto","pos":"stow"}` | 目標 格納位置へ、格納位置のスイッチが押されるまで動く。§6 の確かめは通さない |
| 起こす（予備。押している間） | `{"t":"hold","dir":"raise"}` を 100 ms ごと | 目標 90° へ。格納位置からなら先に §6 の確かめ。離すと止まり保持 |
| 格納する（予備。押している間） | `{"t":"hold","dir":"stow"}` | 目標 格納位置へ。§6 の確かめは通さない |
| （画面が常に送る） | `{"t":"ping"}` を 200 ms ごと | 画面との接続の確かめ（`UI_LINK`） |
| 寸動 ↑／↓（押している間） | `{"t":"jog","dir":"raise"\|"stow"}` | 起こす向きは `ARM_JOG_DUTY_RAISE`、下ろす向きは `ARM_JOG_DUTY_LOWER` で（§8。2026-12-10 に `ARM_DUTY_MIN` から下げた）。基準合わせ用。起こす向きは §6 の確かめを通す |
| 止める | `{"t":"stop"}` | すぐ止める（`FAULT` にしない） |
| 非常停止 | `{"t":"estop"}` | `ESTOP`。解除まで何も動かさない |
| 解除 | `{"t":"clear","seq":n}` | `FAULT`／`ESTOP` を解く（`seq` は状態が載せる番号。古い押下で解かない。hve の確認と同じ考え） |
| 今を格納位置にする／今を水平にする | `{"t":"cal","point":"stow"\|"level","stow_angle_deg":30}` | NVS に保存。格納位置は格納位置のスイッチが押されているときだけ受ける（**`stow_sw` がオフなら押されていなくても受ける**。§11.3） |

状態の配信（`/ws/ui` へ 100 ms ごと）: 状態・角度・生の値・2 つのスイッチ・デューティ・止めた理由・`seq`・基準合わせの有無・昇降部とのつながり（`link`・`out`）。

### 5.1 画面の並び（2026-12-16 `WP-ARM-13`。2026-12-08 の縦に並べた形をやめた）

spec [Spec-arm.md](../spec/Spec-arm.md) §8。骨格（`#stage`・`#app`・`#hdr`・`.run`・`.lookchange`・`.why`）と CSS は hve `firmware/lift/web/` から写した（hve `ee262ce`。作りの説明は hve [DetailedDesign-ui-th.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-ui-th.md) §1.1）。非常停止の板とボタンは th `th_ws/web_ui/src/shell/theme.css` の `.estop-plate`・`#estopBtn`。**送るもの・受け付けの判定（ファーム側）は変えない。**

| 場所 | 中身 |
| --- | --- |
| ヘッダ上段 | 画面名称・状態の札（`pillFor`。止まっていれば出さない） |
| ヘッダ下段 | 異常だけ（`headerAlerts`）: 更新中・切断・止めた理由（`FAULT`／`ESTOP`）と「解除」・付いていない機器。無ければ直近の異常を 3 分。右下に「腕の非常停止」 |
| 左の主表示 | 機体の図（`figurePose`）・機器の状態の一覧・知らせの帯（`bandFor`）・測定の流れの工程（`measSteps`） |
| 右列 | 腕の角度と先端の距離・トグル「格納する │ 停止する │ 展開する」・押している間だけ動くボタン（腕を起こす／格納する・先端を上げる／下げる） |
| 設定 | 基準合わせ（寸動もここ）・付いている機器・測定の記録・詳しい状態（前の「詳しい状態」の欄の全部） |

- **図の寸法**: 1 単位 5 mm。腕の支点は昇降機の下端で床から 1750 mm（腕の下端 1700 mm から。仮）・昇降機の動く量 845 mm・機体の中心から測定器まで 1760 mm。先端の伸びだけは実寸ではない（ストロークが未定 `FK-V1` なので、起動してからの歩数を `ARM_MEAS_TIP_MAX_STEPS` までで伸ばす目安）。
- **状態の配信に `lift_height_mm` を足す**（昇降部の `height_mm`。`height_ok` が偽・`state` が `ARM_LIFT_STATE_TIMEOUT_MS` より古い・まだ無いなら `null`）。**表示だけに使う。**配信の文字の置き場は 1024 → 1280（あふれると状態が 1 通も出ないため、いちばん長い状態で入ることを試験で縛る）。
- **押せないボタン**は `disabled` にせず `.dis`＋理由（`drumWhy`・`tipWhy`・`jogWhy`・`equipWhy`・`calWhy`）。押すと理由の吹き出しを出し、何も送らない。**「停止する」「腕の非常停止」は、切断と更新中のときだけ理由を出す。**
- `state` が 1000 ms 届かなければ切断とみなす（WebSocket が切れたと分かる前でも）。
- 押している間だけ動くボタンの止め方（`pointerup`・`pointercancel`・`pointerleave`・`blur`・ページが隠れた）は変えない。**画面を切り替えたときも止める**（前の「折りたたみを閉じたとき」の代わり）。
- **基準合わせが済んでいなければ、最初に状態を受けたとき設定の「基準合わせ」を開く**（その後は人の操作を上書きしない）。
- 上の純関数は `web/tests/web.test.js`、はみ出し・押す的の大きさ・押して送る JSON は `web/tests/check_screen.js`（ブラウザ。偽の WebSocket）で縛る。

## 6. 昇降部とのつながり

hve [DetailedDesign-protocol-arm.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-protocol-arm.md) のとおり。アームの制御器が守ること:

- `th-rpi-ap` に STA で繋ぎ、`hve-lift.local`（引けなければ `secrets.h` の IP）の `/ws/module` へ。`hello` は同文書 §2.1 の形（`name: "fk-arm"`・`role: "arm"`・`ceiling_sensor: false`）。切れたら繋ぎ直す。
- **`{"t":"arm","out":…}` を 100 ms ごとに送り続ける。**`out: false` は「格納位置のスイッチが押されていて、`IDLE` にいる」ときだけ。`PRECHECK` に入った時点で `true`。スイッチと角度が食い違う・起動直後は `null`。
- **起こす向きの動きは、どこから始めても、昇降部の `state.arm.out` が `true` でなければ `PRECHECK` を通す**（格納位置からに限らない。途中で止まったあと・起き直したあとに起こすときも、昇降部が覚えたことを確かめてから。2026-12-04 実装の確かめで足した）。**起こしている間は `link` に加えて `out == true` も見る**（`false`／`null` なら `LIFT_LINK`）。
- **`PRECHECK`**: `out: true` を送り始め、`state.arm.link == true && state.arm.out == true` を受けたら `MOVING` へ。`ARM_PRECHECK_TIMEOUT_MS` のうちに来なければ動かさず `IDLE` に戻し、画面に「昇降部が腕を覚えていない」と出す（`FAULT` にはしない）。
- 昇降機を動かす命令（`hold`・`goto`）は、測定の流れ（§13.2）の中でだけ送る（2026-12-06）。

## 7. ファイル

| パス | 中身 |
| --- | --- |
| `firmware/arm/platformio.ini` | `env:esp32dev`・`env:native`（hve と同じ版） |
| `firmware/arm/lib/arm_core/` | `drum_step`・`check_faults`・状態機械 `ArmMachine`・基準合わせ・角度の読み（中央値＋平均）・画面と昇降部の JSON の読み書き |
| `firmware/arm/src/config.h` | §1 のピン・§8 の値 |
| `firmware/arm/src/hal_esp32.*` | LEDC・ADC・スイッチ・NVS |
| `firmware/arm/src/main.cpp` | 10 ms の制御の周期・Wi-Fi・`/ws/ui`・`/ws/module` |
| `firmware/arm/include/secrets.h.example` | SSID・パスワード・昇降部の IP（`secrets.h` は git に入れない） |
| `firmware/arm/web/` | 画面（`index.html`・`app.js`・`style.css`） |
| `firmware/arm/scripts/embed_web.py` | 画面の埋め込み（hve から写す。写したことと元のコミットを先頭に書く） |
| `firmware/arm/test/` | `native` の試験 |

## 8. 値（すべて仮。実機で決める）

| 名前 | 値 | 意味 |
| --- | --- | --- |
| `ARM_DUTY_MAX` | 0.50 | 24 V → 12 V。**上げない** |
| `ARM_DUTY_MIN` | 0.30 | 動き出す最小（実機で合わせる。2026-12-06 に 0.15 では寸動で腕が動かなかったので上げた）。起こす向きと寸動 |
| `ARM_JOG_DUTY_RAISE` | 0.25 | 寸動の起こす向き（2026-12-10 ユーザー: 寸動の出力をもう少し下げる。0.15 では動かなかった〈`ARM_DUTY_MIN` の行〉ので、動かなければ実機で上げる） |
| `ARM_JOG_DUTY_LOWER` | 0.15 | 寸動の下ろす向き（同上。下ろす向きは重力で動く。`ARM_DUTY_MIN_LOWER` 0.20 より下げた） |
| `ARM_DUTY_MAX_RAISE` | 0.34 | 起こす向きの上限（2026-12-07 実機で決めた。0.50 で毎秒約 40°、0.38 で約 25〜30°、0.34 で約 20°。動き出すのは 0.33〜0.34 なので、これより下げると動き出さないおそれ） |
| `ARM_DUTY_MAX_LOWER` | 0.26 | 下ろす向きの上限（2026-12-07 実機で決めた。0.30 で 90°→29° を 3.1 秒、0.26 で 3.55 秒。最初の 0.50 の 1.9 秒の約 2 倍） |
| `ARM_DUTY_MIN_LOWER` | 0.20 | 下ろす向きの最小と格納の最後の低速区間（重力が手伝う） |
| `ARM_DUTY_RAMP_PER_S` | 1.0 | 0 → 50 % を 0.5 s |
| `ARM_SLOW_ZONE_DEG` | 15 | 減速を始める誤差 |
| `ARM_SLOW_ZONE_LOWER_DEG` | 30 | 下ろす向きの減速を始める誤差（45° より下で重力で速くなるため広げる） |
| `ARM_DEADBAND_DEG` | 1.0 | 到着 |
| `ARM_REHOLD_DEG` | 3.0 | 保持から戻し始める |
| `ARM_STOW_CREEP_DEG` | 5 | 格納の最後の低速区間 |
| `ARM_SW_TOL_DEG` | 8 | スイッチと角度の食い違いの許し |
| `ARM_ANGLE_MIN`／`MAX` | 0／100 | 角度の範囲 |
| `ARM_ADC_RAIL_LO`／`HI` | 40／4055 | 生の値のレール |
| `ARM_CAL_MIN_SPAN` | 300 | 2 点の生の値の最小の差 |
| `ARM_ANGLE_EMA` | 0.3 | 平均の重み |
| `ARM_STALL_WINDOW_MS`／`ARM_STALL_MIN_DEG` | 1500／1.0 | 角度が変わらない |
| `ARM_MOVE_TIMEOUT_MS` | 20000 | 1 回の動きの上限 |
| `ARM_UI_HOLD_TIMEOUT_MS` | 300 | 画面の `hold` の途切れ |
| `ARM_UI_LINK_TIMEOUT_MS` | 1000 | 画面の `ping` の途切れ（接続が切れた） |
| `ARM_PRECHECK_TIMEOUT_MS` | 3000 | 昇降部の確かめ待ち |
| `ARM_LIFT_STATE_TIMEOUT_MS` | 2500 | 昇降部の `state` の途切れ（**2026-12-07 ユーザー決定で 1000 → 2500**。昇降部 → 腕の WebSocket は、腕を止めていても 1〜2 分に 1〜3 回、TCP の再送で 1.15〜1.8 秒詰まる。1000 では 1 回の詰まりで起こしている途中に `LIFT_LINK` で止まった。代わりに、本当に切れたときに止まるのが最大 2.5 秒遅れる（その間、腕は毎秒約 20° 起き続ける）） |
| `ARM_ARM_PERIOD_MS` | 100 | `arm` を送る周期（hve `LIFT_ARM_PERIOD_MS` と同じ） |

## 9. 試験（`pio test -d firmware/arm -e native`）

**本番の経路を縛る**（`CLAUDE.md`）: `ArmMachine::step()`（制御の周期で呼ばれる 1 つの入口）に入力を与え、出力のデューティと状態を見る形で書く。純関数だけの試験で済ませない。

- `drum_step`: 不感帯で 0・減速・上限 50 % を越えない・加速の上限・向きの先のスイッチで 0。
- 止める条件の 8 つの理由を、それぞれ**起きる直前と起きた時点**で（閾値の境界）。`FAULT` のあと、解除までどの入力でもデューティが 0。
- `PRECHECK`: `state.arm` が来ない・`out: false` のまま・`link: false` → 動かない。来たら動く。格納する向きは確かめを通さない。起こす途中で `link` が落ちたら止まる、格納の途中では止まらない。
- `arm` の `out` の 3 つの値（`IDLE` で格納位置のスイッチ → `false`、`PRECHECK` 以降 → `true`、起動直後・食い違い → `null`）。
- `goto` で着くまで動いて保持する（展開）・格納位置のスイッチで止まる（格納）。動いている間に `ping` が途切れたら止まる（`goto` でも `hold` でも）。
- `hold` の途切れで止まる。基準合わせが無い間は角度で動かない。
- 解除の `seq` が古ければ解かない。

**実装管理担当の変異チェック**（最低 2 件）: `ARM_DUTY_MAX` の上限の適用を外す・`check_faults` の結果を `step()` で無視する・`LIFT_LINK` の向きの条件を反転する、のどれかで試験が落ちること。

結合の確かめ（手で）: hve の偽の昇降部 `tools/fake_lift_server.py`（`role: arm` に対応済み）に繋ぎ、`PRECHECK` を通ること・偽の昇降部を止めると起こす向きで止まること。

## 10. 作業パケット

| WP | 中身 | 依存 |
| --- | --- | --- |
| `WP-ARM-01` | `firmware/arm/` の骨格（`platformio.ini`・`config.h`）と `lib/arm_core/` 全部（§2〜§6 の判定・JSON の読み書き）と `native` の試験（§9）。**ESP32 の部分は書かない** | — |
| `WP-ARM-02` | ESP32 の部分（`hal_esp32`・`main.cpp`・Wi-Fi・`/ws/ui`・`/ws/module`）と画面（`web/`・埋め込み）。`pio run -e esp32dev` が通ること。`docs/使い方.md`（腕の節: 最初の通電で向きを確かめる・基準合わせ・押している間だけ動く・解除）を作る | 01 |
| `WP-ARM-03` | 付いている機器の切り替え（§11）: `arm_core` の構成と判定の切り替え・NVS・画面の欄・`docs/使い方.md`。試験は §11.4 | 02 |
| `WP-ARM-04` | 先端（§12）: `arm_core` の先端の判定と励磁の順・ステッピングの HAL（タイマ）・接触のスイッチ・距離計（I2C）・画面の欄・`docs/使い方.md`。試験は §12.5 | 03 |
| `WP-ARM-05` | 本システムとの口 `/ws/pc` と測定の流れ（§13）: `arm_core` の `MeasureMachine`・昇降部への `hold`・`goto`・`PC_LINK`・状態の欄・画面の表示・試験・`docs/使い方.md` | 04 |
| `WP-ARM-06` | 中間発表までの特例（§14） | 05 |
| `WP-ARM-07` | ファームのネットワーク経由の更新（§15） | 06 |
| 実機の確かめ | 配線のあと、向きの確認 → 基準合わせ → 寸動 → 起こす・格納（偽の昇降部、次に実機の昇降部）。値（§8）を合わせる。**付いている機器を、いまのハードウェアに合わせて切り替えてから** | 02・配線 |

---

## 11. 付いている機器の切り替え（spec §4）

### 11.1 構成

`arm_core` に構成 `ArmEquip` を置く（5 つの真偽。機器名は持たない）:

| 欄 | 機器（いま） | 既定 |
| --- | --- | --- |
| `stow_sw` | 格納位置のスイッチ | オン |
| `deploy_sw` | 展開位置のスイッチ | オン |
| `tip_drive` | 先端の上下（§12） | オン |
| `tip_contact` | 先端の接触のスイッチ（§12） | オン |
| `tip_range` | 先端の距離計（§12） | オン |

- **ドラムと腕の角度は常に付いているものとする**（欄を持たない）。
- NVS（`ARM_NVS_NAMESPACE`、鍵 `equip`。5 ビットの整数）に保存する。**無い・読めないときは全部オン**（spec §4）。知らないビットは無視する。
- `ArmMachine` は構成を毎周期の入力として見る（`set_equip()`）。HAL はピンを読み続けてよいが、**オフの機器の読みは判定に入れない**（`step()` の入口で「押されていない」に置き換える。本番の経路で効かせる）。

### 11.2 切り替えの受け付け

- 画面から `{"t":"equip","stow_sw":true,"deploy_sw":false,"tip_drive":false,"tip_contact":false,"tip_range":false}`（**5 つ全部そろったときだけ**受ける。欠けたら読めない扱い）。
- **受けるのは、ドラムの出力が 0 で状態が `PRECHECK`・`MOVING` でなく、先端も動いていないときだけ**（`BOOT`・`IDLE`・`HOLD`・`FAULT`・`ESTOP` で受ける）。受けなかったときは状態の配信の `equip_rejected` を 1 秒間 `true` にする。
- 受けたら NVS に書き、次の周期から効かせる。**`FAULT`・`ESTOP` は解かない**（解くのは「解除」だけ）。

### 11.3 オフにしたときの判定の変わり方

| オフにした機器 | 外す判定 | 代わり |
| --- | --- | --- |
| `stow_sw` | 格納位置のスイッチの `SW_MISMATCH`（2 つとも）・格納のスイッチでの到着・基準合わせ「今を格納位置にする」のスイッチの条件 | **格納は角度で止める**: `stow_angle_deg + ARM_DEADBAND_DEG` 以下に入ったら止めて `IDLE`（§3 の「格納では不感帯で止めない」の例外）。**昇降部へ送る `out` は `false` にしない**（`IDLE` でも `null`。`PRECHECK` 以降は今までどおり `true`）。**格納位置からとみなす判定は無いので、起こす向きは常に §6 の確かめを通す**（今の作りでも `out` が `true` でなければ通す）。**基準合わせ「今を格納位置にする」はスイッチを見ずに受ける**（人が目で格納位置にあることを確かめて押す。2026-12-06 ユーザー決定。スイッチ無しで基準合わせができず、寸動しか使えなかったため） |
| `deploy_sw` | 展開位置のスイッチの `LIMIT_DEPLOY`・`SW_MISMATCH` | **起こす向きの出力が出ているときに角度が `90 + ARM_OVER_RAISE_DEG` を越えたら、新しい理由 `OVER_RAISE` で `FAULT`**（起こす向きの出力はその時点で 0）。`ANGLE_RANGE`（`ARM_ANGLE_MAX`）はこれとは別に今までどおり効く |
| `tip_*` | §12 の該当する操作・表示 | §12 |

- `ARM_OVER_RAISE_DEG`: 5（仮。展開位置のスイッチの位置と同じくらい）。`ARM_OVER_RAISE_DEG < ARM_ANGLE_MAX − 90` を `static_assert` で縛る。

### 11.4 画面と試験

- **状態の配信**に `equip`（5 つの真偽）・`equip_full`（全部オンか）・`equip_rejected` を足す。
- **画面**: 設定の「付いている機器」（5 つのチェックと「切り替える」。押すと 5 つ全部を送る。チェックの初期値は配信された `equip`）。**`equip_full` が `false` の間は、ヘッダの下段に「付いていない機器: …」を黄の地で出し続ける**。`PRECHECK`・`MOVING`・先端が動いている間は「切り替える」を押せなくする（受け付けの判定はファーム側。画面は補助）。
- **試験**（`ArmMachine::step()` を通す。§9 と同じ考え）: 各機器をオフにしたとき (a) 外す判定が効かない（例: `stow_sw` オフで格納位置のスイッチが押されたまま角度が上でも `SW_MISMATCH` にならない）、(b) 代わりが効く（`stow_sw` オフで格納は角度で `IDLE`・`IDLE` の `out` が `null`／`deploy_sw` オフで `OVER_RAISE` の境界の直前と直後）、(c) オンに戻すと元の判定が効く。`equip` の受け付けが `MOVING`・`PRECHECK` で拒まれ、`FAULT` を解かない。読み書き: 欠けた `equip` を読まない・NVS の値が無いとき全部オン。
- **実装管理担当の変異チェック**: `step()` の入口でオフのスイッチを「押されていない」に置き換える行を外す・`stow_sw` オフで `out` に `false` を返す・`OVER_RAISE` の比較を反転する、のどれかで落ちること。

---

## 12. 先端（上下・接触・距離計）の手動操作（spec §4）

**この版は腕の画面からの手動操作と表示だけ。**測定（大まかに下げる・当てる）で使うのは測定の版。

### 12.1 機器と配線

**ピンは §1 と同じ基板の配線図に合わせた（2026-12-06）。**基板のコネクタは、ステッピングモータ（4 本）・先端のリミットスイッチ（2 本＋GND）・I2C 距離計。

| もの | つなぎ方 | ピン | 備考 |
| --- | --- | --- | --- |
| 先端の上下（28BYJ-48 ＋ ULN2003） | 4 相の出力 | IN1 `GPIO23`・IN2 `GPIO32`・IN3 `GPIO33`・IN4 `GPIO4`（2026-12-15 に IN2・IN3 を `17`・`16` から付け替えた。基板が WROVER で `16`・`17` から信号が出ないため。この順で回ることを実機で確かめた） | **起動時は 4 本とも Low**。止まっている間は励磁を切る（発熱。ボールねじと 1/64 の減速で保つ見込み。実機で確かめる） |
| 先端の接触のスイッチ | デジタル | `GPIO14`（先端のリミットスイッチのコネクタの 1 番ピン） | **NC で配線し、断線を「押された（接触）」と読む**（下げる向きが止まる側。`ARM_SW_ACTIVE_OPEN` と同じ扱い）。内部プルアップ |
| 機構を下げきったことのスイッチ | デジタル | `GPIO27`（同 2 番ピン。3 番ピンは GND） | **配線と `ARM_TIP_BOTTOM_PIN` だけ。ファームはまだ読まない**（2026-12-06 ユーザーが基板に足した。判定にどう効かせるかは未定） |
| 先端の距離計（GP2Y0E03） | I2C | SDA `GPIO21`・SCL `GPIO22` | アドレス `0x40`（7 bit）。距離はレジスタ `0x5E`・`0x5F` と シフト `0x35` から求める（データシートの式）。範囲外・読めないときは「無し」 |

- 28BYJ-48 の 5 V は ESP32 と同じ 5 V（機体の 24 V を降圧。機体の非常停止で切れる。2026-12-15 ユーザー決定）。ULN2003 の `−` は ESP32 の GND と共通にする。
- 向き: 「下げる」を正とする（2026-12-15 実機で正しい向きを確かめた）。**`ARM_TIP_DIR_DOWN` を `-1` にすると測定の流れの歩数の符号が合わない**（ImplementationPlan §6 #12）。向きを変えるときはピンの並びを逆にする。**最初の通電は、先端が何にも当たらない状態で向きを確かめてから**（`docs/使い方.md`）。

#### 12.1.1 ピンの候補（配線しやすいものを選ぶため。§1.1 と同じ `esp32dev`＝ESP32-WROOM-32 の場合）

**いまのピンは上の表（基板の配線図）。**配線で替えるときは下の候補から選び、`src/config.h` だけを直す。すでに使っているのは `19`・`18`（ドラムの PWM・DIR）・`34`（腕の角度）・`25`・`26`（格納位置・展開位置のスイッチ）。

| 用途 | 候補 | 選び方・注意 |
| --- | --- | --- |
| **先端の上下**（ULN2003 の IN1〜IN4。出力 4 本） | `4`・`13`・`16`・`17`・`23`・`27`・`32`・`33` | **`14`・`15`・`5`・`1`・`3` は起動の瞬間にパルスが出るので使わない**（コイルが一瞬励磁される）。DevKit の基板で隣り合うのは、左の列 `32`・`33`・`27`（＋`13`）と右の列 `17`・`16`・`4`。**`16`・`17` は WROVER（いまの基板）では使えない**（2026-12-15 に `32`・`33` へ付け替えた）。ULN2003 の入力は 3.3 V の信号で動く |
| **先端の接触のスイッチ**（内部プルアップの入力 1 本） | 上の残り（`4`・`13`・`16`・`17`・`23`・`27`・`32`・`33` のうち先端の上下に使わなかったもの）・`14` | `14` は入力なら使える（起動時のパルスは出力のときの問題）。`35`・`36`・`39` は内部プルアップが無いので、外付けの抵抗を付けるなら使える。NC で配線する |
| **先端の距離計**（I2C 2 本） | **`21`（SDA）・`22`（SCL）**（既定。推奨） | 既定のままなら `Wire.begin()` で済む。ほかの 2 本（出力が使えるピン）に替えるときは `Wire.begin(sda, scl)` で指定する。GP2Y0E03 は 3.3 V で動き、I2C の線にプルアップが要る（基板に無ければ 4.7 kΩ 程度を付ける） |
| （距離計の動作の許可 GPIO1。任意） | 3.3 V に直結（推奨）か、上の出力の残り 1 本 | GP2Y0E03 の GPIO1 は High で測る。ファームから切りたくなるまで直結でよい |
| （距離計のアナログ出力 Vout。使わない） | `35`・`36`・`39`（ADC1） | 設計は I2C で読む。I2C をやめるときの予備 |

- **いまの基板で全部をつなぐと、空きは `13`（と入力専用の `35`・`36`・`39`）。**`16`・`17` は WROVER なので使わない（2026-12-15）。

### 12.2 判定（`arm_core` の `TipMachine`）

入力: 時刻・画面の指示・接触のスイッチ・構成・腕の状態（`ArmMachine` の状態とドラムの出力）。出力: 向き（−1／0／+1）・数えた歩数。

- 画面: `{"t":"tip","dir":"up"|"down"}` を押している間 100 ms ごと。**`ARM_UI_HOLD_TIMEOUT_MS` 来なければ止める。画面の `ping` が `ARM_UI_LINK_TIMEOUT_MS` 来なくても止める**（ドラムと同じ）。`stop` で止める。
- **動かせるとき**: `tip_drive` がオン、かつ腕の状態が `PRECHECK`・`MOVING` でなくドラムの出力が 0。**`ESTOP` では動かさない。`FAULT` では上げる向きだけ**（spec §1「先端を上げる（盤から離れる向き）」）。
- **下げる向きは、`tip_contact` がオンで接触のスイッチが押されていれば 0**（押され始めたら即時に止める。押されている間は下げる指示を受けない）。`tip_contact` がオフなら止めない（spec §4。画面に「接触の検知なし」と出す）。
- **先端が動いている間は、ドラムを動かす指示（`goto`・`hold`・`jog`）を受けない**（同時に動かさない。`ArmMachine` 側で拒む。`stop`・`estop` は受ける）。
- 歩数は起動したときを 0 として数え、画面に出すだけ（原点は無い。ストロークは未定 `FK-V1`）。
- 励磁の順（ハーフステップ 8 相）は `arm_core` の純関数 `tip_coils(phase)` が返す（4 本の High／Low）。

### 12.3 ESP32 の部分

- **歩進はハードウェアタイマ（`ARM_TIP_STEP_HZ`、仮 500 Hz）で行う**（10 ms の制御の周期では遅すぎる）。タイマは `TipMachine` が決めた向きを読んで相を進め、向きが 0 なら 4 本とも Low にする。向きの受け渡しは 1 つの原子的な変数だけ。
- 距離計は制御の周期とは別に 100 ms ごとに読む（I2C が詰まっても制御の周期を止めない。読みに `ARM_TIP_RANGE_TIMEOUT_MS` を越えたら「無し」）。`tip_range` がオフなら読まない。

### 12.4 値（仮）

| 名前 | 値 | 意味 |
| --- | --- | --- |
| `ARM_TIP_STEP_HZ` | 500 | 歩進の速さ（ハーフステップ）。28BYJ-48 が脱調しない範囲で実機で合わせる |
| `ARM_TIP_DIR_DOWN` | +1 | 下げる向き |
| `ARM_TIP_RANGE_PERIOD_MS`／`ARM_TIP_RANGE_TIMEOUT_MS` | 100／30 | 距離計を読む周期・読みの上限 |
| `ARM_OVER_RAISE_DEG` | 5 | §11.3 |

### 12.5 画面と試験

- **状態の配信**に `tip`（`dir`: `"up"`／`"down"`／`null`・`steps`・`contact`（`tip_contact` オフなら `null`）・`range_mm`（オフ・読めなければ `null`））を足す。
- **画面**: 先端の ↑／↓（押している間だけ動く）・接触・距離は「腕」の画面、歩数は設定の「詳しい状態」。`tip_drive` オフならボタンを押せなくする。
- **試験**（`TipMachine` と `ArmMachine` を本番と同じ順で呼ぶ形で）: 押している間だけ動き途切れで止まる・`ping` の途切れで止まる・接触で下げる向きが止まり上げる向きは動く・`tip_contact` オフなら接触を見ない・`tip_drive` オフで動かない・`ESTOP` で動かない・`FAULT` で上げるだけ動く・ドラムが動いている間は動かない・先端が動いている間はドラムの `goto`／`hold`／`jog` を受けない・`tip_coils` の 8 相が正しく隣の相と 1 本ずつ違う。
- **実装管理担当の変異チェック**: 接触で下げる向きを 0 にする行を外す・ドラムとの排他の条件を外す、で落ちること。


---

## 13. 本システムからの指示と測定の流れ（spec §5。2026-12-06）

**ss-system が無い間のお立会試験の仮の流れ**（spec §5）のうち、アームの制御器が持つもの。本システムの側は [-witness.md](DetailedDesign-witness.md)。
**この節で「測定の版」（§0・§6 の「後の版」）のうち、本システムからの指示・昇降機を動かす命令・大まかに下げる・当てるを入れる。**本システムの非常停止の無線・排気口のカバーの判断はまだ入れない。

### 13.1 本システムとの口 `/ws/pc`

- 腕の制御器が `/ws/pc`（`ARM_WS_PC_PATH`）を配信する。**1 本だけ**（2 本目は繋いだ時点で閉じる）。本システムは `ws://fk-arm.local/ws/pc` に繋ぐ。
- 本システムから:

| 送るもの | 振る舞い |
| --- | --- |
| `{"t":"hello","name":"fk"}` | 最初に 1 回。来るまでほかの指示は捨てる |
| `{"t":"ping"}` を 200 ms ごと | **本システムとの接続の確かめ**。`ARM_PC_LINK_TIMEOUT_MS`（1000）来なければ「本システムと切れた」 |
| `{"t":"goto","pos":"deploy"\|"stow"}` | 画面の展開・格納と同じ（§5。`PRECHECK` の確かめも同じ）。**本システムが指示した動きの間は、画面の `ping` ではなく本システムの `ping` で `UI_LINK` を見る**（名前は `PC_LINK`。§13.3） |
| `{"t":"measure","id":7,"range_target_mm":180,"lower_max_mm":400}` | 測定の流れを始める（§13.2）。**`id` は本システムが指示ごとに増やす正の整数**で、状態の `meas.id` に返す（受けなかったときも。2026-12-06 確認で足した: 前の結果と取り違えないため）。数は範囲の外なら受けない（`range_target_mm` は `ARM_MEAS_RANGE_TARGET_MIN`〜`MAX`、`lower_max_mm` は 1〜`ARM_MEAS_LOWER_MAX_MM`） |
| `{"t":"stop"}` | 画面の「止める」と同じ。測定の流れの途中なら §13.2 の「やめる」 |
| `{"t":"estop"}` | 画面の非常停止と同じ（`ESTOP`） |

- 腕の制御器から: **画面と同じ状態の配信**（§5・§11.4・§12.5）を 100 ms ごと。これに次を足す（画面にも同じものを送る）:

| 欄 | 中身 |
| --- | --- |
| `stowed` | **格納し終えているか**。`IDLE` で、格納位置のスイッチが押されている（`stow_sw` オン）／角度が `stow_angle_deg + ARM_DEADBAND_DEG` 以下（`stow_sw` オフ）なら `true`。基準合わせが無い・食い違いは `false` |
| `deployed` | `HOLD` で目標が展開位置（90°）なら `true` |
| `pc_link` | 本システムと繋がっているか（`hello` を受けて `ping` が途切れていない） |
| `meas` | 測定の流れ: `phase`（`idle`／`lower`／`contact`／`saved`／`tip_up`／`raise_back`）・`result`（最後の結果。`null`／`done`／`not_reached`／`no_contact`／`stopped`／`fault`。理由 `reason` つき）・`start_height_mm`・`lowered_mm`・`tip_steps`・**`id`**（最後に受けた・拒んだ `measure` の `id`。まだ無ければ `null`）・**`tip_clear`**（先端が上がっているか: 測定の流れで下げた歩数をすべて戻している、または一度も流していない。2026-12-06 確認で足した） |
| `meas.result` の `cover`（2026-12-09 予約） | **測る点に排気口のカバーがあって当てなかった**（本システムは機体を下げて測り直す。[-panel.md](DetailedDesign-panel.md) §2.1）。**カバーとみなす基準は `FK-V6` の残りで、ファームはまだ出さない**。本システムの口とアームの制御器の偽物は受け・出せるようにする |
| `meas_ready` | 測定の流れを受けられる機器がそろっているか（`tip_drive`・`tip_contact`・`tip_range` が全部オン） |

### 13.2 測定の流れ（`arm_core` の `MeasureMachine`）

**受けるとき**: `deployed` が `true`・`meas_ready`・先端が止まっている・測定の流れの途中でない・昇降部の `state` が読めて高さが読める（`height_ok`）。受けなければ `meas.result` を `rejected`（理由つき）にして何もしない。

| phase | すること | 次へ |
| --- | --- | --- |
| `lower` | 始めの高さを覚え（`start_height_mm`）、**昇降部へ `hold` `dir: "down"`（`speed` は `ARM_MEAS_LOWER_SPEED`）を `ARM_LIFT_CMD_PERIOD_MS` ごとに送る**（新しい `press` で始める。`ceiling` は載せない） | 距離計が `range_target_mm` 以下を `ARM_MEAS_RANGE_CONFIRM` 回続けて読んだら、`hold` `dir: "stop"` → `release` で止めて `contact` へ。**下げた量が `lower_max_mm` に届いたら止めて、当てずに `raise_back` へ（結果 `not_reached`）**。距離計が「無し」の間は下げ続ける（50 cm より遠い） |
| `contact` | 先端を下げる向きに動かす（§12 の `TipMachine` を、本システムの指示として使う。画面の押している間だけの指示と同じ判定を通る） | 接触のスイッチが押されたら止めて `saved` へ。**`ARM_MEAS_TIP_MAX_STEPS` 下げても当たらなければ止めて `tip_up` へ（結果 `no_contact`）** |
| `saved` | 「値を保存しました」を状態に出す（値は持たない。モックアップ） | すぐ `tip_up` へ |
| `tip_up` | **`contact` で下げた歩数だけ**先端を上げる | 戻したら `raise_back` へ |
| `raise_back` | 昇降部へ `goto`（`target_mm` は `start_height_mm`。`speed` は `ARM_MEAS_RAISE_SPEED`）を送り続ける | `state.goto.status` が `ARRIVED` で `idle`、結果 `done`（または上の `not_reached`・`no_contact`）。`NOT_ARRIVED`・`PREEMPTED` なら止めて結果 `fault`（理由は昇降部の理由） |

**やめる**（どの phase でも。結果 `stopped` か `fault`）: 本システムの `stop`／画面の「止める」・非常停止・腕の `FAULT`・**本システムと切れた（`PC_LINK`）・昇降部の `state` が `ARM_LIFT_STATE_TIMEOUT_MS` 届かない・昇降部の持ち主が自分（`owner: "arm"`）でなくなった（人などに取って代わられた。spec §1）**。やめたら昇降機へは `hold` `dir: "stop"` → `release`、先端は止める（**下がったままなら `tip_clear` は `false` のまま**。人が腕の画面で先端を上げると、下げた歩数を戻した時点で `true`）。**自分からは上げ戻さない・続きをしない**（spec §1「自分から再開しない」）。
**測定の流れの間は、ドラムを動かす指示（`goto`・`hold`・`jog`）と `equip` を受けない**（`stop`・`estop` は受ける）。先端の画面からの寸動も受けない。

### 13.3 止める条件の足し

| 理由 | 条件 |
| --- | --- |
| `PC_LINK` | 本システムが指示した動き（`goto`・測定の流れ）の間に、本システムの `ping` が `ARM_PC_LINK_TIMEOUT_MS` 届かない。**`UI_LINK` と同じく `FAULT` にしない**（止めて `IDLE`／`HOLD`。測定の流れはやめる） |

- 画面が開いていなくても、本システムが指示した動きは画面の `ping` を見ない（逆も同じ。指示した側の `ping` だけを見る）。
- **画面の操作と本システムの指示は、後から来た方が勝つ**（画面の「止める」・非常停止はいつでも効く）。

### 13.4 値（仮）

| 名前 | 値 | 意味 |
| --- | --- | --- |
| `ARM_PC_LINK_TIMEOUT_MS` | 1000 | 本システムの `ping` の途切れ |
| `ARM_LIFT_CMD_PERIOD_MS` | 100 | 昇降部へ `hold`・`goto` を送る周期（hve `LIFT_CMD_TIMEOUT_MS` より短く） |
| `ARM_MEAS_LOWER_SPEED`／`ARM_MEAS_RAISE_SPEED` | 30／50 | 大まかに下げる・上げ戻す速さ [mm/s] |
| `ARM_MEAS_RANGE_TARGET_MIN`／`MAX` | 60／400 | 本システムが渡す距離の範囲 [mm]（距離計は 40〜500） |
| `ARM_MEAS_RANGE_CONFIRM` | 3 | 距離を続けて読む回数（100 ms ごと） |
| `ARM_MEAS_LOWER_MAX_MM` | 600 | 本システムが渡す下げる量の上限の上限 |
| `ARM_MEAS_TIP_MAX_STEPS` | 4096 | 先端を下げる歩数の上限（ハーフステップ。ストロークは未定 `FK-V1`。実機で決める） |

### 13.5 試験と作業パケット

- **試験**（`ArmMachine`・`TipMachine`・`MeasureMachine` を本番と同じ順で呼ぶ形で）: 受けない条件（`deployed` でない・`meas_ready` でない・高さが読めない）・`lower` で距離の確かめの回数の境界・下げる量の上限で `not_reached` と上げ戻し・`contact` で接触して下げた歩数だけ上げる・歩数の上限で `no_contact`・`raise_back` の `ARRIVED`／`PREEMPTED`・**やめる条件のそれぞれで昇降部へ `stop` → `release` を出して先端が止まり、上げ戻さない**・`PC_LINK` の直前と直後・測定の流れの間にドラムと `equip` を受けない・`stowed` の 2 つの作り（`stow_sw` オン／オフ）・`/ws/pc` の読み（`hello` の前を捨てる・数の範囲）。
- **実装管理担当の変異チェック**: 持ち主が取って代わられたらやめる条件を外す・下げる量の上限の比較を外す・やめたときの `stop` を外す・`PC_LINK` の判定を外す、で落ちること。
- **`WP-ARM-05`**（依存 `WP-ARM-04`）: §13 の全部（`arm_core`・`src`・画面に `pc_link` と測定の流れの表示・`docs/使い方.md`）。昇降部への `hold`・`goto` は hve [-protocol-modules.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-protocol-modules.md) §2.1・§2.2 の形のまま。

---

## 14. 中間発表までの特例（spec §5.1。`W-3`・`W-4`。2026-12-06）

spec [Spec-arm.md](../spec/Spec-arm.md) §5.1 のうち、アームの制御器が持つもの。本システムの側は [-witness.md](DetailedDesign-witness.md) §8。
**台帳 [EXCEPTION-LEDGER.md](../EXCEPTION-LEDGER.md) `W-3`・`W-4`。コードの該当箇所に `WAIVER(demo): W-3`／`W-4` を置く。中間発表が済んだらこの節ごと消す。**

### 14.1 当てずに止める（`W-3`）

- **`meas_ready` を「`tip_range` がオン」に緩める。**新しい欄 **`meas_touch`** = `tip_drive && tip_contact`（状態の配信に足す。画面にも出す）。
- `meas_touch` が `true` なら §13.2 のまま（当てる）。
- **`meas_touch` が `false` なら**: `lower` で `range_target_mm` に届いたら止めて `saved`（「値を保存しました」）→ **`contact`・`tip_up` を通らずに `raise_back`** → `ARRIVED` で結果 `done`。先端には指示を出さない（`tip_clear` は `true` のまま）。下げる量の上限で `not_reached`・やめる条件は §13.2 のまま。
- `meas` に **`touched`**（最後の流れで当てたか。当てずに止めたら `false`、流していなければ `null`）を足す。
- 受けるときの条件（§13.2）の `meas_ready` は上の緩めたもの。

### 14.2 格納の確かめ（`W-4`）

- 新しい指示 **`{"t":"stow_confirm"}`**（`/ws/pc` だけ。腕の画面からは受けない）。
- **受けるのは**: `stow_sw` がオフ・`IDLE`・基準合わせ有り・角度が読めて `stow_angle_deg + ARM_DEADBAND_DEG` 以下・ドラムの出力が 0・測定の流れの途中でない。受けなければ状態の `stow_confirm_rejected` を 1 秒間 `true` にする。
- 受けたら **`stow_confirmed`** を立てる（**NVS に書かない**。起動したら消えている）。
- **立っている間だけ**: `stowed` を `true`、**昇降部へ送る `out` を `false`**（§6。`stow_sw` オフで `false` を送るのはここだけ）。
- **`stow_sw` がオフで `stow_confirmed` が無いときは `stowed` を `false`、`out` を `null`**（§13.1 の「`stow_sw` オフなら角度で `stowed`」を改める。人が確かめるまで格納位置にないものとして扱う。spec §5.1）。
- **消す**（どれか 1 つで）: ドラムの出力が 0 でなくなる・`IDLE` を出る（`PRECHECK` を含む）・角度が上の窓を出る・角度が読めない・基準合わせの変更・`equip` の変更・`FAULT`／`ESTOP`。
- 状態の配信に **`stow_confirm_wait`**（受ける条件がそろっていて、まだ立っていない）と `stow_confirmed` を足す。腕の画面には「格納は人が確かめた（中間発表までの特例）」を出す。

### 14.3 試験と作業パケット

- **試験**（`ArmMachine`・`TipMachine`・`MeasureMachine` を本番と同じ順で呼ぶ形で）: `meas_touch` が `false` で先端に一度も指示が出ず `lower` → `saved` → `raise_back` → `done`（`touched: false`）・`tip_range` オフで受けない・`meas_touch` が `true` の流れが §13 のまま・`stow_confirm` を受けない条件のそれぞれ（`stow_sw` オン・窓の外・`IDLE` でない・基準合わせ無し）・受けたら `out: false` と `stowed: true`・消す条件のそれぞれで `out` が `null`、`stowed` が `false` に戻る・起動直後に立っていない・腕の画面からの `stow_confirm` を受けない。
- **実装管理担当の変異チェック**: ドラムが動いたら消す条件を外す・受けるときの窓の条件を外す・`meas_touch` が `false` でも `contact` へ進む、で落ちること。
- **`WP-ARM-06`**（依存 `WP-ARM-05`）: §14 の全部（`arm_core`・`/ws/pc` の読み・画面の表示・`docs/使い方.md`）。

---

## 15. ファームのネットワーク経由の更新（spec §6。2026-12-07）

spec [Spec-arm.md](../spec/Spec-arm.md) §6 の実装。**hve の昇降部の同じ機能（hve [DetailedDesign-ota.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-ota.md)）と同じ形にそろえる。**

### 15.1 形

| 項目 | 決めたこと |
| --- | --- |
| 方式 | **ArduinoOTA**（フレームワーク同梱。UDP の招待 → TCP で本体。MD5 で検査し、書き込みは使っていない側の app 領域） |
| PC 側 | `pio run -d firmware/arm -e esp32dev_ota -t upload`（`upload_protocol = espota`）。宛先は既定 `fk-arm.local`（`ARM_MDNS_NAME`）。mDNS が引けないときは `--upload-port <IP>` |
| ポート | 3232（ArduinoOTA の既定。`ARM_OTA_PORT`） |
| パスワード | **かけない**（spec §6） |
| 領域割り | `esp32dev` の既定のまま（app 2 つ・各 1.25 MB。2026-12-07 の `firmware.bin` は約 1.06 MB。**1.25 MB に近いので、越えたらビルドで分かるようにする**: 既定の割りのままなら `pio run` がサイズ超過で落ちる） |
| 失敗したとき | ArduinoOTA が書きかけを捨て、今の版のまま `loop()` へ戻る。起動領域は MD5 が合ってから切り替わる |

### 15.2 受け付ける条件（`arm_core` の純関数）

**`ArduinoOTA.handle()` を、更新してよいときだけ呼ぶ。**呼ばなければ招待に答えないので、PC 側は `No response from the ESP` で失敗する（＝断る）。

更新してよいかは **`arm_core` の純関数 `ota_allowed(const ArmOutput&, const TipOutput&, bool measure_active)`**（`lib/arm_core/ota_gate.h`・`.cpp`。`native` で試験する）が、直前の周期の出力から決める。次の**すべて**:

| # | 条件 |
| --- | --- |
| 1 | 腕の状態が `PRECHECK`・`MOVING` でない（押している間だけ動く操作・寸動・展開／格納への動き・昇降部の確かめ待ちを含む）。`BOOT`・`IDLE`・`HOLD`・`FAULT`・`ESTOP` は可（spec §6。展開して保っているときも可） |
| 2 | ドラムの出力が 0（`ArmOutput::duty == 0`。`HOLD` でずれを戻している最中は断る） |
| 3 | 先端が動いていない（`TipOutput::moving` が偽） |
| 4 | 測定の流れの途中でない（`MeasureMachine::active()` が偽） |

### 15.3 更新の途中

`ArduinoOTA.handle()` は本体を受け終わるまで戻らない（約 15〜25 秒 `loop()` が止まる）。そのため:

| 時点 | すること |
| --- | --- |
| `onStart` | ① 更新中の旗 `g_updating` を立てる（以後 `/ws/ui`・`/ws/pc` の受信は**キューに積まずに捨てる**）② **ドラムの PWM を 0・先端の向きを停止（励磁を切る）**を HAL へ直接出す ③ `/ws/ui` へ `{"t":"update","phase":"start"}` を送る（`/ws/pc` には送らない。本システムからは通信が切れたのと同じに見える）④ シリアルへ `[ota] 更新を始めます` |
| `onEnd` | シリアルへ `[ota] 書き終えました。再起動します`。再起動は ArduinoOTA に任せる（`setRebootOnSuccess(true)`。既定） |
| `onError` | ① シリアルへ理由 ② **`g_ui_queue`・`g_pc_queue` に残っているものを全部捨てる** ③ `g_updating` を下ろす ④ `/ws/ui` へ `{"t":"update","phase":"failed"}` |

**更新の途中に来た操作は、失敗して戻ったあとも効かせない**（spec §6）。止まっていた間の `hold`・`ping` は古いので、捨てても接続の確かめのタイムアウトで止まるのと同じ。

### 15.4 始め方

- `ArduinoOTA.setHostname(ARM_MDNS_NAME)`・`setPort(ARM_OTA_PORT)`・`setMdnsEnabled(false)`（mDNS は今の `MDNS.begin` が持つ。そこで `MDNS.enableArduino(ARM_OTA_PORT, false)` を足し、`espota` が `fk-arm.local` を引けるようにする）
- `ArduinoOTA.begin()` は **Wi-Fi に初めて繋がったとき 1 回**（`poll_wifi` の mDNS を始める所の隣）。SSID が無いとき（`secrets.h` 無し）は始めない
- `loop()` では、制御の周期（`g_machine`・`g_tip`・`g_meas` の `step`）の**あと**で、`ota_allowed(...)` が真のときだけ `ArduinoOTA.handle()` を呼ぶ

### 15.5 腕の画面

`{"t":"update","phase":"start"}` を受けたら、画面の上に「ファームを更新中です。終わるとアームの制御器が再起動します」を出し、操作のボタンを無効にする。`failed` なら「更新に失敗しました（前の版のまま動いています）」を出して元に戻す。再起動のあとは通常の再接続で消える。

### 15.6 名前

| 名前 | 置き場 | 値 |
| --- | --- | --- |
| `ARM_OTA_PORT` | `config.h` | 3232 |
| `env:esp32dev_ota` | `platformio.ini` | `extends = env:esp32dev`・`upload_protocol = espota`・`upload_port = fk-arm.local` |
| `ota_allowed` | `lib/arm_core/ota_gate.h` | §15.2 |
| `update` | `/ws/ui` の腕の制御器 → 画面のフレーム | `phase`: `start` ／ `failed` |

### 15.7 試験と作業パケット

- **試験**（`native`）: `ota_allowed` が §15.2 の各条件で偽になる（`PRECHECK`・`MOVING`・`HOLD` で `duty != 0`・先端が動いている・測定の流れの途中）・`BOOT`／`IDLE`／`HOLD`（`duty == 0`）／`FAULT`／`ESTOP` で真。**`ArmMachine`・`TipMachine`・`MeasureMachine` を本番と同じ順で回して出した出力で**、押している間だけ動く操作・寸動・`goto`・測定の流れの途中に偽になること（純関数に手で作った値を入れるだけにしない）。
- **実装管理担当の変異チェック**: `loop()` の `ota_allowed` の判定を外す（常に `handle()` を呼ぶ）・`duty == 0` の条件を外す・`onError` でキューを捨てない、で何が落ちるかを見る（`loop()` の配線は `native` で縛れないので、ソースを読んで確かめ、実機で「動かしている最中に `esp32dev_ota` で書くと断られる」を確かめる）。
- **`WP-ARM-07`**（依存 `WP-ARM-06`）: §15 の全部（`arm_core` の `ota_gate`・`main.cpp`・`config.h`・`platformio.ini`・画面の表示・`docs/使い方.md` の「ファームの書き込み」に無線で書く手順）。

---

## 16. 動く前の警告の音（spec §7。2026-12-10）

spec [Spec-arm.md](../spec/Spec-arm.md) §7 のうち、腕（ドラム）の分。**腕を起こす・格納するときは、2 秒鳴らしてから動き、動いている間も鳴らし続ける。**鳴らすのは th のラズパイで、アームの制御器が UDP で直接頼む。口の形は th [DetailedDesign-names.md](../../../../th-system/docs/plan/detailed/DetailedDesign-names.md) §6.2 の末尾（th `f3b289d7`）。昇降機の分は hve（hve `DetailedDesign-warn.md`。昇降機は待たずに動き出す）。

### 16.1 ドラムの待ち（`arm_core` の `ArmMachine`）

| 項目 | 決めたこと |
| --- | --- |
| 待つ動き | `PRECHECK` を通って `MOVING` に入るとき、と `IDLE`／`HOLD` から直接 `MOVING` に入るとき（`goto`・`hold`。画面からも本システムからも）。**寸動（`jog`）は待たない**（2026-12-10 ユーザー決定。起こす向きの `PRECHECK` は今までどおり通す。動いている間は鳴らす）。**保持のずれ戻し（`HOLD` → `MOVING`）は待たない**（腕が下がり続けるのを 2 秒放っておかないため。決定から導いたもの。戻している間は鳴らす） |
| 待ち方 | `MOVING` の中に**待ちの段**を置く（新しい状態は作らない。`ota_allowed`・`measure` の「動いている」の扱いを変えないため）。待ちの間はデューティ 0。`ARM_WARN_PREROLL_MS`（2000）たったら動き出す |
| 待ちの間の止める条件 | `ESTOP`・`stop`・手を離した（`hold`／`jog` の途切れ）・`UI_LINK`・`LIFT_LINK`（起こす向き）・`SW_MISMATCH`・`ANGLE_RANGE` は待ちの間も効く（止めて `IDLE`／`FAULT`。動き出さない） |
| 時間の数え始め | **`TIMEOUT` の始点（`move_started_ms_`）と `STALL` の窓は、待ちが明けたときから数える**（待ちの間は角度が変わらないので、待ちから数えると `STALL` で止まる） |
| 鳴らないとき | 待ちは鳴る・鳴らないで変えない（spec §7。返事が無くても 2 秒待つ） |
| 出力 | `ArmOutput` に `warn_on`（`MOVING` の間＝待ちの段も含む。`true` の間ラズパイへ頼む）と `warn_preroll`（待ちの段か）を足す |

### 16.2 ラズパイへの頼み（`arm_core` の `WarnLink`。純関数）

送り方は hve の昇降部に合わせる（hve `DetailedDesign-warn.md`）。

| 項目 | 決めたこと |
| --- | --- |
| 送る | `warn_on` の間、`ARM_WARN_PERIOD_MS`（100）ごとに `{"src":"arm","on":true,"seq":n}`。`warn_on` が下りたら `{"src":"arm","on":false,"seq":n}` を 100 ms ごとに 3 回。`seq` は送るたびに 1 増やす |
| 宛先 | `ARM_WARN_HOST`（`192.168.5.1`）の `ARM_WARN_PORT`（8767） |
| 返事 | `{"src","seq","playing","cue","reason"}`。`src` が `arm` でないもの・壊れたものは捨てる |
| 鳴っているか（`audible`） | `warn_on` の間に、最後に受けた返事が `ARM_WARN_REPLY_TIMEOUT_MS`（600）以内で `playing:true` なら `true`。返事が無い・古い・`playing:false` なら `false` で、`reason` を残す（返事が無ければ `no_reply`、あれば返事の `reason`） |
| 動き出しとの関係 | **無い**（`audible` で止めない・待ちを延ばさない。spec §7） |

### 16.3 ESP32 の部分（`main.cpp`）

- `WiFiUDP` を 1 つ開く（Wi-Fi に繋がってから。ローカルのポートは任意）。`loop()` の制御の周期のあとで、`WarnLink` が出したフレームを送り、届いた返事を `parsePacket` で読んで `WarnLink` へ渡す（ブロックしない）。
- Wi-Fi が切れている間は送らない（`audible` は返事の途絶で `false` になる）。

### 16.4 画面と本システム

- **腕の画面**: `warn_on` の間、「警告の音: 鳴らしています」／`audible` が `false` なら目立つ表示で「警告の音が鳴りません（理由）」。待ちの段では「2 秒後に動きます」。
- **本システムへの state**（`/ws/pc`）: `warn`: `{"on":bool,"preroll":bool,"audible":bool,"reason":str}` を足す。本システムは `ws_arm.py` でこれを読み、お立会試験の仮の画面に「腕の警告の音が鳴りません」を出す（`audible:false` かつ `on:true` のとき）。**止めない**。

### 16.5 名前と値（仮）

| 名前 | 置き場 | 値 |
| --- | --- | --- |
| `ARM_WARN_PREROLL_MS` | `config.h`・`ArmConfig::warn_preroll_ms` | 2000（spec §7。仮。実機で見直す） |
| `ARM_WARN_PERIOD_MS` | 同上 `warn_period_ms` | 100 |
| `ARM_WARN_REPLY_TIMEOUT_MS` | 同上 `warn_reply_timeout_ms` | 600 |
| `ARM_WARN_OFF_REPEAT` | 同上 `warn_off_repeat` | 3 |
| `ARM_WARN_HOST`・`ARM_WARN_PORT` | `config.h` | `192.168.5.1`・8767 |
| `WarnLink` | `lib/arm_core/warn_link.h`・`.cpp` | §16.2 |

### 16.6 試験と作業パケット

- **試験**（`native`。`ArmMachine` を本番と同じ順で回す）: `goto deploy`／`goto stow`／`hold`／`jog` で、2 秒の間デューティが 0・`warn_on` と `warn_preroll` が真、2 秒を過ぎてからデューティが出る／**待ちの間に角度が変わらなくても `STALL`・`TIMEOUT` にならない**（待ちを 2 秒より長い `stall_window_ms` を越えて置く）／待ちが明けてから `move_timeout_ms` で `TIMEOUT`／待ちの間の `stop`・手を離す・`estop`・`LIFT_LINK` で動き出さない／保持のずれ戻しは待たずにデューティが出る・`warn_on` は真／`HOLD`・`IDLE`・`FAULT` で `warn_on` が偽。`WarnLink`: 100 ms ごとの `on:true`・`seq` の増え方・下りたら `on:false` 3 回で終わる・返事 600 ms で `audible` が落ちる・`playing:false` の `reason` を残す・`src` 違いと壊れた JSON を捨てる。
- **本システム**: `ws_arm.py` の `warn` の読み（無い・壊れている → 不明）と、画面の表示。
- **実装管理担当の変異チェック**: 待ちの判定を外す（すぐ動く）・`STALL` の窓を待ちの始めから数える・`warn_on` を `HOLD` でも立てる、で試験が落ちるかを見る。`main.cpp` の配線は `native` で縛れないので、ソースを読んで確かめる。実機では、th のラズパイに受け口が入ってから（th の試験項目 R-118）鳴ることを確かめる。
- **`WP-ARM-12`**（依存 `WP-ARM-11`）: 寸動を待たせない（§16.1）・寸動の出力を `ARM_JOG_DUTY_RAISE`／`ARM_JOG_DUTY_LOWER` にする（§5・§8）。**`STALL` は寸動でも効かせる**（今は「デューティが `ARM_DUTY_MIN` 以上」で数えるので、寸動のデューティを下げると数えなくなる。寸動の間は寸動のデューティが出ていれば数える）。`docs/使い方.md` の寸動の説明も直す。
- **`WP-ARM-11`**（依存なし）: §16 の全部（`arm_core` の `ArmMachine` の待ち・`warn_link`・`arm_config.h`・`config.h`・`main.cpp`・画面・`/ws/pc` の state・本システムの `ws_arm.py` と仮の画面・`docs/使い方.md` の腕の画面の節）。
