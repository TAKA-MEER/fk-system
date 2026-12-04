# 詳細設計 — アームの制御器のファーム（腕を起こす・格納する）

spec [Spec-arm.md](../spec/Spec-arm.md) §1・§3 の実装。機構の案は [arm.md](../arm.md)（spec ではない）。
**状態: 2026-12-04 初版（案）。最初の版は「腕の画面から手動で腕を起こす・格納する」まで**（2026-12-04 ユーザー決定）。
測定（大まかに下げる・先端で当てる）・本システムからの指示・非常停止の無線は後の版。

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
| 画面 | 押している間だけ動く（`hold` を 100 ms ごとに送り、300 ms 来なければ止める）。基準合わせ・非常停止・解除（§5） |
| 昇降部 | `/ws/module` に `role: arm` で繋ぎ、`arm` を 100 ms ごとに送る。**格納位置から起こす前に `state.arm` が `link: true`・`out: true` になるのを待つ**（§6） |

---

## 1. 機器と配線（仮）

**ピンは仮。**配線が決まったら `src/config.h` だけを直す。

| もの | つなぎ方 | ピン（仮） | 備考 |
| --- | --- | --- | --- |
| モータドライバ（いまは MD10C） | PWM と向き | PWM `GPIO18`・DIR `GPIO19` | LEDC 20 kHz・10 bit。**起動時は PWM を 0 にしてから DIR を出力にする** |
| 腕の角度（ロータリポテンショメータ） | アナログ | `GPIO34`（ADC1） | **ADC2 のピンは Wi-Fi と同時に使えないので ADC1（GPIO32〜39）に限る**。11 dB 減衰 |
| 格納位置のスイッチ | デジタル | `GPIO25` | **NC（常時閉）で配線し、断線を「押された」と読む**（安全側。`ARM_SW_ACTIVE_OPEN`）。内部プルアップ |
| 展開位置のスイッチ（起こし過ぎ） | デジタル | `GPIO26` | 同上。**水平より少し先、ストッパーより手前で押される位置に付ける** |

- 34〜39 は入力専用でプルアップが無いので、スイッチには使わない。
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
格納は「格納位置の角度まで動かし、`stow_angle_deg + ARM_STOW_CREEP_DEG` より下では `ARM_DUTY_MIN` で、格納位置のスイッチが押されるまで下ろす」。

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
| `UI_LINK` | 押している間の `hold` が `ARM_UI_HOLD_TIMEOUT_MS` 届かない |

`UI_LINK` と「手を離した」は `FAULT` にしない（止めて `IDLE`／`HOLD` に戻る。通常の止め方）。

## 5. 状態と腕の画面

状態: `BOOT` → `IDLE`（格納位置） ⇄ `PRECHECK`（昇降部の確かめ待ち） → `MOVING` ⇄ `HOLD`、どこからでも `FAULT`・`ESTOP`。

**画面**（腕の制御器が配信する。`/` と `/ws/ui`）:

| 操作 | 送るもの | 振る舞い |
| --- | --- | --- |
| 起こす（押している間） | `{"t":"hold","dir":"raise"}` を 100 ms ごと | 目標 90° へ。格納位置からなら先に §6 の確かめ。離すと止まり保持 |
| 格納する（押している間） | `{"t":"hold","dir":"stow"}` | 目標 格納位置へ。§6 の確かめは通さない |
| 寸動 ↑／↓（押している間） | `{"t":"jog","dir":"raise"\|"stow"}` | `ARM_DUTY_MIN` で。基準合わせ用。起こす向きは §6 の確かめを通す |
| 止める | `{"t":"stop"}` | すぐ止める（`FAULT` にしない） |
| 非常停止 | `{"t":"estop"}` | `ESTOP`。解除まで何も動かさない |
| 解除 | `{"t":"clear","seq":n}` | `FAULT`／`ESTOP` を解く（`seq` は状態が載せる番号。古い押下で解かない。hve の確認と同じ考え） |
| 今を格納位置にする／今を水平にする | `{"t":"cal","point":"stow"\|"level","stow_angle_deg":30}` | NVS に保存。格納位置は格納位置のスイッチが押されているときだけ受ける |

状態の配信（`/ws/ui` へ 100 ms ごと）: 状態・角度・生の値・2 つのスイッチ・デューティ・止めた理由・`seq`・基準合わせの有無・昇降部とのつながり（`link`・`out`）。

## 6. 昇降部とのつながり

hve [DetailedDesign-protocol-arm.md](../../../../hve-system/docs/plan/detailed/DetailedDesign-protocol-arm.md) のとおり。アームの制御器が守ること:

- `th-rpi-ap` に STA で繋ぎ、`hve-lift.local`（引けなければ `secrets.h` の IP）の `/ws/module` へ。`hello` は同文書 §2.1 の形（`name: "fk-arm"`・`role: "arm"`・`ceiling_sensor: false`）。切れたら繋ぎ直す。
- **`{"t":"arm","out":…}` を 100 ms ごとに送り続ける。**`out: false` は「格納位置のスイッチが押されていて、`IDLE` にいる」ときだけ。`PRECHECK` に入った時点で `true`。スイッチと角度が食い違う・起動直後は `null`。
- **`PRECHECK`**: `out: true` を送り始め、`state.arm.link == true && state.arm.out == true` を受けたら `MOVING` へ。`ARM_PRECHECK_TIMEOUT_MS` のうちに来なければ動かさず `IDLE` に戻し、画面に「昇降部が腕を覚えていない」と出す（`FAULT` にはしない）。
- **この版では昇降機を動かす命令（`hold`・`goto`）は送らない**（測定の版で足す）。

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
| `ARM_DUTY_MIN` | 0.15 | 動き出す最小（実機で合わせる） |
| `ARM_DUTY_RAMP_PER_S` | 1.0 | 0 → 50 % を 0.5 s |
| `ARM_SLOW_ZONE_DEG` | 15 | 減速を始める誤差 |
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
| `ARM_PRECHECK_TIMEOUT_MS` | 3000 | 昇降部の確かめ待ち |
| `ARM_LIFT_STATE_TIMEOUT_MS` | 1000 | 昇降部の `state` の途切れ |
| `ARM_ARM_PERIOD_MS` | 100 | `arm` を送る周期（hve `LIFT_ARM_PERIOD_MS` と同じ） |

## 9. 試験（`pio test -d firmware/arm -e native`）

**本番の経路を縛る**（`CLAUDE.md`）: `ArmMachine::step()`（制御の周期で呼ばれる 1 つの入口）に入力を与え、出力のデューティと状態を見る形で書く。純関数だけの試験で済ませない。

- `drum_step`: 不感帯で 0・減速・上限 50 % を越えない・加速の上限・向きの先のスイッチで 0。
- 止める条件の 8 つの理由を、それぞれ**起きる直前と起きた時点**で（閾値の境界）。`FAULT` のあと、解除までどの入力でもデューティが 0。
- `PRECHECK`: `state.arm` が来ない・`out: false` のまま・`link: false` → 動かない。来たら動く。格納する向きは確かめを通さない。起こす途中で `link` が落ちたら止まる、格納の途中では止まらない。
- `arm` の `out` の 3 つの値（`IDLE` で格納位置のスイッチ → `false`、`PRECHECK` 以降 → `true`、起動直後・食い違い → `null`）。
- `hold` の途切れで止まる。基準合わせが無い間は角度で動かない。
- 解除の `seq` が古ければ解かない。

**実装管理担当の変異チェック**（最低 2 件）: `ARM_DUTY_MAX` の上限の適用を外す・`check_faults` の結果を `step()` で無視する・`LIFT_LINK` の向きの条件を反転する、のどれかで試験が落ちること。

結合の確かめ（手で）: hve の偽の昇降部 `tools/fake_lift_server.py`（`role: arm` に対応済み）に繋ぎ、`PRECHECK` を通ること・偽の昇降部を止めると起こす向きで止まること。

## 10. 作業パケット

| WP | 中身 | 依存 |
| --- | --- | --- |
| `WP-ARM-01` | `firmware/arm/` の骨格（`platformio.ini`・`config.h`）と `lib/arm_core/` 全部（§2〜§6 の判定・JSON の読み書き）と `native` の試験（§9）。**ESP32 の部分は書かない** | — |
| `WP-ARM-02` | ESP32 の部分（`hal_esp32`・`main.cpp`・Wi-Fi・`/ws/ui`・`/ws/module`）と画面（`web/`・埋め込み）。`pio run -e esp32dev` が通ること。`docs/使い方.md`（腕の節: 最初の通電で向きを確かめる・基準合わせ・押している間だけ動く・解除）を作る | 01 |
| 実機の確かめ | 配線のあと、向きの確認 → 基準合わせ → 寸動 → 起こす・格納（偽の昇降部、次に実機の昇降部）。値（§8）を合わせる | 02・配線 |
