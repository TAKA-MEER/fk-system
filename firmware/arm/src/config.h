// アームの制御器の実物側の定数（WP-ARM-01）。DetailedDesign-arm.md §1 のピン・§8 の値。
// ピンは基板の配線図に合わせた（DetailedDesign-arm.md §1）。配線を替えたらここだけを直す。
// 判定に使う値（§8）は lib/arm_core/arm_config.h の ArmConfig の既定と同じ値にする
// （試験 test_arm_core で突き合わせる。片方だけ直すとずれる）。
#pragma once

#include <cstdint>

// --- ピン（DetailedDesign-arm.md §1。基板の配線図に合わせた。2026-12-06）---

constexpr uint8_t ARM_MOTOR_PWM_PIN = 19;  // MD10C の PWM（LEDC 20 kHz・10 bit）
constexpr uint8_t ARM_MOTOR_DIR_PIN = 18;  // MD10C の向き
constexpr uint8_t ARM_ANGLE_PIN = 34;      // ロータリポテンショメータ（ADC1。入力専用）
constexpr uint8_t ARM_STOW_SW_PIN = 25;    // 腕のリミットスイッチのコネクタの 1 番ピン。格納位置のスイッチ（NC。断線を押されたと読む）
constexpr uint8_t ARM_DEPLOY_SW_PIN = 26;  // 同 2 番ピン。展開位置のスイッチ（NC。水平を少し越えた位置）

// --- 先端（DetailedDesign-arm.md §12.1。基板の配線図に合わせた。2026-12-06）---
// ステッピングモータのコネクタの 1 番ピン（角のパッド）から順に IN1〜IN4 とした（図に IN の番号は無い）
// 基板は WROVER で 16・17 が使えないので、IN2・IN3 を 32・33 に付け替えた（2026-12-15。実機で回ることを確かめた）
constexpr uint8_t ARM_TIP_IN1_PIN = 23;  // 先端の上下（28BYJ-48 ＋ ULN2003。起動時は 4 本とも Low）
constexpr uint8_t ARM_TIP_IN2_PIN = 32;
constexpr uint8_t ARM_TIP_IN3_PIN = 33;
constexpr uint8_t ARM_TIP_IN4_PIN = 4;
// 先端のリミットスイッチのコネクタ（2 本＋GND）。1 番ピン＝接触・2 番ピン＝下げきった
constexpr uint8_t ARM_TIP_CONTACT_PIN = 14;  // 先端の接触のスイッチ（NC。断線を押されたと読む）
constexpr uint8_t ARM_TIP_BOTTOM_PIN = 27;   // 機構を下げきったことのスイッチ（配線だけ。判定はまだ読まない）
constexpr uint8_t ARM_TIP_I2C_SDA_PIN = 21;  // 先端の距離計（GP2Y0E03。I2C）
constexpr uint8_t ARM_TIP_I2C_SCL_PIN = 22;
constexpr uint8_t ARM_TIP_RANGE_ADDR = 0x40;  // 距離計の I2C アドレス（7 bit）

// DIR=1 で巻き取る（腕が起きる）を仮とし、実機で向きを確かめたら反転する（§1）
constexpr bool ARM_DIR_RAISE_LEVEL = true;

// スイッチの読み（§1）。NC（常時閉）配線では押すと線が開くので、
// HIGH（開いている）を「押された」と読む。NO 配線に替えたら false にする。
constexpr bool ARM_SW_ACTIVE_OPEN = true;

// --- PWM（§1）---

constexpr uint8_t ARM_PWM_CH = 0;
constexpr uint32_t ARM_PWM_FREQ_HZ = 20000;
constexpr uint8_t ARM_PWM_RESOLUTION = 10;

// --- 値（DetailedDesign-arm.md §8。すべて仮。実機で決める）---

constexpr double ARM_DUTY_MAX = 0.50;            // 24 V → 12 V。上げない（どの向きでも越えない絶対の上限 §3）
constexpr double ARM_DUTY_MIN = 0.30;            // 動き出す最小（実機で合わせる）。起こす向きの drum_step
constexpr double ARM_JOG_DUTY_RAISE = 0.25;      // 寸動の起こす向き（§8。2026-12-10）
constexpr double ARM_JOG_DUTY_LOWER = 0.15;      // 寸動の下ろす向き（§8。2026-12-10）
constexpr double ARM_DUTY_MAX_RAISE = 0.34;      // 起こす向きの上限（§8。2026-12-07 実機で 0.38→0.34）
constexpr double ARM_DUTY_MAX_LOWER = 0.26;      // 下ろす向きの上限（§8。2026-12-07 実機で 0.30→0.26）
constexpr double ARM_DUTY_MIN_LOWER = 0.20;      // 下ろす向きの最小と格納の最後の低速区間（§8）
constexpr double ARM_DUTY_RAMP_PER_S = 1.0;      // 0 → 50 % を 0.5 s
constexpr double ARM_SLOW_ZONE_DEG = 15.0;       // 減速を始める誤差（起こす向き）
constexpr double ARM_SLOW_ZONE_LOWER_DEG = 30.0; // 下ろす向きの減速を始める誤差（§8）
constexpr double ARM_DEADBAND_DEG = 1.0;         // 到着
constexpr double ARM_REHOLD_DEG = 3.0;           // 保持から戻し始める
constexpr double ARM_STOW_CREEP_DEG = 5.0;       // 格納の最後の低速区間
constexpr double ARM_SW_TOL_DEG = 8.0;           // スイッチと角度の食い違いの許し
constexpr double ARM_ANGLE_MIN_DEG = 0.0;        // 角度の範囲
constexpr double ARM_ANGLE_MAX_DEG = 100.0;
constexpr int ARM_ADC_RAIL_LO = 40;              // 生の値のレール
constexpr int ARM_ADC_RAIL_HI = 4055;
constexpr int ARM_CAL_MIN_SPAN = 300;            // 2 点の生の値の最小の差
constexpr double ARM_ANGLE_EMA = 0.3;            // 平均の重み
constexpr uint32_t ARM_STALL_WINDOW_MS = 1500;   // 角度が変わらない
constexpr double ARM_STALL_MIN_DEG = 1.0;
constexpr uint32_t ARM_MOVE_TIMEOUT_MS = 20000;  // 1 回の動きの上限
constexpr uint32_t ARM_UI_HOLD_TIMEOUT_MS = 300; // 画面の hold の途切れ
constexpr uint32_t ARM_UI_LINK_TIMEOUT_MS = 1000;// 画面の ping の途切れ（接続が切れた）
constexpr uint32_t ARM_PRECHECK_TIMEOUT_MS = 3000; // 昇降部の確かめ待ち
constexpr uint32_t ARM_LIFT_STATE_TIMEOUT_MS = 2500; // 昇降部の state の途切れ（2026-12-07 ユーザー決定で 1000→2500。TCP の再送 1〜2 回の詰まりで止めない）
constexpr uint32_t ARM_ARM_PERIOD_MS = 100;      // arm を送る周期（hve LIFT_ARM_PERIOD_MS と同じ）
constexpr double ARM_OVER_RAISE_DEG = 5.0;           // 展開位置のスイッチが無いときの起こし過ぎ（§11.3。仮）
constexpr uint32_t ARM_TIP_STEP_HZ = 500;            // 先端の歩進の速さ（ハーフステップ §12.4。仮）
constexpr int ARM_TIP_DIR_DOWN = +1;                 // 先端の下げる向き（2026-12-15 実機で確かめた。-1 は測定の流れの歩数と合わないので使わない §12.1）
constexpr uint32_t ARM_TIP_RANGE_PERIOD_MS = 100;    // 距離計を読む周期（§12.4）
constexpr uint32_t ARM_TIP_RANGE_TIMEOUT_MS = 30;    // 距離計の読みの上限（§12.4）
// --- 本システムからの指示と測定の流れ（§13.4。すべて仮。実機で決める）---
constexpr uint32_t ARM_PC_LINK_TIMEOUT_MS = 1000;  // 本システムの ping の途切れ（§13.1）
constexpr uint32_t ARM_LIFT_CMD_PERIOD_MS = 100;  // 昇降部へ hold・goto を送る周期（§13.2）
constexpr int ARM_MEAS_LOWER_SPEED = 30;          // 大まかに下げる速さ [mm/s]
constexpr int ARM_MEAS_RAISE_SPEED = 50;          // 上げ戻す速さ [mm/s]
constexpr int ARM_MEAS_RANGE_TARGET_MIN = 60;     // 本システムが渡す距離の範囲 [mm]（§13.4）
constexpr int ARM_MEAS_RANGE_TARGET_MAX = 400;
constexpr int ARM_MEAS_RANGE_CONFIRM = 3;         // 距離を続けて読む回数（100 ms ごと）
constexpr int ARM_MEAS_LOWER_MAX_MM = 600;        // 本システムが渡す下げる量の上限の上限 [mm]
constexpr int ARM_MEAS_TIP_MAX_STEPS = 4096;      // 先端を下げる歩数の上限（ハーフステップ。実機で決める）
// --- 動く前の警告の音（DetailedDesign-arm.md §16.5。すべて仮。実機で決める）---
constexpr uint32_t ARM_WARN_PREROLL_MS = 2000;       // 動き出す前に鳴らしてから待つ時間（spec §7。仮）
constexpr uint32_t ARM_WARN_PERIOD_MS = 100;         // ラズパイへ頼む周期
constexpr uint32_t ARM_WARN_REPLY_TIMEOUT_MS = 600;  // 返事がこれ以内で playing:true なら鳴っている
constexpr int ARM_WARN_OFF_REPEAT = 3;               // 止めたあと on:false を送る回数
constexpr const char* ARM_WARN_HOST = "192.168.5.1";  // th のラズパイ（br0。UDP の受け口）
constexpr uint16_t ARM_WARN_PORT = 8767;             // th DetailedDesign-names.md §6.2 末尾「腕・昇降機の音の口」

// 先端の歩進のタイマ（ハードウェアタイマ §12.3。80 MHz を 80 で割って 1 MHz）
constexpr uint8_t ARM_TIP_TIMER_NUM = 1;
constexpr uint16_t ARM_TIP_TIMER_PRESCALER = 80;

// §11.3: OVER_RAISE は ANGLE_RANGE より内側で効く（lib/arm_core/arm_config.h と同じ）
static_assert(ARM_OVER_RAISE_DEG < ARM_ANGLE_MAX_DEG - 90.0,
              "ARM_OVER_RAISE_DEG < ARM_ANGLE_MAX_DEG - 90 でなければならない");

// --- 口（§5・§6）---

constexpr const char* ARM_WS_UI_PATH = "/ws/ui";           // 腕の画面
constexpr const char* ARM_WS_PC_PATH = "/ws/pc";           // 本システム（§13.1。1 本だけ。2 本目は閉じる）
constexpr const char* ARM_WS_MODULE_PATH = "/ws/module";   // 昇降部
constexpr const char* ARM_LIFT_HOST = "hve-lift.local";    // 引けなければ設定で IP を与える（WP-ARM-02）
constexpr uint16_t ARM_LIFT_PORT = 80;                 // 昇降部の口のポート（hve LIFT_HTTP_PORT と同じ）
constexpr uint32_t ARM_LIFT_HOST_RETRY_MS = 10000;     // 繋がらないままこの時間でホストを引き直す
constexpr const char* ARM_MODULE_NAME = "fk-arm";          // hello の name（protocol-arm §2.1）
constexpr const char* ARM_MODULE_ROLE = "arm";             // hello の role

// --- 制御の周期と Wi-Fi（§5・§6）---

constexpr uint32_t ARM_CONTROL_PERIOD_MS = 10;   // 制御の周期（ArmMachine::step を呼ぶ間隔）
constexpr uint32_t ARM_UI_STATE_PERIOD_MS = 100; // 画面へ状態を配信する周期（§5 の最後の段落）
constexpr uint32_t ARM_WIFI_POLL_MS = 5000;      // Wi-Fi の状態を見る周期（切れたら繋ぎ直す）
constexpr const char* ARM_NVS_NAMESPACE = "fk_arm";  // 基準合わせの保存先（hal_esp32）
constexpr const char* ARM_MDNS_NAME = "fk-arm";      // 腕の画面の見つけ方（http://fk-arm.local/）
constexpr uint16_t ARM_HTTP_PORT = 80;
constexpr uint16_t ARM_OTA_PORT = 3232;  // ArduinoOTA のポート（§15.1。ArduinoOTA の既定）
