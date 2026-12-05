// アームの制御器の実物側の定数（WP-ARM-01）。DetailedDesign-arm.md §1 のピン・§8 の値。
// ピンは仮。配線が決まったらここだけを直す（DetailedDesign-arm.md §1）。
// 判定に使う値（§8）は lib/arm_core/arm_config.h の ArmConfig の既定と同じ値にする
// （試験 test_arm_core で突き合わせる。片方だけ直すとずれる）。
#pragma once

#include <cstdint>

// --- ピン（DetailedDesign-arm.md §1。仮）---

constexpr uint8_t ARM_MOTOR_PWM_PIN = 18;  // MD10C の PWM（LEDC 20 kHz・10 bit）
constexpr uint8_t ARM_MOTOR_DIR_PIN = 19;  // MD10C の向き
constexpr uint8_t ARM_ANGLE_PIN = 34;      // ロータリポテンショメータ（ADC1。入力専用）
constexpr uint8_t ARM_STOW_SW_PIN = 25;    // 格納位置のスイッチ（NC。断線を押されたと読む）
constexpr uint8_t ARM_DEPLOY_SW_PIN = 26;  // 展開位置のスイッチ（NC。水平を少し越えた位置）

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

constexpr double ARM_DUTY_MAX = 0.50;            // 24 V → 12 V。上げない
constexpr double ARM_DUTY_MIN = 0.15;            // 動き出す最小（実機で合わせる）
constexpr double ARM_DUTY_RAMP_PER_S = 1.0;      // 0 → 50 % を 0.5 s
constexpr double ARM_SLOW_ZONE_DEG = 15.0;       // 減速を始める誤差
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
constexpr uint32_t ARM_LIFT_STATE_TIMEOUT_MS = 1000; // 昇降部の state の途切れ
constexpr uint32_t ARM_ARM_PERIOD_MS = 100;      // arm を送る周期（hve LIFT_ARM_PERIOD_MS と同じ）
constexpr double ARM_OVER_RAISE_DEG = 5.0;           // 展開位置のスイッチが無いときの起こし過ぎ（§11.3。仮）

// §11.3: OVER_RAISE は ANGLE_RANGE より内側で効く（lib/arm_core/arm_config.h と同じ）
static_assert(ARM_OVER_RAISE_DEG < ARM_ANGLE_MAX_DEG - 90.0,
              "ARM_OVER_RAISE_DEG < ARM_ANGLE_MAX_DEG - 90 でなければならない");

// --- 口（§5・§6）---

constexpr const char* ARM_WS_UI_PATH = "/ws/ui";           // 腕の画面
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
