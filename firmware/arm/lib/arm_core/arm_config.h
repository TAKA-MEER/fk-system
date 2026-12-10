// 判定の値（DetailedDesign-arm.md §8。すべて仮。実機で決める）。
// Arduino.h は include しない。src/config.h の ARM_* と同じ値を既定にし、試験で突き合わせる。
#pragma once

#include <cstdint>

struct ArmConfig {
  constexpr ArmConfig() = default;

  double duty_max = 0.50;           // 24 V → 12 V。上げない（どの向きでも越えない絶対の上限 §3）
  double duty_min = 0.30;           // 動き出す最小（実機で合わせる）。起こす向きの drum_step
  double jog_duty_raise = 0.25;     // 寸動の起こす向き（§8。2026-12-10）
  double jog_duty_lower = 0.15;     // 寸動の下ろす向き（§8。2026-12-10）
  double duty_max_raise = 0.34;     // 起こす向きの上限（§8。2026-12-07）
  double duty_max_lower = 0.26;     // 下ろす向きの上限（§8。2026-12-07）
  double duty_min_lower = 0.20;     // 下ろす向きの最小と格納の最後の低速区間（§8）
  double duty_ramp_per_s = 1.0;     // 0 → 50 % を 0.5 s
  double slow_zone_deg = 15.0;      // 減速を始める誤差（起こす向き）
  double slow_zone_lower_deg = 30.0;  // 下ろす向きの減速を始める誤差（§8）
  double deadband_deg = 1.0;        // 到着
  double rehold_deg = 3.0;          // 保持から戻し始める
  double stow_creep_deg = 5.0;      // 格納の最後の低速区間
  double sw_tol_deg = 8.0;          // スイッチと角度の食い違いの許し
  double angle_min_deg = 0.0;       // 角度の範囲
  double angle_max_deg = 100.0;
  int adc_rail_lo = 40;             // 生の値のレール
  int adc_rail_hi = 4055;
  int cal_min_span = 300;           // 2 点の生の値の最小の差
  double angle_ema = 0.3;           // 平均の重み
  uint32_t stall_window_ms = 1500;  // 角度が変わらない
  double stall_min_deg = 1.0;
  uint32_t move_timeout_ms = 20000; // 1 回の動きの上限
  uint32_t ui_hold_timeout_ms = 300;    // 画面の hold の途切れ
  uint32_t ui_link_timeout_ms = 1000;   // 画面の ping の途切れ（接続が切れた）
  uint32_t precheck_timeout_ms = 3000;  // 昇降部の確かめ待ち
  uint32_t lift_state_timeout_ms = 2500; // 昇降部の state の途切れ
  uint32_t arm_period_ms = 100;     // arm を送る周期（hve LIFT_ARM_PERIOD_MS と同じ）
  double deploy_angle_deg = 90.0;   // 展開＝水平（§2）。水平の角度は 90° で固定
  double over_raise_deg = 5.0;      // 展開位置のスイッチが付いていないときの起こし過ぎ（§11.3）
  // --- 先端（§12.4。すべて仮。実機で決める）---
  uint32_t tip_step_hz = 500;       // 歩進の速さ（ハーフステップ。28BYJ-48 が脱調しない範囲で合わせる）
  int tip_dir_down = +1;            // 下げる向き（向きが逆なら -1 にする。実機で確かめる §12.1）
  uint32_t tip_range_period_ms = 100;   // 距離計を読む周期（§12.3）
  uint32_t tip_range_timeout_ms = 30;   // 距離計の読みの上限（§12.3）
  // --- 本システムからの指示と測定の流れ（§13.4。すべて仮。実機で決める）---
  uint32_t pc_link_timeout_ms = 1000;  // 本システムの ping の途切れ（§13.1）
  uint32_t lift_cmd_period_ms = 100;   // 昇降部へ hold・goto を送る周期（§13.2。hve LIFT_CMD_TIMEOUT_MS より短い）
  int meas_lower_speed = 30;           // 大まかに下げる速さ [mm/s]
  int meas_raise_speed = 50;           // 上げ戻す速さ [mm/s]
  int meas_range_target_min = 60;      // 本システムが渡す距離の範囲 [mm]（§13.4）
  int meas_range_target_max = 400;
  int meas_range_confirm = 3;          // 距離を続けて読む回数（100 ms ごと）
  int meas_lower_max_mm = 600;         // 本システムが渡す下げる量の上限の上限 [mm]
  int meas_tip_max_steps = 4096;       // 先端を下げる歩数の上限（ハーフステップ。ストロークは未定 FK-V1。実機で決める）
  // --- 動く前の警告の音（§16.5。すべて仮。実機で決める）---
  uint32_t warn_preroll_ms = 2000;       // 動き出す前に鳴らしてから待つ時間（spec §7。仮）
  uint32_t warn_period_ms = 100;         // ラズパイへ頼む周期
  uint32_t warn_reply_timeout_ms = 600;  // 最後の返事がこれ以内で playing:true なら鳴っている
  int warn_off_repeat = 3;               // 止めたあと on:false を送る回数
};

// §11.3: OVER_RAISE は ANGLE_RANGE より内側で効く
static_assert(ArmConfig().over_raise_deg < ArmConfig().angle_max_deg - 90.0,
              "ARM_OVER_RAISE_DEG < ARM_ANGLE_MAX - 90 でなければならない");
