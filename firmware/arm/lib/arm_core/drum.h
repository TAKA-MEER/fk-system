// 動かし方（DetailedDesign-arm.md §3）。Arduino.h は include しない。
#pragma once

#include "arm_config.h"

// 目標へ動かす向き
enum class MoveKind : int {
  NORMAL = 0,  // 目標の角度へ（展開は水平 90°）
  STOW = 1,    // 格納位置へ。stow_angle + ARM_STOW_CREEP_DEG より下では ARM_DUTY_MIN_LOWER で
};

struct DrumInput {
  double target_deg = 90.0;
  double angle_deg = 0.0;
  double prev_duty = 0.0;  // 符号つき。正で起こす
  double dt_s = 0.01;
  bool stow_sw_pressed = false;    // 格納位置のスイッチが押されている
  bool deploy_sw_pressed = false;  // 展開位置のスイッチが押されている
  MoveKind kind = MoveKind::NORMAL;
  double stow_angle_deg = 30.0;    // STOW のときの格納位置の角度
};

// 出力: デューティ（符号つき。正で起こす）。§3 の順で決める。
double drum_step(const ArmConfig& cfg, const DrumInput& in);
