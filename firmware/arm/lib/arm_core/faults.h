// 止める条件（DetailedDesign-arm.md §4）。Arduino.h は include しない。
#pragma once

#include "arm_config.h"

// §4 の 8 つの理由（UI_LINK は FAULT にしない。止めて IDLE に戻る）
enum class FaultReason : int {
  NONE = 0,
  LIMIT_DEPLOY,   // 展開位置のスイッチが押された（起こし過ぎ）
  ANGLE_RANGE,    // 生の値がレールの外、または角度が範囲の外
  ESTOP,          // 画面の非常停止
  STALL,          // 回しているのに角度が変わらない
  TIMEOUT,        // 1 回の動きが上限を越えた
  SW_MISMATCH,    // スイッチと角度が食い違う
  LIFT_LINK,      // 起こす向きに昇降部の link が切れた
  UI_LINK,        // 画面の ping が途切れた（FAULT にはしない）
  OVER_RAISE,     // 展開位置のスイッチが付いていないときの起こし過ぎ（§11.3）
};

const char* fault_reason_name(FaultReason reason);

struct FaultInput {
  bool deploy_sw_pressed = false;
  bool stow_sw_pressed = false;
  // 付いている機器（§11.3）。オフの機器の SW_MISMATCH は両方とも見ない
  bool deploy_sw_equipped = true;
  bool stow_sw_equipped = true;
  int adc_raw = 0;          // 生の値（レールの判定に使う）
  bool angle_valid = false; // 角度が読めているか
  double angle_deg = 0.0;
  bool calibrated = false;
  double stow_angle_deg = 30.0;
  bool raising = false;     // 起こす向きに出している（前回のデューティが正）
  bool stalled = false;     // 角度が変わらない（状態機械が窓で確かめる）
  bool move_timeout = false;// 動きが上限を越えた（状態機械が確かめる）
  bool estop = false;       // 画面の非常停止
  bool lift_link_bad = false; // 起こす向きで昇降部の link が切れた・state が古い
};

// §4 の表の順で確かめる。どれもモータを切って FAULT に入る（ESTOP は ESTOP 状態）。
// UI_LINK はここでは返さない（状態機械が FAULT にせず IDLE で止める）。
FaultReason check_faults(const ArmConfig& cfg, const FaultInput& in);
