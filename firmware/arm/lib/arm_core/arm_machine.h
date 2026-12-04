// 状態機械（DetailedDesign-arm.md §5）。Arduino.h は include しない。
// step() が制御の周期で呼ばれる 1 つの入口。出力にデューティ・状態・理由・
// 送る arm の out（true/false/null）を返す。
#pragma once

#include <cstdint>

#include "angle.h"
#include "arm_codec.h"  // ArmTri・UiMsg・LiftArmState
#include "drum.h"       // MoveKind
#include "faults.h"     // FaultReason

enum class ArmState : int {
  BOOT = 0,
  IDLE,
  PRECHECK,
  MOVING,
  HOLD,
  FAULT,
  ESTOP,
};

const char* arm_state_name(ArmState state);

struct ArmInput {
  uint32_t now_ms = 0;
  int adc_raw = 0;            // 角度の読み（生の値）
  bool stow_sw_pressed = false;   // 格納位置のスイッチが押されている
  bool deploy_sw_pressed = false; // 展開位置のスイッチが押されている
  // 画面の指示（無いときは UiKind::NONE。1 周期に最大 1 件）
  UiMsg ui;
  // 昇降部の state（無ければ have_lift_state=false）
  bool have_lift_state = false;
  LiftArmState lift;
  uint32_t lift_state_at_ms = 0;  // state を受けた時刻
};

struct ArmOutput {
  double duty = 0.0;            // 符号つき。正で起こす
  ArmState state = ArmState::BOOT;
  FaultReason reason = FaultReason::NONE;
  ArmTri lift_out = ArmTri::NUL;  // 送る arm の out
  double angle_deg = 0.0;
  bool angle_valid = false;
  bool calibrated = false;
  int seq = 0;                    // FAULT/ESTOP に入るたびに増える番号（clear が突き合わせる）
  bool precheck_failed = false;   // PRECHECK が時間切れで IDLE に戻った
};

class ArmMachine {
 public:
  explicit ArmMachine(const ArmConfig& cfg) : cfg_(cfg), reader_(cfg) {}

  // 制御の周期（既定 10 ms）で呼ばれる 1 つの入口
  ArmOutput step(const ArmInput& in);

  // 基準合わせの点（NVS への保存・読み出しは呼び出し側＝WP-ARM-02 が行う）
  void set_cal_points(const CalPoints& cal) { cal_ = cal; }
  const CalPoints& cal_points() const { return cal_; }

 private:
  void enter_fault(FaultReason reason);
  void start_move(bool to_deploy, bool held, bool jog, uint32_t now_ms);

  const ArmConfig& cfg_;
  AngleReader reader_;
  CalPoints cal_;
  ArmState state_ = ArmState::BOOT;
  FaultReason reason_ = FaultReason::NONE;
  int seq_ = 0;
  double prev_duty_ = 0.0;
  double target_deg_ = 90.0;
  MoveKind move_kind_ = MoveKind::NORMAL;
  bool held_ = false;   // hold 由来の動き（途切れたら止める）
  bool jog_ = false;    // 寸動（角度で動かない）

  uint32_t last_step_ms_ = 0;
  bool stepped_ = false;
  uint32_t move_started_ms_ = 0;
  uint32_t precheck_started_ms_ = 0;
  uint32_t precheck_entered_tick_ms_ = 0;  // 入った周期（入った周期では出ない）
  bool precheck_failed_ = false;
  uint32_t last_hold_ms_ = 0;
  bool have_hold_ = false;
  uint32_t last_ping_ms_ = 0;
  bool have_ping_ = false;
  // STALL の窓: 窓の始点の角度と時刻
  double stall_ref_angle_ = 0.0;
  uint32_t stall_ref_ms_ = 0;
  bool stall_ref_set_ = false;
  double last_angle_ = 0.0;
  bool last_angle_valid_ = false;
};
