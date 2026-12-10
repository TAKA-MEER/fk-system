// 状態機械（DetailedDesign-arm.md §5）。Arduino.h は include しない。
// step() が制御の周期で呼ばれる 1 つの入口。出力にデューティ・状態・理由・
// 送る arm の out（true/false/null）を返す。
#pragma once

#include <cstdint>

#include "angle.h"
#include "arm_codec.h"  // ArmTri・UiMsg・LiftArmState
#include "arm_equip.h"  // ArmEquip（付いている機器の切り替え §11）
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
  // 本システムの指示（無いときは PcKind::NONE。1 周期に最大 1 件。§13.1）
  PcMsg pc;
  bool measure_active = false;  // 測定の流れの間か（前回の MeasureMachine の出力。§13.2。
                                // 動いている間はドラムの goto／hold／jog と equip を受けない）
  // 昇降部の state（無ければ have_lift_state=false）
  bool have_lift_state = false;
  LiftArmState lift;
  uint32_t lift_state_at_ms = 0;  // state を受けた時刻
  bool tip_moving = false;  // 先端が動いているか（前回の TipMachine の出力 §12.2。
                            // 動いている間はドラムの goto／hold／jog と equip を受けない）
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
  bool stowed = false;    // 格納し終えているか（§13.1）
  bool deployed = false;  // HOLD で目標が展開位置（90°）か（§13.1）
  bool pc_link = false;   // 本システムと繋がっているか（§13.1）
  bool meas_ready = false;// 測定の流れを受けられる機器がそろっているか（§14.1 で tip_range だけに緩めた）
  bool meas_touch = false;// 先端で当てる機器がそろっているか（tip_drive && tip_contact。§14.1）
  bool stow_confirm_wait = false;    // 格納の確かめを受けられる状態で、まだ立っていない（§14.2）
  bool stow_confirmed = false;       // 格納を人が確かめた（NVS に書かない）
  bool stow_confirm_rejected = false;// stow_confirm を受けなかった（1 秒間）
  ArmEquip equip;                 // 付いている機器（§11.4。常に現在の構成）
  bool equip_full = true;         // 全部付いているか
  bool equip_rejected = false;    // 動いている間の equip 指示を受けなかった（1 秒間）
  bool warn_on = false;           // 警告の音を頼んでいるか（MOVING の間。待ちの段も含む §16.1）
  bool warn_preroll = false;      // 動き出す前の待ちの段か（§16.1）
};

class ArmMachine {
 public:
  explicit ArmMachine(const ArmConfig& cfg) : cfg_(cfg), reader_(cfg) {}

  // 制御の周期（既定 10 ms）で呼ばれる 1 つの入口
  ArmOutput step(const ArmInput& in);

  // 基準合わせの点（NVS への保存・読み出しは呼び出し側＝WP-ARM-02 が行う）
  void set_cal_points(const CalPoints& cal) { cal_ = cal; }
  const CalPoints& cal_points() const { return cal_; }

  // 付いている機器の構成（§11.1。NVS の読み出し・保存は呼び出し側が行う）
  void set_equip(const ArmEquip& equip) { equip_ = equip; }
  const ArmEquip& equip() const { return equip_; }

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
  ArmEquip equip_;  // 付いている機器の構成（既定は全部オン §11.1）
  bool equip_rejected_ = false;
  uint32_t equip_rejected_ms_ = 0;  // equip_rejected を 1 秒間 true にする始点
  uint32_t last_ping_ms_ = 0;
  bool have_ping_ = false;
  bool move_from_pc_ = false;  // 今の動きを見張る ping の持ち主（本システムか画面か。§13.3）
  bool pc_hello_ = false;      // 本システムの hello を受けたか（来るまでほかの指示は捨てる §13.1）
  uint32_t last_pc_ping_ms_ = 0;
  bool have_pc_ping_ = false;
  bool stow_confirmed_ = false;  // 格納を人が確かめた（§14.2。NVS に書かない。起動したら消えている）
  bool stow_confirm_rejected_ = false;
  uint32_t stow_confirm_rejected_ms_ = 0;  // stow_confirm_rejected を 1 秒間 true にする始点
  // STALL の窓: 窓の始点の角度と時刻
  double stall_ref_angle_ = 0.0;
  uint32_t stall_ref_ms_ = 0;
  bool stall_ref_set_ = false;
  double last_angle_ = 0.0;
  bool last_angle_valid_ = false;
  // 動き出す前の待ち（§16.1。MOVING の中の段。新しい状態は作らない）
  bool warn_preroll_ = false;        // 待ちの段の間だけ真
  uint32_t preroll_started_ms_ = 0;  // 待ちを始めた時刻（TIMEOUT・STALL はここから数えない）
  bool move_raising_ = false;        // 今の動きが起こす向きか（待ちの間の LIFT_LINK 用 §16.1）
};
