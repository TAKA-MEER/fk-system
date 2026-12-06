// 測定の流れ（DetailedDesign-arm.md §13.2）。Arduino.h は include しない。
// step() が制御の周期で呼ばれる 1 つの入口。本番と同じ順
// （ArmMachine::step() → TipMachine::step() → MeasureMachine::step()）で呼ぶ。
// 入力は ArmMachine・TipMachine の出力と、昇降部の state・本システム・画面の
// 指示。本システム（PC）と wsp-ARM-05 で決めた値を使う。
#pragma once

#include <cstdint>

#include "arm_codec.h"   // PcMsg・LiftFullState
#include "arm_config.h"  // ArmConfig
#include "arm_machine.h" // ArmState

enum class MeasPhase : int {
  IDLE = 0,  // idle
  LOWER,     // lower
  CONTACT,   // contact
  SAVED,     // saved
  TIP_UP,    // tip_up
  RAISE_BACK,// raise_back
};

enum class MeasResult : int {
  NONE = 0,  // null（まだ結果が無い）
  DONE,      // done
  NOT_REACHED,  // not_reached
  NO_CONTACT,   // no_contact
  STOPPED,      // stopped
  FAULT,        // fault
  REJECTED,     // rejected
};

const char* meas_phase_name(MeasPhase phase);
const char* meas_result_name(MeasResult result);

// 昇降部へ送る命令（§13.2。hve protocol-modules §2.1・§2.2 の形のまま）。
// 命令は呼び出し側（main.cpp）が ARM_LIFT_CMD_PERIOD_MS ごとに送る。
enum class LiftCmdKind : int {
  NONE = 0,
  HOLD_DOWN,  // hold dir:"down"（大まかに下げる）
  HOLD_STOP,  // hold dir:"stop"（やめる。release と対で出す）
  GOTO,       // goto（上げ戻す）
  RELEASE,    // release（持ち主を離す。stop と対で出す）
};

struct LiftCmd {
  LiftCmdKind kind = LiftCmdKind::NONE;
  int press = 0;      // 新しく始めるたびに増やす（接続ごと。§13.2）
  int speed = 0;      // mm/s（hold・goto のときだけ有効）
  int target_mm = 0;  // goto のときだけ有効
};

struct MeasureInput {
  uint32_t now_ms = 0;
  PcMsg pc;                     // 本システムの指示（無いときは PcKind::NONE。ArmMachine と同じもの）
  UiMsg ui;                     // 画面の指示（無いときは UiKind::NONE。ArmMachine と同じもの）
  bool pc_link = false;         // 本システムと繋がっているか（ArmMachine の出力。hello・ping どちらか途切れたら false）
  ArmState arm_state = ArmState::BOOT;  // 腕の状態（ArmMachine の出力）
  bool deployed = false;        // HOLD で展開位置か（§13.1）
  bool meas_ready = false;      // 測定の流れを受けられるか（§14.1 で tip_range だけに緩めた。§13.1）
  bool meas_touch = true;       // 先端で当てる機器がそろっているか（tip_drive && tip_contact。§14.1。既定は true）
  bool tip_moving = false;      // 先端が動いているか（TipMachine の出力）
  int tip_steps = 0;            // 先端の歩数（TipMachine の出力。contact で下げた歩数の数えに使う）
  bool tip_range_valid = false; // 距離計の読みが有るか
  int tip_range_mm = 0;         // 先端から天面までの距離（mm）
  bool contact_pressed = false; // 先端の接触のスイッチが押されている
  // 昇降部の state（無ければ have_lift_state=false）
  bool have_lift_state = false;
  LiftFullState lift;
  uint32_t lift_state_at_ms = 0;  // state を受けた時刻
};

struct MeasureOutput {
  MeasPhase phase = MeasPhase::IDLE;
  MeasResult result = MeasResult::NONE;
  const char* reason = nullptr;  // 結果の理由（無ければ nullptr＝null）
  int start_height_mm = 0;       // 測定の流れを始めたときの高さ（mm）
  int lowered_mm = 0;            // 下げた量（mm。始めの高さから今の高さを引いたもの）
  int tip_steps = 0;             // contact で下げた歩数（tip_up で戻す量）
  int id = 0;                    // 最後に受けた・拒んだ measure の id（0 は nullptr＝null）
  int touched = -1;              // 最後の流れで当てたか（-1=null。流していなければ null。§14.1）
  bool tip_clear = true;         // 先端が上がっているか（下げた歩数をすべて戻しているか §13.1）
  int tip_dir = 0;               // 先端の向き。+1=下げる、-1=上げる、0=止まっている（TipMachine の §12.1 の仮）
  bool tip_moving = false;       // 先端が動いているか
  LiftCmd cmds[3];               // 昇降部へ送る命令（最大 3 件。やめるときは stop → release の順。
                                // not_reached の移りは stop・release・goto の 3 件）
  int cmd_count = 0;
};

class MeasureMachine {
 public:
  explicit MeasureMachine(const ArmConfig& cfg) : cfg_(cfg) {}

  // 制御の周期で呼ばれる 1 つの入口（TipMachine::step() のあと）
  MeasureOutput step(const MeasureInput& in);

  bool active() const { return phase_ != MeasPhase::IDLE; }

 private:
  void abort(MeasResult result, const char* reason, MeasureOutput* out);
  void push_cmd(MeasureOutput* out, LiftCmdKind kind, int speed, int target_mm);

  const ArmConfig& cfg_;
  MeasPhase phase_ = MeasPhase::IDLE;
  MeasResult result_ = MeasResult::NONE;
  char reason_buf_[32] = {};  // 結果の理由（goto の理由は状態側の文字列を写す。消えたあとに指したままにしない）
  const char* reason_ = nullptr;

  void set_reason(const char* reason);
  int range_target_mm_ = 0;
  int lower_max_mm_ = 0;
  int last_measure_id_ = 0;      // 最後に受けた・拒んだ measure の id（0 はまだ無い）
  bool have_flow_ = false;       // 測定の流れを一度でも受けたか（tip_clear の基準に使う）
  int tip_baseline_steps_ = 0;   // 測定の流れを始めたときの先端の歩数（tip_clear の戻し先）
  int start_height_mm_ = 0;
  int lowered_mm_ = 0;
  int confirm_count_ = 0;
  int press_ = 0;          // 昇降部への press（新しく始めるたびに増やす）
  int contact_start_steps_ = 0;  // contact を始めたときの先端の歩数
  int contact_tip_steps_ = 0;    // contact で下げた歩数（tip_up で戻す量）
  bool saw_owner_arm_ = false;   // 昇降部の持ち主が arm のことを見たか（取って代わられた検知に使う）
  int touched_ = -1;             // 最後の流れで当てたか（-1=null。§14.1）
};
