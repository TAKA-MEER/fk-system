#include "tip_machine.h"

namespace {

// elapsed は arm_machine.cpp と同じ（呼び出し側と共有しない。Arduino.h を含まない）
bool elapsed(uint32_t now_ms, uint32_t at_ms, uint32_t limit_ms) {
  return (now_ms - at_ms) > limit_ms;
}

}  // namespace

uint8_t tip_coils(int phase) {
  // ハーフステップ 8 相（1-2 相励磁。隣の相とは 1 本ずつ違う）。
  // bit 0〜3 が 4 本のコイル（IN1〜IN4）。
  static constexpr uint8_t kCoils[8] = {
      0b0001,  // 相 0
      0b0011,  // 相 1
      0b0010,  // 相 2
      0b0110,  // 相 3
      0b0100,  // 相 4
      0b1100,  // 相 5
      0b1000,  // 相 6
      0b1001,  // 相 7
  };
  int p = phase % 8;
  if (p < 0) {
    p += 8;
  }
  return kCoils[p];
}

TipOutput TipMachine::step(const TipInput& in) {
  const uint32_t now = in.now_ms;

  // --- 画面の ping / tip の時刻を覚える（ドラムと同じ。§12.2）---
  if (in.ui.kind == UiKind::PING) {
    last_ping_ms_ = now;
    have_ping_ = true;
  }
  if (in.measure_active) {
    // 測定の流れの間は画面からの寸動を受けない（§13.2）。測定の流れの指示で動く。
    // 画面の ping・hold の途切れは見ない（指示した側は本システム。§13.3）
    requested_dir_ = in.measure_dir;
    last_tip_ms_ = now;
    have_tip_ = true;
    last_ping_ms_ = now;
    have_ping_ = true;
  } else if (in.ui.kind == UiKind::TIP) {
    requested_dir_ = in.ui.tip_down ? cfg_.tip_dir_down : -cfg_.tip_dir_down;
    last_tip_ms_ = now;
    have_tip_ = true;
    if (!have_ping_) {
      // ping が一度も来ていないときは、tip が来た今を接続が生きているとみなす
      // （ArmMachine::start_move と同じ考え）
      last_ping_ms_ = now;
      have_ping_ = true;
    }
  }
  if (in.ui.kind == UiKind::STOP || in.ui.kind == UiKind::ESTOP) {
    requested_dir_ = 0;  // 止める・非常停止は向きを消す（押している間だけ §12.2）
  }

  int dir = requested_dir_;

  // --- 押している間だけ動く。tip が ARM_UI_HOLD_TIMEOUT_MS 来なければ止める ---
  if (have_tip_ && elapsed(now, last_tip_ms_, cfg_.ui_hold_timeout_ms)) {
    dir = 0;
    requested_dir_ = 0;
  }
  // --- 画面の ping が ARM_UI_LINK_TIMEOUT_MS 来なくても止める（ドラムと同じ）---
  if (have_ping_ && elapsed(now, last_ping_ms_, cfg_.ui_link_timeout_ms)) {
    dir = 0;
    requested_dir_ = 0;
  }

  // --- 動かせるのは tip_drive がオンのときだけ（§12.2）---
  if (!in.equip.tip_drive) {
    dir = 0;
  }

  // --- 腕のドラムが動いている間は先端は動かない（§12.2。PRECHECK・MOVING・出力が 0 でない）---
  if (in.arm_state == ArmState::PRECHECK || in.arm_state == ArmState::MOVING ||
      in.drum_duty != 0.0) {
    dir = 0;
  }

  // --- ESTOP では動かさない。FAULT では上げる向きだけ（spec §1。盤から離れる向き）---
  if (in.arm_state == ArmState::ESTOP) {
    dir = 0;
  } else if (in.arm_state == ArmState::FAULT && dir == cfg_.tip_dir_down) {
    dir = 0;
  }

  // --- 下げる向きは、tip_contact がオンで接触のスイッチが押されていれば 0 ---
  //     （押され始めたら即時に止める。押されている間は下げる指示を受けない §12.2）
  const bool contact = in.equip.tip_contact && in.contact_pressed;
  if (contact && dir == cfg_.tip_dir_down) {
    dir = 0;
  }

  steps_ += in.steps_elapsed;

  TipOutput out;
  out.dir = dir;
  out.steps = steps_;
  out.contact = contact;
  out.moving = (dir != 0);
  return out;
}
