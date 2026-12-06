#include "measure_machine.h"

#include <cmath>
#include <cstring>

namespace {

// elapsed は arm_machine.cpp・tip_machine.cpp と同じ（呼び出し側と共有しない）
bool elapsed(uint32_t now_ms, uint32_t at_ms, uint32_t limit_ms) {
  return (now_ms - at_ms) > limit_ms;
}

}  // namespace

const char* meas_phase_name(MeasPhase phase) {
  switch (phase) {
    case MeasPhase::IDLE:
      return "idle";
    case MeasPhase::LOWER:
      return "lower";
    case MeasPhase::CONTACT:
      return "contact";
    case MeasPhase::SAVED:
      return "saved";
    case MeasPhase::TIP_UP:
      return "tip_up";
    case MeasPhase::RAISE_BACK:
      return "raise_back";
  }
  return "idle";
}

const char* meas_result_name(MeasResult result) {
  switch (result) {
    case MeasResult::NONE:
      return "null";
    case MeasResult::DONE:
      return "done";
    case MeasResult::NOT_REACHED:
      return "not_reached";
    case MeasResult::NO_CONTACT:
      return "no_contact";
    case MeasResult::STOPPED:
      return "stopped";
    case MeasResult::FAULT:
      return "fault";
    case MeasResult::REJECTED:
      return "rejected";
  }
  return "null";
}

void MeasureMachine::set_reason(const char* reason) {
  if (reason == nullptr) {
    reason_buf_[0] = '\0';
    reason_ = nullptr;
  } else {
    std::strncpy(reason_buf_, reason, sizeof(reason_buf_) - 1);
    reason_buf_[sizeof(reason_buf_) - 1] = '\0';
    reason_ = reason_buf_;
  }
}

void MeasureMachine::push_cmd(MeasureOutput* out, LiftCmdKind kind, int speed, int target_mm) {
  if (out->cmd_count >= 3) {
    return;
  }
  LiftCmd& cmd = out->cmds[out->cmd_count++];
  cmd.kind = kind;
  cmd.press = press_;
  cmd.speed = speed;
  cmd.target_mm = target_mm;
}

void MeasureMachine::abort(MeasResult result, const char* reason, MeasureOutput* out) {
  // §13.2「やめる」（どの phase でも）: 昇降機へは hold stop → release、
  // 先端は止める。自分からは上げ戻さない・続きをしない。
  phase_ = MeasPhase::IDLE;
  result_ = result;
  set_reason(reason);
  confirm_count_ = 0;
  saw_owner_arm_ = false;  // 前の流れの印を次の流れへ持ち越さない（差し戻し）
  push_cmd(out, LiftCmdKind::HOLD_STOP, 0, 0);
  push_cmd(out, LiftCmdKind::RELEASE, 0, 0);
  out->tip_dir = 0;
  out->tip_moving = false;
}

MeasureOutput MeasureMachine::step(const MeasureInput& in) {
  const uint32_t now = in.now_ms;
  MeasureOutput out;
  out.phase = phase_;

  // --- 昇降部の state の古さと持ち主の見方 ---
  // state が ARM_LIFT_STATE_TIMEOUT_MS 届かない間は「昇降部の state が途切れた」。
  const bool lift_stale =
      !in.have_lift_state || elapsed(now, in.lift_state_at_ms, cfg_.lift_state_timeout_ms);
  // 持ち主が arm でなくなった（取って代わられた）の見方（差し戻し）。
  // - 自分が昇降機を命じている phase（lower・raise_back）: 自分の今の press の
  //   命令を出したあと owner が arm になったのを見てから、arm でなくなったらやめる
  //   （自分で release したあとの null は正常）
  // - 自分が離している phase（contact・saved・tip_up）: owner が null は正常。
  //   null でも arm でもない（人など）ならやめる
  const bool commanding =
      (phase_ == MeasPhase::LOWER || phase_ == MeasPhase::RAISE_BACK);
  bool owner_lost = false;
  if (!lift_stale) {
    if (commanding) {
      if (in.lift.owner == "arm") {
        saw_owner_arm_ = true;
      }
      owner_lost = saw_owner_arm_ && in.lift.owner != "arm";
    } else {
      owner_lost = !in.lift.owner.empty() && in.lift.owner != "arm";
    }
  }

  // 下げた量（始めの高さから今の高さを引いたもの。上がれば負になるが、表示だけ）
  if (phase_ != MeasPhase::IDLE && in.have_lift_state && in.lift.has_height) {
    lowered_mm_ = start_height_mm_ - in.lift.height_mm;
  }

  // --- やめる条件（§13.2。どの phase でも。stop・非常停止・腕の FAULT・PC_LINK・
  //     昇降部の state の途切れ・持ち主が arm でなくなった）---
  if (phase_ != MeasPhase::IDLE) {
    if (in.pc.kind == PcKind::STOP || in.ui.kind == UiKind::STOP) {
      abort(MeasResult::STOPPED, "stop", &out);
    } else if (in.arm_state == ArmState::ESTOP) {
      abort(MeasResult::FAULT, "ESTOP", &out);
    } else if (in.arm_state == ArmState::FAULT) {
      abort(MeasResult::FAULT, "arm_fault", &out);
    } else if (!in.pc_link) {
      // 本システムと切れた（PC_LINK。FAULT にはしない）
      abort(MeasResult::STOPPED, "PC_LINK", &out);
    } else if (lift_stale) {
      abort(MeasResult::FAULT, "LIFT_LINK", &out);
    } else if (owner_lost) {
      abort(MeasResult::STOPPED, "owner", &out);
    }
  }

  if (phase_ == MeasPhase::IDLE) {
    // --- 測定の流れを始める指示（§13.2「受けるとき」）---
    if (in.pc.kind == PcKind::MEASURE) {
      // 受けた・拒んだどちらの measure の id も状態に返す（§13.1。まだ無ければ null）
      last_measure_id_ = in.pc.id;
      if (!in.deployed) {
        result_ = MeasResult::REJECTED;
        set_reason("not_deployed");
      } else if (!in.meas_ready) {
        result_ = MeasResult::REJECTED;
        set_reason("not_ready");
      } else if (in.tip_moving) {
        result_ = MeasResult::REJECTED;
        set_reason("tip_moving");
      } else if (!in.have_lift_state || lift_stale || !in.lift.has_height ||
                 !in.lift.height_ok) {
        // 昇降部の state が読めて高さが読めること（height_ok。原点を取る前を含む）
        result_ = MeasResult::REJECTED;
        set_reason("height_unknown");
      } else if (!in.pc_link) {
        result_ = MeasResult::REJECTED;
        set_reason("PC_LINK");
      } else {
        // 受けた: 新しい press で始める
        result_ = MeasResult::NONE;
        set_reason(nullptr);
        range_target_mm_ = in.pc.range_target_mm;
        lower_max_mm_ = in.pc.lower_max_mm;
        start_height_mm_ = in.lift.height_mm;
        lowered_mm_ = 0;
        confirm_count_ = 0;
        ++press_;
        have_flow_ = true;
        tip_baseline_steps_ = in.tip_steps;  // 下げた歩数を測る戻し先（tip_clear の基準）
        saw_owner_arm_ = false;  // 新しい press のたびに見た印を戻す（差し戻し）
        touched_ = 0;  // 受けた流れでは、まだ当てていない（当てずに止めたら false のまま。§14.1）
        phase_ = MeasPhase::LOWER;
        push_cmd(&out, LiftCmdKind::HOLD_DOWN, cfg_.meas_lower_speed, 0);
      }
    }
    out.phase = phase_;
  } else if (phase_ == MeasPhase::LOWER) {
    // --- lower: 距離計で決めた距離まで大まかに下げる（§13.2）---
    if (lowered_mm_ >= lower_max_mm_) {
      // 下げた量が上限に届いたら止めて、当てずに raise_back へ（結果 not_reached）
      result_ = MeasResult::NOT_REACHED;
      set_reason("lower_max");
      push_cmd(&out, LiftCmdKind::HOLD_STOP, 0, 0);
      push_cmd(&out, LiftCmdKind::RELEASE, 0, 0);
      ++press_;
      saw_owner_arm_ = false;  // 新しい press のたびに見た印を戻す（差し戻し）
      phase_ = MeasPhase::RAISE_BACK;
      push_cmd(&out, LiftCmdKind::GOTO, cfg_.meas_raise_speed, start_height_mm_);
    } else if (in.tip_range_valid && in.tip_range_mm <= range_target_mm_) {
      ++confirm_count_;
      if (confirm_count_ >= cfg_.meas_range_confirm) {
        // 距離が目標以下を ARM_MEAS_RANGE_CONFIRM 回続けて読んだら stop → release で止める
        push_cmd(&out, LiftCmdKind::HOLD_STOP, 0, 0);
        push_cmd(&out, LiftCmdKind::RELEASE, 0, 0);
        contact_start_steps_ = in.tip_steps;
        contact_tip_steps_ = 0;
        // WAIVER(demo): W-3 meas_touch が false なら contact・tip_up を通らず saved → raise_back（§14.1。先端に指示を出さない）
        if (in.meas_touch) {
          touched_ = 1;  // 当てる流れへ入った
          phase_ = MeasPhase::CONTACT;
        } else {
          phase_ = MeasPhase::SAVED;
        }
      } else {
        push_cmd(&out, LiftCmdKind::HOLD_DOWN, cfg_.meas_lower_speed, 0);
      }
    } else {
      // 距離計が「無し」の間も下げ続ける（50 cm より遠い）
      confirm_count_ = 0;
      push_cmd(&out, LiftCmdKind::HOLD_DOWN, cfg_.meas_lower_speed, 0);
    }
    out.phase = phase_;
  } else if (phase_ == MeasPhase::CONTACT) {
    // --- contact: 先端を下げる向きに動かす（§12 の TipMachine を使う）---
    const int lowered_steps = in.tip_steps - contact_start_steps_;
    contact_tip_steps_ = lowered_steps;
    if (lowered_steps >= cfg_.meas_tip_max_steps) {
      // ARM_MEAS_TIP_MAX_STEPS 下げても当たらなければ止めて tip_up へ（結果 no_contact）
      result_ = MeasResult::NO_CONTACT;
      set_reason("tip_max");
      phase_ = MeasPhase::TIP_UP;
      out.tip_dir = -cfg_.tip_dir_down;  // 上げる向き
      out.tip_moving = true;
    } else if (in.contact_pressed) {
      // 接触のスイッチが押されたら止めて saved へ（contact_tip_steps_ は下げた歩数の合計）
      phase_ = MeasPhase::SAVED;
      out.tip_dir = 0;
      out.tip_moving = false;
    } else {
      out.tip_dir = cfg_.tip_dir_down;  // 下げる向き
      out.tip_moving = true;
    }
    out.phase = phase_;
  } else if (phase_ == MeasPhase::SAVED) {
    // --- saved: 「値を保存しました」を状態に 1 周期出す（値は持たない。モックアップ）---
    out.phase = MeasPhase::SAVED;
    // WAIVER(demo): W-3 当てずに止めた流れは tip_up を通らず raise_back へ（§14.1）
    if (in.meas_touch) {
      phase_ = MeasPhase::TIP_UP;  // 次の周期から tip_up へ
    } else {
      // 先端には指示を出さない（下げていないので戻すものも無い。tip_clear は true のまま）
      ++press_;
      saw_owner_arm_ = false;  // 新しい press のたびに見た印を戻す（差し戻し）
      phase_ = MeasPhase::RAISE_BACK;
      push_cmd(&out, LiftCmdKind::GOTO, cfg_.meas_raise_speed, start_height_mm_);
    }
  } else if (phase_ == MeasPhase::TIP_UP) {
    // --- tip_up: contact で下げた歩数だけ先端を上げる（§13.2）---
    // contact_tip_steps_ は下げた歩数の合計（表示用）。残りは今の歩数から数える
    const int remaining_steps = in.tip_steps - contact_start_steps_;
    if (remaining_steps <= 0) {
      out.tip_dir = 0;
      out.tip_moving = false;
      ++press_;
      saw_owner_arm_ = false;  // 新しい press のたびに見た印を戻す（差し戻し）
      phase_ = MeasPhase::RAISE_BACK;
      push_cmd(&out, LiftCmdKind::GOTO, cfg_.meas_raise_speed, start_height_mm_);
    } else {
      out.tip_dir = -cfg_.tip_dir_down;  // 上げる向き
      out.tip_moving = true;
    }
    out.phase = phase_;
  } else if (phase_ == MeasPhase::RAISE_BACK) {
    // --- raise_back: 昇降部へ goto を送り続ける（§13.2）---
    // state.goto は最後の goto を by・press つきで残す（hve protocol-modules §2.2）。
    // by が自分の名前（hello の name。"fk-arm"）で press が今の press のときだけ
    // ARRIVED・NOT_ARRIVED・PREEMPTED を読む（差し戻し。それ以外は「まだ」）
    const bool own_goto = in.lift.goto_by == "fk-arm" && in.lift.goto_press == press_;
    if (own_goto && in.lift.goto_status == "ARRIVED") {
      phase_ = MeasPhase::IDLE;
      if (result_ == MeasResult::NOT_REACHED || result_ == MeasResult::NO_CONTACT) {
        // 上の not_reached・no_contact を残す
      } else {
        result_ = MeasResult::DONE;
        set_reason("NONE");
      }
    } else if (own_goto && (in.lift.goto_status == "NOT_ARRIVED" ||
                            in.lift.goto_status == "PREEMPTED")) {
      // 着く前に止まった。止めて結果 fault（理由は昇降部の理由）
      phase_ = MeasPhase::IDLE;
      result_ = MeasResult::FAULT;
      set_reason(in.lift.goto_reason.empty() ? "goto" : in.lift.goto_reason.c_str());
      push_cmd(&out, LiftCmdKind::HOLD_STOP, 0, 0);
      push_cmd(&out, LiftCmdKind::RELEASE, 0, 0);
    } else {
      push_cmd(&out, LiftCmdKind::GOTO, cfg_.meas_raise_speed, start_height_mm_);
    }
    out.phase = phase_;
  }

  out.result = result_;
  out.reason = reason_;
  out.start_height_mm = start_height_mm_;
  out.lowered_mm = lowered_mm_;
  out.id = last_measure_id_;
  out.touched = touched_;
  // tip_clear（§13.1）: 一度も流していない、または下げた歩数をすべて戻している
  // （上げすぎても true）。やめたあと先端が下がったままなら false のまま
  out.tip_clear = !have_flow_ || in.tip_steps <= tip_baseline_steps_;
  // 表示の tip_steps は contact で下げた歩数（tip_up で戻す量）
  out.tip_steps = (phase_ == MeasPhase::CONTACT)
                      ? (in.tip_steps - contact_start_steps_)
                      : contact_tip_steps_;
  if (phase_ == MeasPhase::IDLE) {
    out.tip_dir = 0;
    out.tip_moving = false;
  }
  return out;
}
