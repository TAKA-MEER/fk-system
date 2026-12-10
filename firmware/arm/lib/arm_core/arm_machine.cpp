#include "arm_machine.h"

#include <cmath>

#include "drum.h"

const char* arm_state_name(ArmState state) {
  switch (state) {
    case ArmState::BOOT:
      return "BOOT";
    case ArmState::IDLE:
      return "IDLE";
    case ArmState::PRECHECK:
      return "PRECHECK";
    case ArmState::MOVING:
      return "MOVING";
    case ArmState::HOLD:
      return "HOLD";
    case ArmState::FAULT:
      return "FAULT";
    case ArmState::ESTOP:
      return "ESTOP";
  }
  return "BOOT";
}

namespace {

bool elapsed(uint32_t now_ms, uint32_t at_ms, uint32_t limit_ms) {
  return (now_ms - at_ms) > limit_ms;
}

}  // namespace

void ArmMachine::enter_fault(FaultReason reason) {
  state_ = (reason == FaultReason::ESTOP) ? ArmState::ESTOP : ArmState::FAULT;
  reason_ = reason;
  ++seq_;
  prev_duty_ = 0.0;
  warn_preroll_ = false;  // 待ちの段も終わる（§16.1）
}

void ArmMachine::start_move(bool to_deploy, bool held, bool jog, uint32_t now_ms) {
  held_ = held;
  jog_ = jog;
  if (jog) {
    // 寸動は角度で動かない（§2）。向きだけ覚えておく
    target_deg_ = to_deploy ? cfg_.deploy_angle_deg : cal_.stow_angle_deg;
    move_kind_ = to_deploy ? MoveKind::NORMAL : MoveKind::STOW;
  } else if (to_deploy) {
    target_deg_ = cfg_.deploy_angle_deg;
    move_kind_ = MoveKind::NORMAL;
  } else {
    target_deg_ = cal_.stow_angle_deg;
    move_kind_ = MoveKind::STOW;
  }
  move_started_ms_ = now_ms;
  stall_ref_set_ = false;
  // 動き出す前の待ち（§16.1）。寸動は待たない（2026-12-10）。TIMEOUT の始点と STALL の窓は待ちが明けてから数えるため、
  // move_started_ms_ は待ちの終わりで入れ直す。保持のずれ戻しからは来ない（そちらは待たない）
  warn_preroll_ = !jog;
  preroll_started_ms_ = now_ms;
  move_raising_ = to_deploy;
  state_ = ArmState::MOVING;
  if (!have_ping_) {
    last_ping_ms_ = now_ms;
  }
}

ArmOutput ArmMachine::step(const ArmInput& in) {
  const uint32_t now = in.now_ms;
  const double dt_s = stepped_ ? static_cast<double>(now - last_step_ms_) / 1000.0 : 0.01;
  last_step_ms_ = now;
  stepped_ = true;

  // --- 角度の読み（5 回の中央値 → EMA。§2）---
  reader_.push(in.adc_raw);
  double angle = 0.0;
  bool angle_valid = false;
  if (reader_.valid()) {
    double a = 0.0;
    if (cal_angle(cal_, cfg_, static_cast<int>(reader_.filtered_raw()), &a)) {
      angle = a;
      angle_valid = true;
    }
  }
  const bool calibrated = cal_done(cal_, cfg_);

  // --- 付いている機器（§11.1）。オフの機器の読みは判定に入れない。
  //     step() の入口で「押されていない」に置き換える（本番の経路で効かせる）---
  const bool stow_sw = equip_.stow_sw ? in.stow_sw_pressed : false;
  const bool deploy_sw = equip_.deploy_sw ? in.deploy_sw_pressed : false;

  // --- 画面の ping / hold の時刻を覚える ---
  bool ui_event = in.ui.kind != UiKind::NONE;
  if (in.ui.kind == UiKind::PING) {
    last_ping_ms_ = now;
    have_ping_ = true;
  }
  // --- 本システムの hello / ping の時刻を覚える（§13.1・§13.3）---
  const bool pc_event = in.pc.kind != PcKind::NONE;
  if (in.pc.kind == PcKind::HELLO) {
    pc_hello_ = true;
  } else if (in.pc.kind == PcKind::PING) {
    // hello の前は捨てる（§13.1。来るまでほかの指示は捨てる）
    if (pc_hello_) {
      last_pc_ping_ms_ = now;
      have_pc_ping_ = true;
    }
  }
  const bool pc_link_now =
      pc_hello_ && have_pc_ping_ && !elapsed(now, last_pc_ping_ms_, cfg_.pc_link_timeout_ms);
  if (in.ui.kind == UiKind::HOLD || in.ui.kind == UiKind::JOG) {
    last_hold_ms_ = now;
    have_hold_ = true;
  }

  // --- 格納の確かめの受け付け（§14.2。/ws/pc だけ。判定はここ arm_core）---
  // WAIVER(demo): W-4 人が目で確かめたら「格納位置にある」と送る（§5.1。起動したら消えている）
  bool cal_changed = false;
  bool equip_changed = false;
  // stow_confirm を受けられる状態か（ドラムの出力 0・IDLE・基準合わせ有り・角度が窓の中・測定の流れの途中ではない）
  const bool can_stow_confirm = !equip_.stow_sw && state_ == ArmState::IDLE && calibrated &&
                                angle_valid &&
                                angle <= cal_.stow_angle_deg + cfg_.deadband_deg &&
                                prev_duty_ == 0.0 && !in.measure_active;
  if (in.pc.kind == PcKind::STOW_CONFIRM && pc_hello_) {
    if (can_stow_confirm) {
      stow_confirmed_ = true;
    } else {
      stow_confirm_rejected_ = true;
      stow_confirm_rejected_ms_ = now;
    }
  }

  // --- 基準合わせ（§5）。cal はどの状態でも受けるが、格納位置の点は
  //     格納位置のスイッチが押されているときだけ受ける。スイッチがオフ（付いていない）
  //     なら見ずに受ける（§11.3。人が目で確かめて押す）---
  if (in.ui.kind == UiKind::CAL) {
    const int raw = reader_.median_raw();
    if (in.ui.cal_stow_point) {
      if (stow_sw || !equip_.stow_sw) {
        cal_.has_stow = true;
        cal_.stow_adc = raw;
        cal_changed = true;  // 基準合わせの変更で stow_confirmed を消す（§14.2）
        if (in.ui.has_stow_angle) {
          cal_.stow_angle_deg = in.ui.stow_angle_deg;
        }
      }
    } else {
      cal_.has_level = true;
      cal_.level_adc = raw;
      cal_changed = true;  // 基準合わせの変更で stow_confirmed を消す（§14.2）
      if (in.ui.has_stow_angle) {
        cal_.stow_angle_deg = in.ui.stow_angle_deg;
      }
    }
  }

  const bool was_boot = (state_ == ArmState::BOOT);

  // --- 本システムの指示の受け付け（§13.1。hello の前は捨てる）---
  // 測定の流れの間はドラムの goto を受けない（stop・estop は受ける §13.2。
  // measure は MeasureMachine が消費する）
  const bool latched0 = (state_ == ArmState::FAULT || state_ == ArmState::ESTOP);
  if (pc_event && !latched0) {
    if (in.pc.kind == PcKind::HELLO || in.pc.kind == PcKind::PING ||
        in.pc.kind == PcKind::MEASURE) {
      // hello・ping は時刻の記録だけ。measure は MeasureMachine の担当
    } else if (!pc_hello_) {
      // hello の前に来た指示は捨てる
    } else if (in.pc.kind == PcKind::ESTOP) {
      enter_fault(FaultReason::ESTOP);
    } else if (in.pc.kind == PcKind::STOP) {
      if (state_ == ArmState::MOVING || state_ == ArmState::PRECHECK) {
        state_ = ArmState::IDLE;
        prev_duty_ = 0.0;
        move_from_pc_ = false;
      }
    } else if (in.pc.kind == PcKind::GOTO) {
      if (!in.measure_active && calibrated) {
        if (in.pc.to_deploy) {
          if (state_ == ArmState::IDLE || state_ == ArmState::HOLD) {
            state_ = ArmState::PRECHECK;
            precheck_started_ms_ = now;
            precheck_entered_tick_ms_ = now;
            target_deg_ = cfg_.deploy_angle_deg;
            move_kind_ = MoveKind::NORMAL;
            held_ = false;
            jog_ = false;
            move_from_pc_ = true;
            if (!have_ping_) {
              last_ping_ms_ = now;
            }
          }
        } else if (state_ == ArmState::IDLE || state_ == ArmState::HOLD) {
          start_move(false, false, false, now);
          move_from_pc_ = true;
        }
      }
    }
  }

  // --- 状態に応じた指示の受け付け ---
  const bool latched = (state_ == ArmState::FAULT || state_ == ArmState::ESTOP);
  if (ui_event && !latched) {
    switch (in.ui.kind) {
      case UiKind::ESTOP:
        enter_fault(FaultReason::ESTOP);
        break;
      case UiKind::STOP:
        if (state_ == ArmState::MOVING || state_ == ArmState::PRECHECK) {
          state_ = ArmState::IDLE;
          prev_duty_ = 0.0;
        }
        break;
      case UiKind::EQUIP:
        // §11.2: 受けるのはドラムの出力が 0 で PRECHECK・MOVING でないときだけ
        // （BOOT・IDLE・HOLD は出力が 0）。先端が動いている間も受けない（§12.2）
        // 測定の流れの間も受けない（§13.2）
        if (state_ == ArmState::PRECHECK || state_ == ArmState::MOVING || in.tip_moving ||
            in.measure_active) {
          equip_rejected_ = true;
          equip_rejected_ms_ = now;
        } else {
          equip_ = in.ui.equip;  // 受けたら次の周期から効かせる（保存は呼び出し側）
          equip_changed = true;  // equip の変更で stow_confirmed を消す（§14.2）
        }
        break;
      case UiKind::GOTO:
      case UiKind::HOLD:
      case UiKind::JOG: {
        // §12.2: 先端が動いている間はドラムを動かす指示を受けない
        // （同時に動かさない。stop・estop は受ける）
        // §13.2: 測定の流れの間も受けない（stop・estop は受ける）
        if (in.tip_moving || in.measure_active) {
          break;
        }
        move_from_pc_ = false;  // 画面の指示の動きは画面の ping で見る（§13.3）
        const bool held = (in.ui.kind == UiKind::HOLD);
        const bool jog = (in.ui.kind == UiKind::JOG);
        const bool to_deploy = in.ui.to_deploy;
        if (jog) {
          // 基準合わせが無くても寸動だけは受ける（§2）。寸動のデューティで動く
          if (to_deploy) {
            // 起こす向きはどこから始めても PRECHECK を通す（§6。格納位置からに限らない）
            if (state_ == ArmState::IDLE || state_ == ArmState::HOLD) {
              state_ = ArmState::PRECHECK;
              precheck_started_ms_ = now;
              precheck_entered_tick_ms_ = now;
              target_deg_ = cfg_.deploy_angle_deg;
              move_kind_ = MoveKind::NORMAL;
              held_ = false;
              jog_ = true;
              if (!have_ping_) {
                last_ping_ms_ = now;
              }
            }
          } else if (state_ == ArmState::IDLE || state_ == ArmState::HOLD) {
            start_move(false, false, true, now);
          }
        } else if (!calibrated) {
          // 基準合わせが済んでいない間は角度で動かない（§2）
          break;
        } else if (to_deploy) {
          // 起こす向きはどこから始めても PRECHECK を通す（§6。格納位置からに限らない）
          if (state_ == ArmState::IDLE || state_ == ArmState::HOLD) {
            state_ = ArmState::PRECHECK;
            precheck_started_ms_ = now;
            precheck_entered_tick_ms_ = now;
            target_deg_ = cfg_.deploy_angle_deg;
            move_kind_ = MoveKind::NORMAL;
            held_ = held;
            jog_ = false;
            if (!have_ping_) {
              last_ping_ms_ = now;
            }
          }
        } else if (state_ == ArmState::IDLE || state_ == ArmState::HOLD) {
          start_move(false, held, false, now);
        }
        break;
      }
      default:
        break;
    }
  } else if (ui_event && latched) {
    if (in.ui.kind == UiKind::CLEAR) {
      // 解除（§5）。seq が古ければ解かない
      if (in.ui.clear_seq == seq_ && seq_ != 0) {
        state_ = ArmState::IDLE;
        reason_ = FaultReason::NONE;
        prev_duty_ = 0.0;
      }
    } else if (in.ui.kind == UiKind::EQUIP) {
      // §11.2: FAULT・ESTOP でも受けられるが、解かない（解くのは解除だけ）。
      // 先端が動いている間は受けない（§12.2）
      if (in.tip_moving) {
        equip_rejected_ = true;
        equip_rejected_ms_ = now;
      } else {
        equip_ = in.ui.equip;
        equip_changed = true;  // equip の変更で stow_confirmed を消す（§14.2）
      }
    }
  }
  // FAULT/ESTOP のあいだは estop の再送すら無視する（解除だけ受ける）

  // --- 止める条件（§4）。FAULT/ESTOP のあいだはもう止まっている ---
  if (!latched) {
    FaultInput fi;
    fi.deploy_sw_pressed = deploy_sw;
    fi.stow_sw_pressed = stow_sw;
    fi.deploy_sw_equipped = equip_.deploy_sw;
    fi.stow_sw_equipped = equip_.stow_sw;
    fi.adc_raw = in.adc_raw;
    fi.angle_valid = angle_valid;
    fi.angle_deg = angle;
    fi.calibrated = calibrated;
    fi.stow_angle_deg = cal_.stow_angle_deg;
    fi.raising = (prev_duty_ > 0.0);
    fi.estop = false;  // estop の指示は上の受け付けで処理する（二重に数えない）
    // STALL: デューティが最小以上のまま窓の間に角度の変化が最小未満
    // 待ちの段（§16.1）は数えない（角度が変わらなくても STALL にしない）
    // 寸動はデューティが duty_min 未満でも、寸動のデューティが出ている（0 でない）間数える（§16.6 WP-ARM-12）
    const bool stall_counting_duty =
        jog_ ? (prev_duty_ != 0.0) : (std::fabs(prev_duty_) >= cfg_.duty_min);
    if (!warn_preroll_ && state_ == ArmState::MOVING && stall_counting_duty && angle_valid) {
      if (!stall_ref_set_) {
        stall_ref_angle_ = angle;
        stall_ref_ms_ = now;
        stall_ref_set_ = true;
      } else if (elapsed(now, stall_ref_ms_, cfg_.stall_window_ms)) {
        if (std::fabs(angle - stall_ref_angle_) < cfg_.stall_min_deg) {
          fi.stalled = true;
        } else {
          stall_ref_angle_ = angle;
          stall_ref_ms_ = now;
        }
      }
    }
    // TIMEOUT: 1 回の動きが上限を越えた（待ちの段は数えない §16.1）
    if (!warn_preroll_ && state_ == ArmState::MOVING && elapsed(now, move_started_ms_, cfg_.move_timeout_ms)) {
      fi.move_timeout = true;
    }
    // LIFT_LINK: 起こす向きに昇降部の state が届かない・link が true でない
    // 待ちの段も効く（§16.1。デューティはまだ 0 なので向きは move_raising_ で見る）
    bool lift_link_bad_now = false;
    if (fi.raising || (warn_preroll_ && move_raising_)) {
      const bool stale = !in.have_lift_state ||
                         elapsed(now, in.lift_state_at_ms, cfg_.lift_state_timeout_ms);
      const bool link_down = !(in.have_lift_state && in.lift.link == ArmTri::YES);
      // 起こしている間は out == YES も見る（§6。false / null なら LIFT_LINK）
      const bool out_down = !(in.have_lift_state && in.lift.out == ArmTri::YES);
      fi.lift_link_bad = stale || link_down || out_down;
      lift_link_bad_now = fi.lift_link_bad;
    }
    const FaultReason f = check_faults(cfg_, fi);
    if (f != FaultReason::NONE) {
      if (f == FaultReason::ESTOP) {
        enter_fault(FaultReason::ESTOP);
      } else {
        enter_fault(f);
      }
    } else if (warn_preroll_ && move_raising_ && lift_link_bad_now) {
      // 待ちの段でも昇降部との確かめが切れたら動かさずに止める（§16.1）
      enter_fault(FaultReason::LIFT_LINK);
    } else if (!equip_.deploy_sw && fi.raising && angle_valid &&
               angle > 90.0 + cfg_.over_raise_deg) {
      // §11.3: 展開位置のスイッチが無いときは角度で起こし過ぎを止める（OVER_RAISE）
      enter_fault(FaultReason::OVER_RAISE);
    }
  }

  // --- UI_LINK（§4）・PC_LINK（§13.3）。どちらも FAULT にはしない。止めて IDLE に戻る。
  //     指示した側の ping だけを見る（逆の側は見ない。§13.3）---
  if (state_ == ArmState::MOVING) {
    bool link_dead = false;
    if (move_from_pc_) {
      // 本システムが指示した動きは本システムの ping だけを見る
      if (!have_pc_ping_ || elapsed(now, last_pc_ping_ms_, cfg_.pc_link_timeout_ms)) {
        link_dead = true;
      }
    } else {
      if (held_ || jog_) {
        // hold（寸動も同じ扱い。§9 の hold の途切れ）が途切れた
        if (have_hold_ && elapsed(now, last_hold_ms_, cfg_.ui_hold_timeout_ms)) {
          link_dead = true;
        }
      }
      // どの操作でも、動いている間に ping が途切れたら止める
      if (elapsed(now, last_ping_ms_, cfg_.ui_link_timeout_ms)) {
        link_dead = true;
      }
    }
    if (link_dead) {
      state_ = ArmState::IDLE;
      prev_duty_ = 0.0;
      held_ = false;
      jog_ = false;
      move_from_pc_ = false;
    }
  }

  // --- 状態ごとの動き ---
  double duty = 0.0;
  if (state_ == ArmState::BOOT) {
    state_ = ArmState::IDLE;
  } else if (state_ == ArmState::PRECHECK) {
    // §6: state.arm.link == true && state.arm.out == true を受けたら MOVING へ
    const bool ready = now != precheck_entered_tick_ms_ && in.have_lift_state &&
                       in.lift.link == ArmTri::YES && in.lift.out == ArmTri::YES;
    if (ready) {
      // 寸動の PRECHECK を経た動きは寸動のまま（角度では動かない）
      state_ = ArmState::MOVING;
      move_started_ms_ = now;
      stall_ref_set_ = false;
      // 動き出す前の待ち（§16.1。PRECHECK を通って MOVING に入るときも待つ）。寸動は待たない
      warn_preroll_ = !jog_;
      preroll_started_ms_ = now;
      move_raising_ = true;
      if (!have_ping_) {
        last_ping_ms_ = now;
      }
    } else if (elapsed(now, precheck_started_ms_, cfg_.precheck_timeout_ms)) {
      state_ = ArmState::IDLE;
      precheck_failed_ = true;
      prev_duty_ = 0.0;
      jog_ = false;
      held_ = false;
    }
  }
  // PRECHECK を通って MOVING に入った周期も MOVING の動きを出す（寸動はその周期から出る §16.6）
  if (state_ == ArmState::MOVING) {
    // 待ちの段（§16.1）: デューティ 0 のまま数え、明けたら TIMEOUT・STALL の始点を入れ直す
    bool in_preroll = false;
    if (warn_preroll_) {
      if (now - preroll_started_ms_ >= cfg_.warn_preroll_ms) {
        warn_preroll_ = false;
        move_started_ms_ = now;
        stall_ref_set_ = false;
      } else {
        in_preroll = true;
      }
    }
    if (in_preroll) {
      duty = 0.0;
    } else if (jog_) {
      // 寸動: 寸動のデューティ（起こす jog_duty_raise／下ろす jog_duty_lower）。向きの先のスイッチで止まる
      const bool to_deploy = (move_kind_ == MoveKind::NORMAL);
      if (to_deploy) {
        duty = deploy_sw ? 0.0 : cfg_.jog_duty_raise;
        if (deploy_sw) {
          state_ = ArmState::IDLE;
          duty = 0.0;
        }
      } else {
        duty = stow_sw ? 0.0 : -cfg_.jog_duty_lower;
        if (stow_sw) {
          state_ = ArmState::IDLE;
          duty = 0.0;
        }
      }
      // 寸動は角度に依らない（§2）。ANGLE_RANGE は check_faults で効く
    } else if (angle_valid) {
      DrumInput di;
      di.target_deg = target_deg_;
      di.angle_deg = angle;
      di.prev_duty = prev_duty_;
      di.dt_s = dt_s;
      di.stow_sw_pressed = stow_sw;
      di.deploy_sw_pressed = deploy_sw;
      di.kind = move_kind_;
      di.stow_angle_deg = cal_.stow_angle_deg;
      duty = drum_step(cfg_, di);
      if (move_kind_ == MoveKind::STOW &&
          (stow_sw || (!equip_.stow_sw && angle <= cal_.stow_angle_deg + cfg_.deadband_deg))) {
        // 格納位置のスイッチが押されたのは到着（§4）。スイッチが無いときは
        // 角度で止める（§11.3。§3 の「格納では不感帯で止めない」の例外）
        state_ = ArmState::IDLE;
        duty = 0.0;
      } else if (move_kind_ == MoveKind::NORMAL && std::fabs(target_deg_ - angle) <= cfg_.deadband_deg) {
        state_ = ArmState::HOLD;
        duty = 0.0;
      }
    } else {
      // 角度が読めないときは動かない（ANGLE_RANGE は check_faults で FAULT にする）
      duty = 0.0;
    }
  } else if (state_ == ArmState::HOLD) {
    // 保持: モータを切る。ずれが閾値を越えたら目標へ戻す（§3）
    duty = 0.0;
    if (angle_valid && std::fabs(target_deg_ - angle) > cfg_.rehold_deg) {
      state_ = ArmState::MOVING;
      move_started_ms_ = now;
      stall_ref_set_ = false;
      held_ = false;
      jog_ = false;
      // 保持のずれ戻しは待たない（鳴らすだけ §16.1）
      warn_preroll_ = false;
      move_raising_ = target_deg_ > angle;
    }
  }
  // IDLE / FAULT / ESTOP は duty = 0

  // --- 格納の確かめを消す条件（§14.2。どれか 1 つで）---
  // WAIVER(demo): W-4 消す条件（ドラムが動き出す・IDLE を出る・窓を出る・読めない・基準合わせ・equip・FAULT/ESTOP）
  if (stow_confirmed_ &&
      (duty != 0.0 || state_ != ArmState::IDLE || !angle_valid || !calibrated ||
       angle > cal_.stow_angle_deg + cfg_.deadband_deg || cal_changed || equip_changed)) {
    stow_confirmed_ = false;
  }

  prev_duty_ = duty;
  last_angle_ = angle;
  last_angle_valid_ = angle_valid;

  // --- 送る arm の out（§6）。false は IDLE で格納位置のときだけ。食い違い・起動直後は null ---
  ArmTri lift_out = ArmTri::YES;
  // §11.3 と同じ扱い: stow_sw が無いときの食い違いは見ない（IDLE は下の明示の null）
  const bool mismatch = calibrated && angle_valid && equip_.stow_sw &&
                        ((stow_sw && angle > cal_.stow_angle_deg + cfg_.sw_tol_deg) ||
                         (!stow_sw && angle < cal_.stow_angle_deg - cfg_.sw_tol_deg));
  // §11.3: 格納位置のスイッチが無いときは out を false にしない（IDLE でも null）。
  // 「格納位置にある」とは言わない（昇降機の制御器の守りを弱めない）。
  // WAIVER(demo): W-4 例外。人が確かめた間（stow_confirmed）だけ false を送る（§14.2）
  if (mismatch || was_boot || (!equip_.stow_sw && state_ == ArmState::IDLE)) {
    lift_out = (!equip_.stow_sw && state_ == ArmState::IDLE && stow_confirmed_)
                   ? ArmTri::NO
                   : ArmTri::NUL;
  } else if (state_ == ArmState::IDLE && stow_sw) {
    lift_out = ArmTri::NO;
  } else {
    lift_out = ArmTri::YES;
  }

  ArmOutput out;
  out.duty = duty;
  out.state = state_;
  out.reason = reason_;
  out.lift_out = lift_out;
  out.angle_deg = angle;
  out.angle_valid = angle_valid;
  out.calibrated = calibrated;
  out.seq = seq_;
  out.precheck_failed = precheck_failed_;
  out.equip = equip_;
  out.equip_full = equip_.all_on();
  // --- stowed・deployed・pc_link・meas_ready（§13.1）---
  // WAIVER(demo): W-4 stow_sw オフで stow_confirmed が無いときは stowed を false（§14.2。§13.1 を改める）
  out.stowed = state_ == ArmState::IDLE && calibrated && angle_valid &&
               (equip_.stow_sw ? stow_sw : stow_confirmed_);
  out.deployed = state_ == ArmState::HOLD && move_kind_ == MoveKind::NORMAL &&
                 target_deg_ == cfg_.deploy_angle_deg;
  out.pc_link = pc_link_now;
  // WAIVER(demo): W-3 meas_ready を tip_range だけに緩める（§14.1）。meas_touch が false なら当てずに止める
  out.meas_ready = equip_.tip_range;
  out.meas_touch = equip_.tip_drive && equip_.tip_contact;
  out.stow_confirmed = stow_confirmed_;
  out.stow_confirm_wait = !stow_confirmed_ && !equip_.stow_sw && state_ == ArmState::IDLE &&
                          calibrated && angle_valid &&
                          angle <= cal_.stow_angle_deg + cfg_.deadband_deg && duty == 0.0 &&
                          !in.measure_active;
  if (stow_confirm_rejected_ && elapsed(now, stow_confirm_rejected_ms_, 1000)) {
    stow_confirm_rejected_ = false;
  }
  out.stow_confirm_rejected = stow_confirm_rejected_;
  // equip_rejected は 1 秒間 true にする（§11.2）
  if (equip_rejected_ && elapsed(now, equip_rejected_ms_, 1000)) {
    equip_rejected_ = false;
  }
  out.equip_rejected = equip_rejected_;
  if (state_ != ArmState::MOVING) {
    warn_preroll_ = false;  // MOVING を離れたら待ちの段も終わる（次の動きで入れ直す）
  }
  out.warn_on = (state_ == ArmState::MOVING);  // 待ちの段も含む（§16.1）
  out.warn_preroll = out.warn_on && warn_preroll_;
  // precheck_failed は IDLE に戻ったあと画面へ出し続けるため、成功したら消す
  if (state_ == ArmState::MOVING || state_ == ArmState::HOLD) {
    precheck_failed_ = false;
  }
  return out;
}
