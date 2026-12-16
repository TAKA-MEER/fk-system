#include <string>
// WP-ARM-01 の試験（env:native）。DetailedDesign-arm.md §9。
// ArmMachine::step() を通して書く（純関数だけの試験で済ませない）。
// 閾値の境界（直前と直後）を必ず入れる。
#include <unity.h>

#include <cmath>
#include <cstring>

#include "../../src/config.h"
#include "angle.h"
#include "arm_codec.h"
#include "arm_machine.h"
#include "drum.h"
#include "faults.h"
#include "range_gp2y0e03.h"
#include "measure_machine.h"
#include "ota_gate.h"
#include "tip_machine.h"
#include "warn_link.h"  // 警告の音の頼み（§16.2）

namespace {

// 基準合わせの点: 格納位置の生の値 1000（30°）、水平の生の値 2000（90°）
constexpr int kStowAdc = 1000;
constexpr int kLevelAdc = 2000;
constexpr double kStowDeg = 30.0;

int adc_for_angle(double deg) {
  return static_cast<int>(kStowAdc + (deg - kStowDeg) * (kLevelAdc - kStowAdc) / 60.0);
}

CalPoints cal_points() {
  CalPoints cal;
  cal.has_stow = true;
  cal.has_level = true;
  cal.stow_adc = kStowAdc;
  cal.level_adc = kLevelAdc;
  cal.stow_angle_deg = kStowDeg;
  return cal;
}

UiMsg ui_msg(UiKind kind, bool to_deploy = false) {
  UiMsg m;
  m.kind = kind;
  m.to_deploy = to_deploy;
  return m;
}

UiMsg equip_msg(const ArmEquip& equip) {
  UiMsg m;
  m.kind = UiKind::EQUIP;
  m.equip = equip;
  return m;
}

ArmEquip all_off_equip() {
  ArmEquip e;
  e.stow_sw = false;
  e.deploy_sw = false;
  e.tip_drive = false;
  e.tip_contact = false;
  e.tip_range = false;
  return e;
}

struct Rig {
  ArmConfig cfg;
  ArmMachine machine{cfg};
  uint32_t t = 0;
  bool ping = true;        // true なら毎周期 ping を送る
  bool lift_ready = true;  // true なら state.arm.link/out を true で送る
  bool have_lift = true;
  PcMsg next_pc;            // 次の周期に本システムから渡す指示（無いときは PcKind::NONE）
  bool measure_active = false;  // 測定の流れの間か（前回の MeasureMachine の出力 §13.2）
  bool tip_moving = false;  // true なら先端が動いている（前回の TipMachine の出力 §12.2）
  ArmTri lift_link = ArmTri::YES;
  ArmTri lift_out = ArmTri::YES;
  uint32_t lift_at = 0;
  ArmOutput out;
  // pass_preroll が直前の入力を繰り返すための覚え
  int last_adc_ = 0;
  bool last_stow_ = false;
  bool last_deploy_ = false;
  UiMsg last_ui_;
  bool have_last_ui_ = false;

  Rig() {
    machine.set_cal_points(cal_points());
    lift_at = 0;
  }

  // 10 ms 進める。ui を渡せばその指示で進める
  ArmOutput tick(int adc_raw, bool stow_sw, bool deploy_sw, const UiMsg* ui = nullptr) {
    t += 10;
    last_adc_ = adc_raw;
    last_stow_ = stow_sw;
    last_deploy_ = deploy_sw;
    if (ui != nullptr) {
      last_ui_ = *ui;
    } else {
      last_ui_ = ui_msg(UiKind::PING);
    }
    have_last_ui_ = true;
    ArmInput in;
    in.now_ms = t;
    in.adc_raw = adc_raw;
    in.stow_sw_pressed = stow_sw;
    in.deploy_sw_pressed = deploy_sw;
    if (ui != nullptr) {
      in.ui = *ui;
    } else if (ping) {
      in.ui = ui_msg(UiKind::PING);
    }
    if (have_lift) {
      in.have_lift_state = true;
      in.lift.link = lift_link;
      in.lift.out = lift_out;
      in.lift.attached = ArmTri::YES;
      in.lift_state_at_ms = lift_at;
      if (lift_ready) {
        in.lift_state_at_ms = t;
        lift_at = t;
      }
    }
    in.pc = next_pc;
    next_pc = PcMsg();  // 1 周期に最大 1 件（渡したら次の周期は無しに戻す）
    in.measure_active = measure_active;
    in.tip_moving = tip_moving;
    out = machine.step(in);
    return out;
  }

  // 角度を落着させる（中央値＋EMA が収束するまで同じ生の値を入れる）
  ArmOutput settle(double deg, bool stow_sw = false, bool deploy_sw = false, int steps = 50) {
    ArmOutput o;
    for (int i = 0; i < steps; ++i) {
      o = tick(adc_for_angle(deg), stow_sw, deploy_sw);
    }
    return o;
  }

  // 直前の入力のまま、動き出す前の待ち（§16.1。2 秒＝200 周期＋余り）を進める。
  // hold / jog は送り続け、本システムの ping も送る（待ちの間も途切れで止まるため）。
  void pass_preroll(int ticks = 210) {
    const UiMsg hold_jog = last_ui_;  // tick が last_ui_ を書き換える前に写しておく
    const bool resend =
        have_last_ui_ && (hold_jog.kind == UiKind::HOLD || hold_jog.kind == UiKind::JOG);
    for (int i = 0; i < ticks; ++i) {
      PcMsg pc;
      pc.kind = PcKind::PING;
      next_pc = pc;
      const UiMsg* u = nullptr;
      // hold / jog の周期と ping の周期は別なので、交互に送る（jog ばかりだと ping が途切れる）
      if (i % 2 == 0 && resend) {
        u = &hold_jog;
      }
      tick(last_adc_, last_stow_, last_deploy_, u);
    }
  }
};

void assert_state(ArmState expected, const ArmOutput& o) {
  TEST_ASSERT_EQUAL_INT(static_cast<int>(expected), static_cast<int>(o.state));
}
void assert_reason(FaultReason expected, const ArmOutput& o) {
  TEST_ASSERT_EQUAL_INT(static_cast<int>(expected), static_cast<int>(o.reason));
}
bool near(double a, double b, double tol = 0.02) { return std::fabs(a - b) <= tol; }

}  // namespace

// --- config.h と ArmConfig の既定が同じ値（片方だけ直すとずれる）---

void test_config_defaults_match_config_h() {
  ArmConfig cfg;
  TEST_ASSERT_TRUE(near(cfg.duty_max, ARM_DUTY_MAX, 0.001));
  TEST_ASSERT_TRUE(near(cfg.duty_min, ARM_DUTY_MIN, 0.001));
  TEST_ASSERT_TRUE(near(cfg.jog_duty_raise, ARM_JOG_DUTY_RAISE, 0.001));
  TEST_ASSERT_TRUE(near(cfg.jog_duty_lower, ARM_JOG_DUTY_LOWER, 0.001));
  TEST_ASSERT_TRUE(near(cfg.duty_max_raise, ARM_DUTY_MAX_RAISE, 0.001));
  TEST_ASSERT_TRUE(near(cfg.duty_max_lower, ARM_DUTY_MAX_LOWER, 0.001));
  TEST_ASSERT_TRUE(near(cfg.duty_min_lower, ARM_DUTY_MIN_LOWER, 0.001));
  TEST_ASSERT_TRUE(near(cfg.duty_ramp_per_s, ARM_DUTY_RAMP_PER_S, 0.001));
  TEST_ASSERT_TRUE(near(cfg.slow_zone_deg, ARM_SLOW_ZONE_DEG, 0.001));
  TEST_ASSERT_TRUE(near(cfg.slow_zone_lower_deg, ARM_SLOW_ZONE_LOWER_DEG, 0.001));
  TEST_ASSERT_TRUE(near(cfg.deadband_deg, ARM_DEADBAND_DEG, 0.001));
  TEST_ASSERT_TRUE(near(cfg.rehold_deg, ARM_REHOLD_DEG, 0.001));
  TEST_ASSERT_TRUE(near(cfg.stow_creep_deg, ARM_STOW_CREEP_DEG, 0.001));
  TEST_ASSERT_TRUE(near(cfg.sw_tol_deg, ARM_SW_TOL_DEG, 0.001));
  TEST_ASSERT_TRUE(near(cfg.angle_min_deg, ARM_ANGLE_MIN_DEG, 0.001));
  TEST_ASSERT_TRUE(near(cfg.angle_max_deg, ARM_ANGLE_MAX_DEG, 0.001));
  TEST_ASSERT_EQUAL_INT(ARM_ADC_RAIL_LO, cfg.adc_rail_lo);
  TEST_ASSERT_EQUAL_INT(ARM_ADC_RAIL_HI, cfg.adc_rail_hi);
  TEST_ASSERT_EQUAL_INT(ARM_CAL_MIN_SPAN, cfg.cal_min_span);
  TEST_ASSERT_TRUE(near(cfg.angle_ema, ARM_ANGLE_EMA, 0.001));
  TEST_ASSERT_EQUAL_UINT32(ARM_STALL_WINDOW_MS, cfg.stall_window_ms);
  TEST_ASSERT_TRUE(near(cfg.stall_min_deg, ARM_STALL_MIN_DEG, 0.001));
  TEST_ASSERT_EQUAL_UINT32(ARM_MOVE_TIMEOUT_MS, cfg.move_timeout_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_UI_HOLD_TIMEOUT_MS, cfg.ui_hold_timeout_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_UI_LINK_TIMEOUT_MS, cfg.ui_link_timeout_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_PRECHECK_TIMEOUT_MS, cfg.precheck_timeout_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_LIFT_STATE_TIMEOUT_MS, cfg.lift_state_timeout_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_ARM_PERIOD_MS, cfg.arm_period_ms);
  TEST_ASSERT_TRUE(near(cfg.over_raise_deg, ARM_OVER_RAISE_DEG, 0.001));
  TEST_ASSERT_EQUAL_UINT32(ARM_TIP_STEP_HZ, cfg.tip_step_hz);
  TEST_ASSERT_EQUAL_INT(ARM_TIP_DIR_DOWN, cfg.tip_dir_down);
  TEST_ASSERT_EQUAL_UINT32(ARM_TIP_RANGE_PERIOD_MS, cfg.tip_range_period_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_TIP_RANGE_TIMEOUT_MS, cfg.tip_range_timeout_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_PC_LINK_TIMEOUT_MS, cfg.pc_link_timeout_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_LIFT_CMD_PERIOD_MS, cfg.lift_cmd_period_ms);
  TEST_ASSERT_EQUAL_INT(ARM_MEAS_LOWER_SPEED, cfg.meas_lower_speed);
  TEST_ASSERT_EQUAL_INT(ARM_MEAS_RAISE_SPEED, cfg.meas_raise_speed);
  TEST_ASSERT_EQUAL_INT(ARM_MEAS_RANGE_TARGET_MIN, cfg.meas_range_target_min);
  TEST_ASSERT_EQUAL_INT(ARM_MEAS_RANGE_TARGET_MAX, cfg.meas_range_target_max);
  TEST_ASSERT_EQUAL_INT(ARM_MEAS_RANGE_CONFIRM, cfg.meas_range_confirm);
  TEST_ASSERT_EQUAL_INT(ARM_MEAS_LOWER_MAX_MM, cfg.meas_lower_max_mm);
  TEST_ASSERT_EQUAL_INT(ARM_MEAS_TIP_MAX_STEPS, cfg.meas_tip_max_steps);
  TEST_ASSERT_EQUAL_STRING("/ws/pc", ARM_WS_PC_PATH);
  TEST_ASSERT_EQUAL_STRING("fk-arm", ARM_MODULE_NAME);
  TEST_ASSERT_EQUAL_STRING("arm", ARM_MODULE_ROLE);
  TEST_ASSERT_EQUAL_INT(3232, ARM_OTA_PORT);
  TEST_ASSERT_EQUAL_UINT32(ARM_WARN_PREROLL_MS, cfg.warn_preroll_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_WARN_PERIOD_MS, cfg.warn_period_ms);
  TEST_ASSERT_EQUAL_UINT32(ARM_WARN_REPLY_TIMEOUT_MS, cfg.warn_reply_timeout_ms);
  TEST_ASSERT_EQUAL_INT(ARM_WARN_OFF_REPEAT, cfg.warn_off_repeat);
  TEST_ASSERT_EQUAL_STRING("192.168.5.1", ARM_WARN_HOST);
  TEST_ASSERT_EQUAL_INT(8767, ARM_WARN_PORT);
}

// --- drum_step（§3）---

void test_drum_deadband_is_zero() {
  ArmConfig cfg;
  DrumInput in;
  in.target_deg = 90.0;
  in.angle_deg = 89.5;  // 誤差 0.5 ≤ 1.0
  in.prev_duty = 0.4;
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.0, 0.001));
  in.angle_deg = 89.0;  // 誤差 1.0 = 境界
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.0, 0.001));
}

void test_drum_slows_near_target_and_caps_at_max() {
  ArmConfig cfg;
  DrumInput in;
  in.target_deg = 90.0;
  in.angle_deg = 82.5;  // 誤差 7.5 = slow_zone の半分
  in.prev_duty = 0.5;   // ramp の邪魔をしないため前回は大きく
  // 起こす向き: 最小 duty_min と上限 duty_max_raise の間で誤差 7.5（slow_zone 15 の半分）→ 中間値
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), cfg.duty_min + (cfg.duty_max_raise - cfg.duty_min) * 0.5, 0.001));
  in.angle_deg = 0.0;   // 誤差 90 → 起こす向きの上限 duty_max_raise（§8）
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), cfg.duty_max_raise, 0.001));
  in.angle_deg = 89.0 + 20.0 - 20.0;  // 誤差 1.0 ちょうどは 0（不感帯）
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.0, 0.001));
}

void test_drum_ramp_limits_rise_but_not_fall() {
  ArmConfig cfg;
  DrumInput in;
  in.target_deg = 90.0;
  in.angle_deg = 0.0;
  in.prev_duty = 0.0;
  in.dt_s = 0.01;  // 1.0/s × 0.01 = 0.01
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.01, 0.001));
  in.prev_duty = 0.5;  // 減らすのは即時（比例の値へ）
  in.angle_deg = 82.5;
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), cfg.duty_min + (cfg.duty_max_raise - cfg.duty_min) * 0.5, 0.001));
}

void test_drum_switch_ahead_is_zero_and_stow_creep() {
  ArmConfig cfg;
  DrumInput in;
  in.target_deg = 90.0;
  in.angle_deg = 50.0;
  in.prev_duty = 0.5;
  in.deploy_sw_pressed = true;
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.0, 0.001));
  // 格納の低速区間: stow=30、creep=5 → 34° では DUTY_MIN_LOWER（0.20 §8）
  DrumInput st;
  st.target_deg = 30.0;
  st.angle_deg = 34.0;
  st.prev_duty = -0.5;
  st.kind = MoveKind::STOW;
  st.stow_angle_deg = 30.0;
  TEST_ASSERT_TRUE(near(drum_step(cfg, st), -0.20, 0.001));
}

// --- 向きごとの上限・最小・減速（§3・§8。WP-ARM-08）---

void test_drum_direction_caps_raise_and_lower() {
  ArmConfig cfg;
  DrumInput raise;
  raise.target_deg = 90.0;
  raise.angle_deg = 0.0;  // 誤差 90 → 起こす向きの上限
  raise.prev_duty = 0.5;  // ramp の邪魔をしない
  TEST_ASSERT_TRUE(near(drum_step(cfg, raise), cfg.duty_max_raise, 0.001));
  DrumInput lower;
  lower.target_deg = 30.0;
  lower.angle_deg = 90.0;  // NORMAL で e<0 → 下ろす向きの上限
  lower.prev_duty = -0.5;
  TEST_ASSERT_TRUE(near(drum_step(cfg, lower), -cfg.duty_max_lower, 0.001));
  DrumInput stow = lower;
  stow.kind = MoveKind::STOW;
  stow.stow_angle_deg = 30.0;
  TEST_ASSERT_TRUE(near(drum_step(cfg, stow), -cfg.duty_max_lower, 0.001));
}

void test_drum_lower_slows_from_30_to_min_020() {
  ArmConfig cfg;
  DrumInput in;
  in.target_deg = 30.0;
  in.angle_deg = 45.0;  // 誤差 15 = slow_zone_lower 30 の半分
  in.prev_duty = -0.5;
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), -(cfg.duty_min_lower + (cfg.duty_max_lower - cfg.duty_min_lower) * 0.5), 0.001));
  in.angle_deg = 33.0;  // 誤差 3 → 0.1
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), -(cfg.duty_min_lower + (cfg.duty_max_lower - cfg.duty_min_lower) * 0.1), 0.001));
  in.angle_deg = 60.0;  // 誤差 30 → 下ろす向きの上限 duty_max_lower
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), -cfg.duty_max_lower, 0.001));
  // 格納の低速区間（stow 30 + creep 5 より下）も 0.20
  DrumInput st;
  st.kind = MoveKind::STOW;
  st.target_deg = 30.0;
  st.angle_deg = 34.0;
  st.prev_duty = -0.5;
  st.stow_angle_deg = 30.0;
  TEST_ASSERT_TRUE(near(drum_step(cfg, st), -0.20, 0.001));
}

void test_drum_direction_never_exceeds_duty_max() {
  ArmConfig cfg;
  cfg.duty_max_raise = 0.60;  // 向きごとの上限を絶対上限より大きくしても
  cfg.duty_max_lower = 0.60;
  DrumInput raise;
  raise.target_deg = 90.0;
  raise.angle_deg = 0.0;
  raise.prev_duty = 0.5;
  TEST_ASSERT_TRUE(near(drum_step(cfg, raise), 0.50, 0.001));  // duty_max で押しつける
  DrumInput lower;
  lower.target_deg = 30.0;
  lower.angle_deg = 90.0;
  lower.prev_duty = -0.5;
  TEST_ASSERT_TRUE(near(drum_step(cfg, lower), -0.50, 0.001));
}

void test_jog_both_directions_immediate_jog_duty() {
  // 寸動（下ろす向き）は待たずに最初の周期から -jog_duty_lower（§8・§16.1 WP-ARM-12）
  Rig rig;
  rig.settle(50.0);
  UiMsg jog_down = ui_msg(UiKind::JOG, false);  // 格納する向きの寸動
  rig.tick(adc_for_angle(50.0), false, false, &jog_down);
  assert_state(ArmState::MOVING, rig.out);
  TEST_ASSERT_TRUE(near(rig.out.duty, -rig.cfg.jog_duty_lower, 0.001));
  TEST_ASSERT_TRUE(near(rig.out.duty, -0.15, 0.001));
  TEST_ASSERT_TRUE(rig.out.warn_on);
  TEST_ASSERT_FALSE(rig.out.warn_preroll);
  UiMsg stop = ui_msg(UiKind::STOP);
  rig.tick(adc_for_angle(50.0), false, false, &stop);
  assert_state(ArmState::IDLE, rig.out);
  // 起こす向きの寸動は test_uncalibrated_goto_does_not_move_but_jog_does で +jog_duty_raise を確かめる
}

void test_jog_stall_both_directions() {
  // 寸動でも STALL が効く（§16.6 WP-ARM-12。寸動のデューティでも数える）
  for (int dir = 0; dir < 2; ++dir) {
    Rig rig;
    rig.settle(50.0);
    UiMsg jog = ui_msg(UiKind::JOG, dir == 0);  // dir 0: 起こす向き / dir 1: 下ろす向き
    rig.tick(adc_for_angle(50.0), false, false, &jog);  // 起こす向きは PRECHECK
    if (dir == 0) {
      assert_state(ArmState::PRECHECK, rig.out);
      TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
      rig.tick(adc_for_angle(50.0), false, false, &jog);  // PRECHECK を通って MOVING の最初の周期
      TEST_ASSERT_TRUE(near(rig.out.duty, rig.cfg.jog_duty_raise, 0.001));
    } else {
      TEST_ASSERT_TRUE(near(rig.out.duty, -rig.cfg.jog_duty_lower, 0.001));
    }
    assert_state(ArmState::MOVING, rig.out);
    TEST_ASSERT_TRUE(rig.out.warn_on);
    TEST_ASSERT_FALSE(rig.out.warn_preroll);
    const uint32_t duty_t = rig.t;
    ArmOutput o = rig.out;
    for (int i = 0; i < 400 && o.state != ArmState::FAULT; ++i) {
      o = rig.tick(adc_for_angle(50.0), false, false, (i % 2 == 0) ? &jog : nullptr);
    }
    assert_state(ArmState::FAULT, o);
    assert_reason(FaultReason::STALL, o);
    TEST_ASSERT_TRUE(rig.t - duty_t > rig.cfg.stall_window_ms);
  }
}

// --- goto 展開・格納（§5・§9）---

void test_goto_deploy_reaches_and_holds() {
  Rig rig;
  rig.settle(30.0, true);  // 格納位置
  assert_state(ArmState::IDLE, rig.out);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(30.0), true, false, &go);
  assert_state(ArmState::PRECHECK, rig.out);  // 格納位置から起こす前に §6 の確かめ
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::YES), static_cast<int>(rig.out.lift_out));
  // 次の周期で昇降部の確かめが通って MOVING
  double deg = 30.0;
  ArmOutput o;
  for (int i = 0; i < 400 && o.state != ArmState::HOLD; ++i) {
    deg = std::min(90.0, deg + 0.5);
    o = rig.tick(adc_for_angle(deg), false, false);
  }
  assert_state(ArmState::HOLD, o);
  TEST_ASSERT_TRUE(near(o.duty, 0.0, 0.001));
  TEST_ASSERT_TRUE(near(o.angle_deg, 90.0, 1.5));
  // 保持中にずれたら戻す
  o = rig.settle(85.0, false, false, 50);
  // settle の途中で HOLD → MOVING になって戻り始める
  TEST_ASSERT_TRUE(o.state == ArmState::MOVING || o.state == ArmState::HOLD);
}

void test_goto_stow_stops_at_stow_switch() {
  Rig rig;
  rig.settle(90.0);  // 展開済み
  UiMsg go = ui_msg(UiKind::GOTO, false);
  rig.tick(adc_for_angle(90.0), false, false, &go);
  // 格納する向きは §6 の確かめを通さない（PRECHECK なし）
  assert_state(ArmState::MOVING, rig.out);
  double deg = 90.0;
  ArmOutput o;
  for (int i = 0; i < 400; ++i) {
    deg = std::max(30.0, deg - 0.5);
    const bool sw = (deg <= 31.0);
    o = rig.tick(adc_for_angle(deg), sw, false);
    if (o.state == ArmState::IDLE) {
      break;
    }
  }
  assert_state(ArmState::IDLE, o);  // 格納位置のスイッチで到着（§4）
  TEST_ASSERT_TRUE(near(o.duty, 0.0, 0.001));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NO), static_cast<int>(o.lift_out));
}

// --- PRECHECK（§6・§9）---

void test_precheck_waits_for_lift_state() {
  Rig rig;
  rig.lift_ready = false;  // state が来ても out が true でない
  rig.have_lift = true;
  rig.lift_out = ArmTri::NO;
  rig.settle(30.0, true);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(30.0), true, false, &go);
  assert_state(ArmState::PRECHECK, rig.out);
  for (int i = 0; i < 20; ++i) {
    rig.tick(adc_for_angle(30.0), true, false);
  }
  assert_state(ArmState::PRECHECK, rig.out);
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  // 昇降部が腕を覚えたら動く
  rig.lift_ready = true;
  rig.lift_out = ArmTri::YES;
  rig.tick(adc_for_angle(30.0), true, false);
  assert_state(ArmState::MOVING, rig.out);
}

void test_precheck_no_state_does_not_move_and_times_out() {
  Rig rig;
  rig.have_lift = false;  // state が来ない
  rig.settle(30.0, true);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(30.0), true, false, &go);
  assert_state(ArmState::PRECHECK, rig.out);
  const uint32_t t0 = rig.t;
  ArmOutput o;
  for (int i = 0; i < 400; ++i) {
    o = rig.tick(adc_for_angle(30.0), true, false);
    if (o.state == ArmState::IDLE) {
      break;
    }
  }
  // 3000 ms の直前は PRECHECK、直後は IDLE（FAULT にはしない）
  TEST_ASSERT_TRUE(rig.t - t0 > 3000);
  assert_state(ArmState::IDLE, o);
  assert_reason(FaultReason::NONE, o);
  TEST_ASSERT_TRUE(o.precheck_failed);
}

void test_precheck_link_false_does_not_move() {
  Rig rig;
  rig.lift_link = ArmTri::NO;
  rig.settle(30.0, true);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(30.0), true, false, &go);
  for (int i = 0; i < 20; ++i) {
    rig.tick(adc_for_angle(30.0), true, false);
  }
  assert_state(ArmState::PRECHECK, rig.out);
}

void test_stow_direction_ignores_lift_link() {
  Rig rig;
  rig.lift_link = ArmTri::NO;
  rig.lift_ready = false;
  rig.settle(90.0);
  UiMsg go = ui_msg(UiKind::GOTO, false);
  rig.tick(adc_for_angle(90.0), false, false, &go);
  assert_state(ArmState::MOVING, rig.out);  // 格納は確かめを通さない
  rig.pass_preroll();  // 待ちを経てから動く
  TEST_ASSERT_TRUE(rig.out.duty < 0.0);
  for (int i = 0; i < 30; ++i) {
    rig.tick(adc_for_angle(80.0 - i * 0.5), false, false);
  }
  assert_state(ArmState::MOVING, rig.out);  // link が切れていても止まらない
}

// --- 止める条件 8 つの理由（§4・§9。起きる直前と起きた時点）---

void test_angle_range_on_raw_rail_boundary() {
  Rig rig;
  rig.machine.set_cal_points(CalPoints());  // 基準合わせ無し（角度の判定を切り離す）
  rig.tick(4055, false, false);             // レールの内側
  assert_state(ArmState::IDLE, rig.out);
  rig.tick(4056, false, false);             // レールの外側
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::ANGLE_RANGE, rig.out);
  Rig rig2;
  rig2.machine.set_cal_points(CalPoints());
  rig2.tick(40, false, false);
  assert_state(ArmState::IDLE, rig2.out);
  rig2.tick(39, false, false);
  assert_state(ArmState::FAULT, rig2.out);
  assert_reason(FaultReason::ANGLE_RANGE, rig2.out);
}

void test_angle_range_on_angle_outside() {
  Rig rig;
  rig.settle(50.0);
  // 角度 102°（範囲 0〜100 の外）に落着させると FAULT になる（EMA が収束してから効く）
  rig.settle(102.0);
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::ANGLE_RANGE, rig.out);
}

void test_limit_deploy_when_raising() {
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);
  for (int i = 0; i < 60; ++i) {
    rig.tick(adc_for_angle(50.0 + i * 0.3), false, false);
  }
  assert_state(ArmState::MOVING, rig.out);
  rig.pass_preroll();  // 待ちを経て起こし始める（角度は直前の68°近く）
  rig.tick(adc_for_angle(68.0), false, true);  // 展開位置のスイッチが押された
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::LIMIT_DEPLOY, rig.out);
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
}

void test_estop_latches_until_clear_with_seq() {
  Rig rig;
  rig.settle(50.0);
  UiMsg es = ui_msg(UiKind::ESTOP);
  rig.tick(adc_for_angle(50.0), false, false, &es);
  assert_state(ArmState::ESTOP, rig.out);
  assert_reason(FaultReason::ESTOP, rig.out);
  const int seq = rig.out.seq;
  TEST_ASSERT_TRUE(seq != 0);
  // 解除までどの入力でもデューティ 0
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);
  assert_state(ArmState::ESTOP, rig.out);
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  // 古い seq では解かない
  UiMsg clear_old;
  clear_old.kind = UiKind::CLEAR;
  clear_old.clear_seq = seq - 1;
  rig.tick(adc_for_angle(50.0), false, false, &clear_old);
  assert_state(ArmState::ESTOP, rig.out);
  // 正しい seq で解く
  UiMsg clear;
  clear.kind = UiKind::CLEAR;
  clear.clear_seq = seq;
  rig.tick(adc_for_angle(50.0), false, false, &clear);
  assert_state(ArmState::IDLE, rig.out);
  assert_reason(FaultReason::NONE, rig.out);
}

void test_stall_boundary() {
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);  // t = 開始
  const uint32_t move_t = rig.t;
  (void)move_t;
  // 角度を変えずに回し続ける。デューティが最小に達してから窓が始まる
  uint32_t duty_min_t = 0;
  ArmOutput o;
  for (int i = 0; i < 400; ++i) {
    o = rig.tick(adc_for_angle(50.0), false, false);
    if (duty_min_t == 0 && o.duty >= rig.cfg.duty_min) {
      duty_min_t = rig.t;
    }
    if (o.state == ArmState::FAULT) {
      break;
    }
  }
  assert_state(ArmState::FAULT, o);
  assert_reason(FaultReason::STALL, o);
  // 窓の始点はデューティ最小の次の周期。故障はその 1500 ms の直後
  TEST_ASSERT_TRUE(rig.t - duty_min_t > 1500);
  TEST_ASSERT_TRUE(rig.t - duty_min_t < 1560);
}

void test_timeout_boundary() {
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);
  rig.pass_preroll(201);  // 待ちが明ける周期まで進める（TIMEOUT はそこから数える §16.1）
  const uint32_t move_t = rig.t;
  ArmOutput o;
  // 角度は少しずつ上げる（STALL は起こさない）けれど目標には届かない
  for (int i = 0; i < 2200; ++i) {
    const double deg = 50.0 + i * 0.01;  // 窓（150 周期）ごとに 1.5° 上がる。2200 周期でも 72° で目標に届かない
    o = rig.tick(adc_for_angle(deg), false, false);
    if (o.state == ArmState::FAULT) {
      break;
    }
  }
  assert_state(ArmState::FAULT, o);
  assert_reason(FaultReason::TIMEOUT, o);
  TEST_ASSERT_TRUE(rig.t - move_t > 20000);
  TEST_ASSERT_TRUE(rig.t - move_t < 20060);
}

void test_sw_mismatch_boundary() {
  Rig rig;
  // 格納位置のスイッチが押されているのに角度が stow+tol（38°）より上
  rig.settle(38.0, true);
  assert_state(ArmState::IDLE, rig.out);  // 38.0 は許しの内
  rig.settle(38.5, true);
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::SW_MISMATCH, rig.out);
  // スイッチが離れているのに角度が stow-tol（22°）より下
  Rig rig2;
  rig2.settle(22.5, false);
  assert_state(ArmState::IDLE, rig2.out);
  rig2.settle(21.5, false);
  assert_state(ArmState::FAULT, rig2.out);
  assert_reason(FaultReason::SW_MISMATCH, rig2.out);
}

void test_lift_link_when_raising_boundary() {
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);
  for (int i = 0; i < 60; ++i) {
    rig.tick(adc_for_angle(50.0 + i * 0.3), false, false);
  }
  assert_state(ArmState::MOVING, rig.out);
  rig.lift_link = ArmTri::NO;
  rig.tick(adc_for_angle(68.0), false, false);
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::LIFT_LINK, rig.out);
}

void test_lift_link_on_stale_state_boundary() {
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);
  for (int i = 0; i < 60; ++i) {
    rig.tick(adc_for_angle(50.0 + i * 0.3), false, false);
  }
  assert_state(ArmState::MOVING, rig.out);
  rig.lift_ready = false;  // state の時刻は進めない（lift_state_timeout_ms で古くなる）
  const uint32_t last_state_t = rig.lift_at;
  const uint32_t timeout_ms = rig.cfg.lift_state_timeout_ms;
  ArmOutput o;
  // 途切れの境界の直前（差が timeout ちょうど）はまだ止まらない（elapsed は > で判定）
  while (rig.t - last_state_t < timeout_ms) {
    o = rig.tick(adc_for_angle(68.0), false, false);
  }
  TEST_ASSERT_EQUAL_UINT32(timeout_ms, rig.t - last_state_t);
  assert_state(ArmState::MOVING, o);
  // 境界を越えたら止まる
  o = rig.tick(adc_for_angle(68.0), false, false);
  assert_state(ArmState::FAULT, o);
  assert_reason(FaultReason::LIFT_LINK, o);
  TEST_ASSERT_TRUE(rig.t - last_state_t > timeout_ms);
  TEST_ASSERT_TRUE(rig.t - last_state_t < timeout_ms + 60);
}

void test_fault_latches_duty_zero_until_clear() {
  Rig rig;
  rig.settle(50.0);
  rig.tick(4056, false, false);  // ANGLE_RANGE
  assert_state(ArmState::FAULT, rig.out);
  const int seq = rig.out.seq;
  for (int i = 0; i < 20; ++i) {
    UiMsg go = ui_msg(UiKind::GOTO, true);
    rig.tick(adc_for_angle(50.0), false, false, &go);
    TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
    assert_state(ArmState::FAULT, rig.out);
  }
  UiMsg clear;
  clear.kind = UiKind::CLEAR;
  clear.clear_seq = seq;
  rig.tick(adc_for_angle(50.0), false, false, &clear);
  assert_state(ArmState::IDLE, rig.out);
}

// --- UI_LINK（§4・§9。FAULT にはしない）---

void test_ping_loss_stops_goto_to_idle() {
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);
  for (int i = 0; i < 60; ++i) {
    rig.tick(adc_for_angle(50.0 + i * 0.3), false, false);
  }
  assert_state(ArmState::MOVING, rig.out);
  rig.ping = false;  // ping が途切れる
  const uint32_t last_ping_t = rig.t;
  ArmOutput o;
  for (int i = 0; i < 200; ++i) {
    o = rig.tick(adc_for_angle(68.0), false, false);
    if (o.state == ArmState::IDLE) {
      break;
    }
  }
  assert_state(ArmState::IDLE, o);
  assert_reason(FaultReason::NONE, o);  // UI_LINK は FAULT にしない
  TEST_ASSERT_TRUE(near(o.duty, 0.0, 0.001));
  TEST_ASSERT_TRUE(rig.t - last_ping_t > 1000);
  TEST_ASSERT_TRUE(rig.t - last_ping_t < 1060);
}

void test_hold_loss_stops_to_idle() {
  Rig rig;
  rig.settle(50.0);
  UiMsg hold = ui_msg(UiKind::HOLD, true);
  rig.tick(adc_for_angle(50.0), false, false, &hold);
  rig.tick(adc_for_angle(50.0), false, false, &hold);  // PRECHECK を通って MOVING
  assert_state(ArmState::MOVING, rig.out);
  // hold を 100 ms ごとに送り続け、角度を少しずつ変える
  uint32_t last_hold_t = rig.t;
  for (int i = 0; i < 50; ++i) {
    if (i % 10 == 0) {
      rig.tick(adc_for_angle(50.0 + i * 0.1), false, false, &hold);
      last_hold_t = rig.t;
    } else {
      rig.tick(adc_for_angle(50.0 + i * 0.1), false, false);
    }
  }
  assert_state(ArmState::MOVING, rig.out);
  ArmOutput o;
  for (int i = 0; i < 100; ++i) {
    o = rig.tick(adc_for_angle(55.0), false, false);  // hold を送らない
    if (o.state == ArmState::IDLE) {
      break;
    }
  }
  assert_state(ArmState::IDLE, o);
  assert_reason(FaultReason::NONE, o);
  TEST_ASSERT_TRUE(rig.t - last_hold_t > 300);
  TEST_ASSERT_TRUE(rig.t - last_hold_t < 360);
}

void test_ping_loss_stops_hold_too() {
  Rig rig;
  rig.settle(50.0);
  UiMsg hold = ui_msg(UiKind::HOLD, true);
  const uint32_t last_ping_t = rig.t;  // settle の最後の ping の時刻
  rig.tick(adc_for_angle(50.0), false, false, &hold);
  rig.ping = false;
  ArmOutput o;
  for (int i = 0; i < 200; ++i) {
    // hold は送り続けるが ping は来ない
    o = rig.tick(adc_for_angle(50.0), false, false, &hold);
    if (o.state == ArmState::IDLE) {
      break;
    }
  }
  assert_state(ArmState::IDLE, o);
  TEST_ASSERT_TRUE(rig.t - last_ping_t > 1000);
}

// --- 基準合わせが無い間（§2・§9）---

void test_uncalibrated_goto_does_not_move_but_jog_does() {
  Rig rig;
  rig.machine.set_cal_points(CalPoints());
  rig.tick(1500, false, false);
  assert_state(ArmState::IDLE, rig.out);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(1500, false, false, &go);
  assert_state(ArmState::IDLE, rig.out);  // 角度で動かない
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  // 寸動だけは最小のデューティで受ける
  UiMsg jog = ui_msg(UiKind::JOG, true);
  rig.tick(1500, false, false, &jog);
  assert_state(ArmState::PRECHECK, rig.out);  // 起こす向きは PRECHECK を通す（§6）
  rig.tick(1500, false, false, &jog);
  assert_state(ArmState::MOVING, rig.out);  // PRECHECK を通った最初の MOVING の周期
  TEST_ASSERT_TRUE(near(rig.out.duty, rig.cfg.jog_duty_raise, 0.001));
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.25, 0.001));
  TEST_ASSERT_TRUE(rig.out.warn_on);
  TEST_ASSERT_FALSE(rig.out.warn_preroll);  // 寸動は待たない（§16.1 WP-ARM-12）
  UiMsg stop = ui_msg(UiKind::STOP);
  rig.tick(1500, false, false, &stop);  // 止めるは FAULT にしない
  assert_state(ArmState::IDLE, rig.out);
  assert_reason(FaultReason::NONE, rig.out);
}

void test_cal_requires_stow_switch_for_stow_point() {
  Rig rig;
  rig.machine.set_cal_points(CalPoints());
  rig.tick(1000, false, false);  // 格納位置のスイッチが押されていない
  UiMsg cal;
  cal.kind = UiKind::CAL;
  cal.cal_stow_point = true;
  cal.has_stow_angle = true;
  cal.stow_angle_deg = 30.0;
  rig.tick(1000, false, false, &cal);
  TEST_ASSERT_FALSE(rig.machine.cal_points().has_stow);
  rig.tick(1000, true, false, &cal);  // 押されているときだけ受ける
  TEST_ASSERT_TRUE(rig.machine.cal_points().has_stow);
  TEST_ASSERT_EQUAL_INT(1000, rig.machine.cal_points().stow_adc);
}

void test_cal_stow_point_without_switch_when_stow_sw_off() {
  // §11.3: 格納位置のスイッチがオフ（付いていない）なら、押されていなくても受ける
  Rig rig;
  rig.machine.set_cal_points(CalPoints());
  ArmEquip e;
  e.stow_sw = false;
  rig.machine.set_equip(e);
  rig.tick(1200, false, false);
  UiMsg cal;
  cal.kind = UiKind::CAL;
  cal.cal_stow_point = true;
  cal.has_stow_angle = true;
  cal.stow_angle_deg = 30.0;
  rig.tick(1200, false, false, &cal);
  TEST_ASSERT_TRUE(rig.machine.cal_points().has_stow);
  TEST_ASSERT_EQUAL_INT(1200, rig.machine.cal_points().stow_adc);
}

// --- arm の out（§6・§9）---

void test_lift_out_three_values() {
  Rig rig;
  rig.tick(adc_for_angle(30.0), true, false);  // 起動直後（BOOT の step）
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(rig.out.lift_out));
  rig.tick(adc_for_angle(30.0), true, false);  // IDLE で格納位置
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NO), static_cast<int>(rig.out.lift_out));
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(30.0), true, false, &go);  // PRECHECK 以降
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::YES), static_cast<int>(rig.out.lift_out));
  // 食い違いは null
  Rig rig2;
  rig2.settle(50.0, true);  // スイッチ押下のまま角度が上（食い違い → FAULT だが out は null）
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(rig2.out.lift_out));
}

// --- JSON の読み書き（arm_codec）---

void test_decode_ui_kinds() {
  UiMsg m;
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"goto\",\"pos\":\"deploy\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(UiKind::GOTO), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(m.to_deploy);
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"goto\",\"pos\":\"stow\"}", &m));
  TEST_ASSERT_FALSE(m.to_deploy);
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"hold\",\"dir\":\"raise\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(UiKind::HOLD), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(m.to_deploy);
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"jog\",\"dir\":\"stow\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(UiKind::JOG), static_cast<int>(m.kind));
  TEST_ASSERT_FALSE(m.to_deploy);
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"stop\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(UiKind::STOP), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"estop\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(UiKind::ESTOP), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"clear\",\"seq\":7}", &m));
  TEST_ASSERT_EQUAL_INT(7, m.clear_seq);
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"ping\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(UiKind::PING), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"cal\",\"point\":\"stow\",\"stow_angle_deg\":30}", &m));
  TEST_ASSERT_TRUE(m.cal_stow_point);
  TEST_ASSERT_TRUE(m.has_stow_angle);
  TEST_ASSERT_FALSE(decode_ui("{\"t\":\"goto\",\"pos\":\"up\"}", &m));
  TEST_ASSERT_FALSE(decode_ui("{\"t\":\"unknown\"}", &m));
  TEST_ASSERT_FALSE(decode_ui("not json", &m));
}

void test_decode_lift_state_arm() {
  LiftArmState s;
  TEST_ASSERT_TRUE(decode_lift_state_arm(
      "{\"t\":\"state\",\"arm\":{\"attached\":true,\"link\":true,\"confirm\":null,\"out\":true}}", &s));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::YES), static_cast<int>(s.link));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::YES), static_cast<int>(s.out));
  TEST_ASSERT_TRUE(decode_lift_state_arm(
      "{\"t\":\"state\",\"arm\":{\"attached\":null,\"link\":null,\"confirm\":null,\"out\":null}}", &s));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(s.link));
  TEST_ASSERT_TRUE(decode_lift_state_arm("{\"t\":\"state\"}", &s));  // arm 無しは分からない
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(s.out));
  TEST_ASSERT_FALSE(decode_lift_state_arm("{\"t\":\"hold\"}", &s));
}

void test_decode_pc_kinds_and_measure_range() {
  PcMsg m;
  TEST_ASSERT_TRUE(decode_pc("{\"t\":\"hello\",\"name\":\"fk\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PcKind::HELLO), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(decode_pc("{\"t\":\"ping\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PcKind::PING), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(decode_pc("{\"t\":\"goto\",\"pos\":\"deploy\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PcKind::GOTO), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(m.to_deploy);
  TEST_ASSERT_TRUE(decode_pc("{\"t\":\"goto\",\"pos\":\"stow\"}", &m));
  TEST_ASSERT_FALSE(m.to_deploy);
  TEST_ASSERT_TRUE(decode_pc(
      "{\"t\":\"measure\",\"id\":7,\"range_target_mm\":180,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PcKind::MEASURE), static_cast<int>(m.kind));
  TEST_ASSERT_EQUAL_INT(7, m.id);
  TEST_ASSERT_EQUAL_INT(180, m.range_target_mm);
  TEST_ASSERT_EQUAL_INT(400, m.lower_max_mm);
  // 数の範囲の境界（§13.4。手で書いた期待値）
  TEST_ASSERT_TRUE(decode_pc(
      "{\"t\":\"measure\",\"id\":7,\"range_target_mm\":60,\"lower_max_mm\":1}", &m));
  TEST_ASSERT_TRUE(decode_pc(
      "{\"t\":\"measure\",\"id\":7,\"range_target_mm\":400,\"lower_max_mm\":600}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"id\":7,\"range_target_mm\":59,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"id\":7,\"range_target_mm\":401,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"id\":7,\"range_target_mm\":180,\"lower_max_mm\":0}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"id\":7,\"range_target_mm\":180,\"lower_max_mm\":601}", &m));
  TEST_ASSERT_FALSE(decode_pc("{\"t\":\"measure\",\"id\":7,\"range_target_mm\":180}", &m));
  // id が無い・正の整数でない measure は読まない（§13.1）
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"range_target_mm\":180,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"id\":0,\"range_target_mm\":180,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"id\":-3,\"range_target_mm\":180,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"id\":\"7\",\"range_target_mm\":180,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_TRUE(decode_pc("{\"t\":\"stop\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PcKind::STOP), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(decode_pc("{\"t\":\"estop\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PcKind::ESTOP), static_cast<int>(m.kind));
  TEST_ASSERT_FALSE(decode_pc("{\"t\":\"tip\",\"dir\":\"down\"}", &m));
  TEST_ASSERT_FALSE(decode_pc("not json", &m));
}

void test_decode_lift_state_full() {
  LiftFullState s;
  TEST_ASSERT_TRUE(decode_lift_state_full(
      "{\"t\":\"state\",\"height_mm\":812,\"height_ok\":true,\"owner\":\"arm\","
      "\"owner_name\":\"fk-arm\",\"goto\":{\"by\":\"fk-arm\",\"press\":2,\"target_mm\":1000,"
      "\"status\":\"MOVING\",\"reason\":\"NONE\"}}",
      &s));
  TEST_ASSERT_TRUE(s.has_height);
  TEST_ASSERT_EQUAL_INT(812, s.height_mm);
  TEST_ASSERT_TRUE(s.height_ok);
  TEST_ASSERT_EQUAL_STRING("arm", s.owner.c_str());
  TEST_ASSERT_EQUAL_STRING("fk-arm", s.owner_name.c_str());
  TEST_ASSERT_EQUAL_STRING("MOVING", s.goto_status.c_str());
  TEST_ASSERT_EQUAL_STRING("NONE", s.goto_reason.c_str());
  TEST_ASSERT_EQUAL_STRING("fk-arm", s.goto_by.c_str());  // 自分の goto かを見分ける（§13.2）
  TEST_ASSERT_EQUAL_INT(2, s.goto_press);
  // 高さが読めない・owner が null のときは無し（""）
  TEST_ASSERT_TRUE(decode_lift_state_full(
      "{\"t\":\"state\",\"height_mm\":0,\"height_ok\":false,\"owner\":null,\"goto\":null}",
      &s));
  TEST_ASSERT_TRUE(s.has_height);
  TEST_ASSERT_FALSE(s.height_ok);
  TEST_ASSERT_TRUE(s.owner.empty());
  TEST_ASSERT_TRUE(s.goto_status.empty());
  TEST_ASSERT_FALSE(decode_lift_state_full("{\"t\":\"hold\"}", &s));
}

// 6 本の modules を並べた昇降部の state（hve の最悪 1787 B 相当以上）。pad_to が 0 でなければ
// 最後の } の前に空白を足してその長さにする。
static std::string big_lift_state(size_t pad_to) {
  std::string t =
      "{\"t\":\"state\",\"height_mm\":812,\"height_ok\":true,\"state\":\"MOVING\","
      "\"ceiling\":{\"standalone\":\"camera\"},\"owner\":\"arm\",\"owner_name\":\"fk-arm\","
      "\"owner_operator\":\"auto\",\"homed\":true,\"ui_clients\":3,\"modules\":[";
  const char* names[] = {"fk-arm", "dg-observe-0001", "fk-system-00001", "hve-cam-0000001",
                         "diag-0000000001", "spare-000000001"};
  for (int i = 0; i < 6; ++i) {
    if (i) t += ",";
    t += "{\"name\":\"";
    t += names[i];
    t += "\",\"role\":\"observe\",\"operator\":\"auto\",\"ceiling_sensor\":false,"
         "\"busy_label\":\"\xe6\xb8\xac\xe5\xae\x9a\xe4\xb8\xad\xe3\x81\xa7\xe3\x81\x99\xe3\x80\x82"
         "\xe6\x98\x87\xe9\x99\x8d\xe6\xa9\x9f\xe3\x82\x92\xe5\x8b\x95\xe3\x81\x8b\xe3\x81\x97"
         "\xe3\x81\xa6\xe3\x81\x84\xe3\x81\xbe\xe3\x81\x99"
         "\xef\xbc\x88\xe3\x81\x97\xe3\x81\xb0\xe3\x82\x89\xe3\x81\x8f\xe3\x81\x8a\xe5\xbe\x85"
         "\xe3\x81\xa1\xe3\x81\x8f\xe3\x81\xa0\xe3\x81\x95\xe3\x81\x84\xef\xbc\x89\","
         "\"ip\":\"192.168.255.255\",\"fw\":\"0.1.0-dev+abcdef01\"}";
  }
  t += "],\"goto\":{\"by\":\"fk-arm\",\"press\":2,\"target_mm\":1000,\"status\":\"MOVING\","
       "\"reason\":\"NONE\"},\"arm\":{\"attached\":true,\"link\":true,\"confirm\":null,"
       "\"out\":true},\"warn\":{\"on\":true,\"audible\":\"yes\",\"reason\":\"\"},"
       "\"provisional\":[\"lift_speed\",\"ceiling_margin\",\"warn_lead\"]";
  if (pad_to > t.size() + 1) t += std::string(pad_to - t.size() - 1, ' ');
  t += "}";
  return t;
}

void test_decode_lift_frame_accepts_long_state() {
  // 2026-12-11: 1024 B で切っていて、dg が繋ぐと state を受けられず展開が断られた
  const std::string worst = big_lift_state(0);
  TEST_ASSERT_TRUE(worst.size() >= 1787);
  TEST_ASSERT_TRUE(worst.size() <= kLiftStateTextMax);
  LiftArmState a;
  LiftFullState f;
  TEST_ASSERT_TRUE(decode_lift_frame(worst.data(), worst.size(), &a, &f));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::YES), static_cast<int>(a.link));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::YES), static_cast<int>(a.out));
  TEST_ASSERT_EQUAL_INT(812, f.height_mm);
  TEST_ASSERT_EQUAL_STRING("fk-arm", f.goto_by.c_str());
  // 上限ちょうどは読む・1 バイト超えは読まない（書かない）
  const std::string at_max = big_lift_state(kLiftStateTextMax);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(kLiftStateTextMax), static_cast<int>(at_max.size()));
  LiftArmState a2;
  LiftFullState f2;
  TEST_ASSERT_TRUE(decode_lift_frame(at_max.data(), at_max.size(), &a2, &f2));
  TEST_ASSERT_EQUAL_INT(812, f2.height_mm);
  const std::string over = big_lift_state(kLiftStateTextMax + 1);
  LiftArmState a3;
  LiftFullState f3;
  TEST_ASSERT_FALSE(decode_lift_frame(over.data(), over.size(), &a3, &f3));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(a3.link));
  // NUL 終端の無いフレームの後ろを読まない（len までで切る）
  std::string tail = worst + "garbage";
  TEST_ASSERT_TRUE(decode_lift_frame(tail.data(), worst.size(), &a, &f));
  TEST_ASSERT_FALSE(decode_lift_frame("{\"t\":\"hold\"}", 12, &a, &f));
}

void test_encode_lift_commands() {
  char buf[256];
  size_t n = encode_lift_hold(7, "down", 30, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"t\":\"hold\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"press\":7"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"dir\":\"down\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"speed\":30"));
  n = encode_lift_hold(7, "stop", 0, buf, sizeof(buf));
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"dir\":\"stop\""));
  n = encode_lift_goto(8, 1200, 50, buf, sizeof(buf));
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"t\":\"goto\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"press\":8"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"target_mm\":1200"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"speed\":50"));
  n = encode_lift_release(8, buf, sizeof(buf));
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"t\":\"release\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"press\":8"));
}

void test_encode_ui_state_includes_pc_and_meas() {
  UiState st;
  st.state = "HOLD";
  st.stowed = false;
  st.deployed = true;
  st.pc_link = true;
  st.meas_ready = true;
  st.meas_phase = "lower";
  st.meas_result = nullptr;
  st.meas_reason = nullptr;
  st.meas_start_height_mm = 1500;
  st.meas_lowered_mm = 120;
  st.meas_tip_steps = 0;
  char buf[1024];
  size_t n = encode_ui_state(st, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"stowed\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"deployed\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"pc_link\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"meas_ready\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"phase\":\"lower\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"result\":null"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"reason\":null"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"start_height_mm\":1500"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"lowered_mm\":120"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"tip_steps\":0"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"id\":null"));  // まだ measure が無い（§13.1）
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"tip_clear\":true"));
  st.meas_id = 7;
  st.meas_tip_clear = false;
  n = encode_ui_state(st, buf, sizeof(buf));
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"id\":7"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"tip_clear\":false"));
  st.meas_result = "done";
  st.meas_reason = "NONE";
  n = encode_ui_state(st, buf, sizeof(buf));
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"result\":\"done\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"reason\":\"NONE\""));
}

void test_encode_hello_and_arm() {
  char buf[256];
  const size_t n = encode_hello(buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"fk-arm\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"role\":\"arm\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"ceiling_sensor\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"busy_label\":\"測定操作中\""));
  const size_t a = encode_arm(ArmTri::YES, buf, sizeof(buf));
  buf[a] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"out\":true"));
  const size_t b = encode_arm(ArmTri::NUL, buf, sizeof(buf));
  buf[b] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"out\":null"));
  const size_t c = encode_arm(ArmTri::NO, buf, sizeof(buf));
  buf[c] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"out\":false"));
}

void test_encode_ui_state() {
  UiState st;
  st.state = "HOLD";
  st.angle_deg = 90.0;
  st.angle_valid = true;
  st.adc_raw = 2000;
  st.duty = 0.0;
  st.reason = "NONE";
  st.seq = 3;
  st.calibrated = true;
  st.lift_link = ArmTri::YES;
  st.lift_out = ArmTri::YES;
  char buf[1024];
  const size_t n = encode_ui_state(st, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"state\":\"HOLD\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"seq\":3"));
}

// 昇降機の高さ（画面の図に出すだけ §5.1）。読めなければ null で、0 と取り違えない
void test_encode_ui_state_lift_height() {
  UiState st;
  char buf[kUiStateTextMax];
  st.lift_height_mm = 320;
  size_t n = encode_ui_state(st, buf, sizeof(buf));
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"lift_height_mm\":null"));
  st.lift_height_valid = true;
  n = encode_ui_state(st, buf, sizeof(buf));
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"lift_height_mm\":320"));
}

// いちばん長い状態でも置き場に入る（あふれると encode が 0 を返し、状態が 1 通も出ない）
void test_encode_ui_state_longest_fits() {
  UiState st;
  st.state = "PRECHECK";
  st.angle_deg = -123.45678901234567;
  st.angle_valid = true;
  st.adc_raw = 4095;
  st.duty = -0.12345678901234567;
  st.reason = "LIMIT_DEPLOY";
  st.seq = -2147483647;
  st.lift_height_valid = true;
  st.lift_height_mm = -2147483647;
  st.equip = {false, false, false, false, false};
  st.equip_full = false;
  st.tip_dir = "down";
  st.tip_steps = -2147483647;
  st.tip_contact_valid = true;
  st.tip_range_valid = true;
  st.tip_range_mm = -2147483647;
  st.meas_phase = "raise_back";
  st.meas_result = "not_reached";
  st.meas_reason = "a_reason_text_of_forty_characters_length";
  st.meas_start_height_mm = -2147483647;
  st.meas_lowered_mm = -2147483647;
  st.meas_tip_steps = -2147483647;
  st.meas_id = 2147483647;
  st.meas_tip_clear = false;
  st.meas_touched_valid = true;
  st.warn_reason = "a_reason_text_of_forty_characters_length";
  char buf[kUiStateTextMax];
  const size_t n = encode_ui_state(st, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  TEST_ASSERT_TRUE(n < sizeof(buf));
}

// --- 角度の読み（§2 の中央値＋EMA と 2 点の直線）---

void test_angle_median_rejects_spike() {
  ArmConfig cfg;
  AngleReader r(cfg);
  for (int i = 0; i < 5; ++i) {
    r.push(1000);
  }
  r.push(4000);  // 1 回だけの spike
  TEST_ASSERT_TRUE(near(r.filtered_raw(), 1000.0, 1.0));
}

void test_cal_two_points_line() {
  ArmConfig cfg;
  CalPoints cal = cal_points();
  TEST_ASSERT_TRUE(cal_done(cal, cfg));
  double deg = 0.0;
  TEST_ASSERT_TRUE(cal_angle(cal, cfg, 1000, &deg));
  TEST_ASSERT_TRUE(near(deg, 30.0, 0.001));
  TEST_ASSERT_TRUE(cal_angle(cal, cfg, 2000, &deg));
  TEST_ASSERT_TRUE(near(deg, 90.0, 0.001));
  TEST_ASSERT_TRUE(cal_angle(cal, cfg, 1500, &deg));
  TEST_ASSERT_TRUE(near(deg, 60.0, 0.001));
  CalPoints short_span = cal;
  short_span.level_adc = 1100;  // 差 100 < 300
  TEST_ASSERT_FALSE(cal_done(short_span, cfg));
}

void test_check_faults_priority_order() {
  ArmConfig cfg;
  FaultInput in;
  in.adc_raw = 1000;
  in.angle_valid = true;
  in.angle_deg = 50.0;
  in.calibrated = true;
  in.stow_angle_deg = 30.0;
  in.raising = true;
  in.deploy_sw_pressed = true;  // LIMIT_DEPLOY が最優先
  TEST_ASSERT_EQUAL_INT(static_cast<int>(FaultReason::LIMIT_DEPLOY),
                        static_cast<int>(check_faults(cfg, in)));
  TEST_ASSERT_EQUAL_STRING("SW_MISMATCH", fault_reason_name(FaultReason::SW_MISMATCH));
}

// --- 差し戻し（2）格納は不感帯で止めない、（3）加速の上限は両向き ---（step() 経由）

void test_stow_arrives_when_switch_presses_below_stow_angle() {
  Rig rig;
  rig.settle(90.0);
  UiMsg go = ui_msg(UiKind::GOTO, false);
  rig.tick(adc_for_angle(90.0), false, false, &go);
  assert_state(ArmState::MOVING, rig.out);
  rig.pass_preroll();  // 待ちを経てから下ろし始める
  // スイッチが stow（30°）より 3° 下の 27° で押される設定。29° を過ぎても止めず、
  // 上へも戻さない（下向きのまま）。27° でスイッチが押されたら IDLE に着く
  double deg = 90.0;
  ArmOutput o;
  for (int i = 0; i < 400; ++i) {
    deg = std::max(26.0, deg - 0.5);
    const bool sw = (deg <= 27.5);
    o = rig.tick(adc_for_angle(deg), sw, false);
    if (deg < 35.0 && !sw) {
      TEST_ASSERT_TRUE(o.duty < 0.0);  // 不感帯で止めず、行き過ぎても上へ回さない
    }
    if (o.state == ArmState::IDLE) {
      break;
    }
  }
  assert_state(ArmState::IDLE, o);  // スイッチで到着（TIMEOUT にならない）
  TEST_ASSERT_TRUE(near(o.duty, 0.0, 0.001));
}

void test_stow_first_cycle_duty_within_ramp() {
  Rig rig;
  rig.settle(90.0);
  UiMsg go = ui_msg(UiKind::GOTO, false);
  rig.tick(adc_for_angle(90.0), false, false, &go);  // IDLE から格納を始めた周期（待ちの段）
  assert_state(ArmState::MOVING, rig.out);
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));  // 待ちの間はデューティ 0（§16.1）
  rig.pass_preroll(200);  // 待ちが明けて動き出す最初の周期まで進める
  // 前回 0 → 負への下ろし始め。|duty| は RAMP·dt = 1.0 × 0.01 を越えない
  TEST_ASSERT_TRUE(std::fabs(rig.out.duty) <= 0.01 + 0.001);
  TEST_ASSERT_TRUE(rig.out.duty < 0.0);
}

void test_raise_first_cycle_duty_within_ramp_from_hold() {
  Rig rig;
  rig.settle(30.0, true);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(30.0), true, false, &go);
  double deg = 30.0;
  ArmOutput o;
  for (int i = 0; i < 400 && o.state != ArmState::HOLD; ++i) {
    deg = std::min(90.0, deg + 0.5);
    o = rig.tick(adc_for_angle(deg), false, false);
  }
  assert_state(ArmState::HOLD, o);
  // HOLD で格納を始めた最初の周期も ramp の内
  UiMsg stow = ui_msg(UiKind::GOTO, false);
  rig.tick(adc_for_angle(90.0), false, false, &stow);
  assert_state(ArmState::MOVING, rig.out);
  TEST_ASSERT_TRUE(std::fabs(rig.out.duty) <= 0.01 + 0.001);
}

void test_drum_ramp_both_directions_and_zero_crossing() {
  ArmConfig cfg;
  DrumInput in;
  in.target_deg = 30.0;
  in.angle_deg = 90.0;  // 下ろす（負）
  in.prev_duty = 0.0;
  in.dt_s = 0.01;
  in.kind = MoveKind::STOW;
  in.stow_angle_deg = 30.0;
  // 前回 0 から下ろし始めは -RAMP·dt
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), -0.01, 0.001));
  in.prev_duty = 0.3;  // 向きが変わるときは一度 0 を通す
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.0, 0.001));
  in.prev_duty = -0.3;  // 向きが変わるときは一度 0 を通す
  in.target_deg = 90.0;
  in.angle_deg = 30.0;
  in.kind = MoveKind::NORMAL;
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.0, 0.001));
  // 格納は不感帯（±1°）で止めない: 目標 30°・角度 29.5° でも下向き
  in.target_deg = 30.0;
  in.angle_deg = 29.5;
  in.kind = MoveKind::STOW;
  in.prev_duty = -0.30;
  // 格納の低速区間は下ろす向きの最小 0.20（§8）
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), -0.20, 0.001));
  in.angle_deg = 25.0;  // 行き過ぎても下向きのまま（上へ戻さない）
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), -0.20, 0.001));
}

// --- 差し戻し（4）起こす前はどこからでも lift.out == YES を PRECHECK で確かめる ---

void test_raise_from_mid_position_needs_lift_out_yes() {
  Rig rig;
  rig.lift_out = ArmTri::NO;  // 昇降部が腕を覚えていない
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);
  assert_state(ArmState::PRECHECK, rig.out);
  for (int i = 0; i < 20; ++i) {
    rig.tick(adc_for_angle(50.0), false, false);
    TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));  // duty>0 にならない
  }
  assert_state(ArmState::PRECHECK, rig.out);
  rig.lift_out = ArmTri::NUL;  // null でも動かない
  rig.tick(adc_for_angle(50.0), false, false);
  assert_state(ArmState::PRECHECK, rig.out);
  rig.lift_out = ArmTri::YES;
  rig.tick(adc_for_angle(50.0), false, false);
  assert_state(ArmState::MOVING, rig.out);
  rig.pass_preroll();  // 待ちを経てから duty が出る
  TEST_ASSERT_TRUE(rig.out.duty > 0.0);
}

void test_jog_raise_from_mid_position_needs_precheck() {
  Rig rig;
  rig.lift_out = ArmTri::NO;
  rig.settle(50.0);
  UiMsg jog = ui_msg(UiKind::JOG, true);
  rig.tick(adc_for_angle(50.0), false, false, &jog);
  assert_state(ArmState::PRECHECK, rig.out);
  for (int i = 0; i < 10; ++i) {
    rig.tick(adc_for_angle(50.0), false, false, &jog);
    TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  }
  rig.lift_out = ArmTri::YES;
  rig.tick(adc_for_angle(50.0), false, false, &jog);
  assert_state(ArmState::MOVING, rig.out);
}

void test_lift_out_nul_while_raising_is_lift_link() {
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);
  for (int i = 0; i < 60; ++i) {
    rig.tick(adc_for_angle(50.0 + i * 0.3), false, false);
  }
  assert_state(ArmState::MOVING, rig.out);
  rig.lift_out = ArmTri::NUL;  // 起こしている途中で out が分からなくなる
  rig.tick(adc_for_angle(68.0), false, false);
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::LIFT_LINK, rig.out);
}

// --- 付いている機器の切り替え（§11・§11.4）---

void test_equip_bits_roundtrip_ignores_unknown() {
  ArmEquip all;
  TEST_ASSERT_EQUAL_UINT32(31u, arm_equip_to_bits(all));  // 5 ビット全部 1
  ArmEquip off = all_off_equip();
  TEST_ASSERT_EQUAL_UINT32(0u, arm_equip_to_bits(off));
  ArmEquip partial;
  partial.deploy_sw = false;
  partial.tip_range = false;
  TEST_ASSERT_EQUAL_UINT32(1u | 4u | 8u, arm_equip_to_bits(partial));
  ArmEquip back = arm_equip_from_bits(arm_equip_to_bits(partial));
  TEST_ASSERT_TRUE(back.stow_sw);
  TEST_ASSERT_FALSE(back.deploy_sw);
  TEST_ASSERT_TRUE(back.tip_drive);
  TEST_ASSERT_TRUE(back.tip_contact);
  TEST_ASSERT_FALSE(back.tip_range);
  // 知らないビットは無視する
  ArmEquip ignored = arm_equip_from_bits(31u | (1u << 9) | (1u << 30));
  TEST_ASSERT_TRUE(ignored.all_on());
  ArmEquip def;  // 既定は全部オン（NVS に無いとき全部オン §11.1）
  TEST_ASSERT_TRUE(def.all_on());
}

void test_equip_output_fields_reflect_config() {
  Rig rig;
  ArmEquip e = all_off_equip();
  e.deploy_sw = true;
  rig.machine.set_equip(e);
  rig.tick(adc_for_angle(30.0), true, false);
  TEST_ASSERT_FALSE(rig.out.equip.stow_sw);
  TEST_ASSERT_TRUE(rig.out.equip.deploy_sw);
  TEST_ASSERT_FALSE(rig.out.equip_full);
  TEST_ASSERT_FALSE(rig.out.equip_rejected);
  rig.machine.set_equip(ArmEquip());  // 全部オンに戻す
  rig.tick(adc_for_angle(30.0), true, false);
  TEST_ASSERT_TRUE(rig.out.equip_full);
}

void test_stow_sw_off_mismatch_does_not_fault() {
  Rig rig;
  ArmEquip e;
  e.stow_sw = false;
  rig.machine.set_equip(e);
  // 格納位置のスイッチが押されたまま角度が上（付いているときは SW_MISMATCH）
  rig.settle(50.0, true);
  assert_state(ArmState::IDLE, rig.out);
  assert_reason(FaultReason::NONE, rig.out);
  // stow_sw オフの IDLE の arm out は null（false にならない §11.3）
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(rig.out.lift_out));
  TEST_ASSERT_FALSE(rig.out.equip.stow_sw);
  TEST_ASSERT_FALSE(rig.out.equip_full);
}

void test_stow_sw_off_below_stow_angle_no_sw_mismatch() {
  Rig rig;
  ArmEquip e;
  e.stow_sw = false;
  rig.machine.set_equip(e);
  // 境界の直前: stow(30) - tol(8) = 22 の上
  rig.settle(22.5);
  assert_state(ArmState::IDLE, rig.out);
  assert_reason(FaultReason::NONE, rig.out);
  // 境界の直後: 下（スイッチが無いのに SW_MISMATCH で FAULT にならない）
  rig.settle(21.5);
  assert_state(ArmState::IDLE, rig.out);
  assert_reason(FaultReason::NONE, rig.out);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(rig.out.lift_out));
}

void test_stow_sw_on_below_stow_angle_sw_mismatch() {
  Rig rig;  // 全部オンが既定
  rig.settle(21.5);  // stow_angle_deg - sw_tol_deg の直後
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::SW_MISMATCH, rig.out);
}

void test_deploy_sw_off_deploy_sw_pressed_no_sw_mismatch() {
  Rig rig;
  ArmEquip e;
  e.deploy_sw = false;
  rig.machine.set_equip(e);
  // 展開位置のスイッチが押されたまま角度が下（付いているときは SW_MISMATCH）
  rig.settle(50.0, false, true);
  assert_state(ArmState::IDLE, rig.out);
  assert_reason(FaultReason::NONE, rig.out);
}

void test_deploy_sw_on_deploy_sw_pressed_sw_mismatch() {
  Rig rig;
  rig.settle(50.0, false, true);
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::SW_MISMATCH, rig.out);
}

void test_stow_sw_off_stow_stops_by_angle() {
  Rig rig;
  ArmEquip e;
  e.stow_sw = false;
  rig.machine.set_equip(e);
  rig.settle(90.0);
  UiMsg go = ui_msg(UiKind::GOTO, false);
  rig.tick(adc_for_angle(90.0), true, false, &go);  // 格納を始める（物理スイッチは押されたまま）
  assert_state(ArmState::MOVING, rig.out);
  rig.pass_preroll();  // 待ちを経てから下ろし始める
  // 角度を下げていく。スイッチは押されたままなので、角度で止める（§11.3）
  double deg = 90.0;
  ArmOutput o;
  for (int i = 0; i < 400 && o.state != ArmState::IDLE; ++i) {
    deg = std::max(26.0, deg - 0.5);
    o = rig.tick(adc_for_angle(deg), true, false);
  }
  assert_state(ArmState::IDLE, o);  // 角度で到着（TIMEOUT にならない）
  assert_reason(FaultReason::NONE, o);
  TEST_ASSERT_TRUE(near(o.duty, 0.0, 0.001));
  TEST_ASSERT_TRUE(o.angle_deg > 28.0 && o.angle_deg <= 31.5);  // stow(30) + 不感帯(1) で止まる
  // IDLE の arm out は null（「格納位置にある」と言わない §11.3）
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(o.lift_out));
}

void test_equip_restored_turns_switch_guards_back_on() {
  Rig rig;
  ArmEquip e;
  e.stow_sw = false;
  rig.machine.set_equip(e);
  rig.settle(50.0, true);  // 食い違いでも FAULT にならない（オフ）
  assert_state(ArmState::IDLE, rig.out);
  UiMsg on = equip_msg(ArmEquip());  // 全部オンに戻す（IDLE なので受けられる）
  rig.tick(adc_for_angle(50.0), false, false, &on);
  TEST_ASSERT_TRUE(rig.machine.equip().stow_sw);
  rig.tick(adc_for_angle(50.0), true, false);  // 押されているまま角度が上 → 元の判定が効く
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::SW_MISMATCH, rig.out);
}

void test_deploy_sw_off_over_raise_boundary() {
  Rig rig;
  ArmEquip e;
  e.deploy_sw = false;
  rig.machine.set_equip(e);
  // 展開位置のスイッチが押されたまま起こす向きに出す（付いているときは LIMIT_DEPLOY）
  rig.settle(85.0, false, true);
  assert_state(ArmState::IDLE, rig.out);
  UiMsg jog = ui_msg(UiKind::JOG, true);
  rig.tick(adc_for_angle(85.0), false, true, &jog);  // PRECHECK
  rig.tick(adc_for_angle(85.0), false, true, &jog);  // MOVING（起こす向きの出力）
  assert_state(ArmState::MOVING, rig.out);
  rig.pass_preroll(10);  // 寸動は待たない。ping を送りながら数周期だけ進める
  TEST_ASSERT_TRUE(near(rig.out.duty, rig.cfg.jog_duty_raise, 0.001));
  for (int i = 0; i < 50; ++i) {
    rig.tick(adc_for_angle(94.8), false, true, &jog);  // 90 + 5 の直前
  }
  assert_state(ArmState::MOVING, rig.out);  // 起こし過ぎにならない
  assert_reason(FaultReason::NONE, rig.out);
  for (int i = 0; i < 50 && rig.out.state != ArmState::FAULT; ++i) {
    rig.tick(adc_for_angle(95.1), false, true, &jog);  // 90 + 5 の直後
  }
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::OVER_RAISE, rig.out);
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));  // 起こす向きの出力はその時点で 0
}

void test_deploy_sw_restored_by_equip_on() {
  Rig rig;
  ArmEquip e;
  e.deploy_sw = false;
  rig.machine.set_equip(e);
  rig.settle(85.0, false, true);
  UiMsg jog = ui_msg(UiKind::JOG, true);
  rig.tick(adc_for_angle(85.0), false, true, &jog);
  rig.tick(adc_for_angle(85.0), false, true, &jog);  // MOVING（スイッチが押されても止まらない）
  assert_state(ArmState::MOVING, rig.out);
  UiMsg stop = ui_msg(UiKind::STOP);
  rig.tick(adc_for_angle(85.0), false, true, &stop);  // IDLE に戻す
  UiMsg on = equip_msg(ArmEquip());
  rig.tick(adc_for_angle(85.0), false, true, &on);  // IDLE なので受けられる
  TEST_ASSERT_TRUE(rig.machine.equip().deploy_sw);
  rig.tick(adc_for_angle(85.0), false, false, &jog);  // PRECHECK
  rig.tick(adc_for_angle(85.0), false, false, &jog);  // MOVING（寸動はこの周期から出力が出る）
  TEST_ASSERT_TRUE(near(rig.out.duty, rig.cfg.jog_duty_raise, 0.001));
  TEST_ASSERT_FALSE(rig.out.warn_preroll);
  rig.pass_preroll(10);  // ping を送りながら数周期だけ進める（待ちは無い）
  rig.tick(adc_for_angle(85.0), false, true, &jog);  // 出力が出たままスイッチが押される → LIMIT_DEPLOY
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::LIMIT_DEPLOY, rig.out);
}

void test_equip_rejected_in_precheck_and_moving() {
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);  // PRECHECK
  assert_state(ArmState::PRECHECK, rig.out);
  UiMsg off = equip_msg(all_off_equip());
  rig.tick(adc_for_angle(50.0), false, false, &off);  // PRECHECK では受けない
  TEST_ASSERT_TRUE(rig.out.equip_rejected);
  TEST_ASSERT_TRUE(rig.machine.equip().stow_sw);  // 構成は変わらない
  rig.tick(adc_for_angle(50.0), false, false);  // MOVING へ
  assert_state(ArmState::MOVING, rig.out);
  rig.tick(adc_for_angle(50.0), false, false, &off);  // MOVING でも受けない
  TEST_ASSERT_TRUE(rig.out.equip_rejected);
  TEST_ASSERT_TRUE(rig.machine.equip().stow_sw);
  UiMsg stop = ui_msg(UiKind::STOP);
  rig.tick(adc_for_angle(50.0), false, false, &stop);  // IDLE
  rig.tick(adc_for_angle(50.0), false, false, &off);  // IDLE では受けられる
  TEST_ASSERT_FALSE(rig.machine.equip().stow_sw);
  // equip_rejected は 1 秒後に消える
  for (int i = 0; i < 110; ++i) {
    rig.tick(adc_for_angle(50.0), false, false);
  }
  TEST_ASSERT_FALSE(rig.out.equip_rejected);
}

void test_equip_accepted_in_fault_does_not_clear() {
  Rig rig;
  rig.settle(50.0, true);  // SW_MISMATCH で FAULT
  assert_state(ArmState::FAULT, rig.out);
  assert_reason(FaultReason::SW_MISMATCH, rig.out);
  const int seq = rig.out.seq;
  UiMsg off = equip_msg(all_off_equip());
  rig.tick(adc_for_angle(50.0), false, false, &off);  // FAULT でも受けられる
  TEST_ASSERT_FALSE(rig.machine.equip().stow_sw);
  assert_state(ArmState::FAULT, rig.out);  // 解かない（解くのは解除だけ）
  assert_reason(FaultReason::SW_MISMATCH, rig.out);
  UiMsg clear;
  clear.kind = UiKind::CLEAR;
  clear.clear_seq = seq;
  rig.tick(adc_for_angle(50.0), false, false, &clear);  // 解除はできる
  assert_state(ArmState::IDLE, rig.out);
  assert_reason(FaultReason::NONE, rig.out);
}

void test_equip_decode_requires_all_five() {
  UiMsg m;
  TEST_ASSERT_TRUE(decode_ui(
      "{\"t\":\"equip\",\"stow_sw\":true,\"deploy_sw\":false,\"tip_drive\":false,"
      "\"tip_contact\":true,\"tip_range\":false}",
      &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(UiKind::EQUIP), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(m.equip.stow_sw);
  TEST_ASSERT_FALSE(m.equip.deploy_sw);
  TEST_ASSERT_FALSE(m.equip.tip_drive);
  TEST_ASSERT_TRUE(m.equip.tip_contact);
  TEST_ASSERT_FALSE(m.equip.tip_range);
  // 欠けた equip は読まない
  TEST_ASSERT_FALSE(decode_ui(
      "{\"t\":\"equip\",\"stow_sw\":true,\"deploy_sw\":false,\"tip_drive\":true,"
      "\"tip_contact\":true}",
      &m));
  TEST_ASSERT_FALSE(decode_ui(
      "{\"t\":\"equip\",\"stow_sw\":1,\"deploy_sw\":false,\"tip_drive\":true,"
      "\"tip_contact\":true,\"tip_range\":true}",
      &m));
}

void test_encode_ui_state_includes_equip() {
  UiState st;
  st.state = "IDLE";
  st.angle_deg = 30.0;
  st.angle_valid = true;
  st.adc_raw = 1000;
  st.reason = "NONE";
  st.calibrated = true;
  st.lift_link = ArmTri::YES;
  st.lift_out = ArmTri::NO;
  st.equip.deploy_sw = false;
  st.equip.tip_range = false;
  st.equip_full = false;
  st.equip_rejected = true;
  char buf[1024];
  const size_t n = encode_ui_state(st, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"equip\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"stow_sw\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"deploy_sw\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"tip_drive\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"tip_contact\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"tip_range\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"equip_full\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"equip_rejected\":true"));
}

// --- 先端の手動操作（§12・§12.5）---

UiMsg tip_msg(bool down) {
  UiMsg m;
  m.kind = UiKind::TIP;
  m.tip_down = down;
  return m;
}

// TipMachine と ArmMachine を本番（main.cpp）と同じ順で呼ぶ道具。
// ArmMachine::step() のあとに TipMachine::step() を呼び、先端の向きを
// 次の周期の ArmMachine の tip_moving へ入れる。
struct TipRig {
  Rig rig;
  TipMachine tip{rig.cfg};
  TipOutput tout;
  int prev_dir = 0;

  TipOutput tick2(int adc_raw, bool stow_sw, bool deploy_sw, const UiMsg* ui = nullptr,
                  bool contact = false) {
    rig.tip_moving = (prev_dir != 0);
    rig.tick(adc_raw, stow_sw, deploy_sw, ui);
    TipInput in;
    in.now_ms = rig.t;
    if (ui != nullptr) {
      in.ui = *ui;
    } else if (rig.ping) {
      in.ui = ui_msg(UiKind::PING);
    }
    in.contact_pressed = contact;
    in.equip = rig.out.equip;
    in.arm_state = rig.out.state;
    in.drum_duty = rig.out.duty;
    in.steps_elapsed = (prev_dir > 0) ? 1 : (prev_dir < 0 ? -1 : 0);  // HAL のタイマが 1 周期に 1 歩進めた形
    tout = tip.step(in);
    prev_dir = tout.dir;
    return tout;
  }

  void settle2(double deg, bool stow_sw = false, bool deploy_sw = false, int steps = 50) {
    for (int i = 0; i < steps; ++i) {
      tick2(adc_for_angle(deg), stow_sw, deploy_sw);
    }
  }
};

int popcount8(uint8_t v) {
  int n = 0;
  for (int i = 0; i < 8; ++i) {
    if (v & (1u << i)) ++n;
  }
  return n;
}

void test_tip_coils_adjacent_differ_by_one() {
  for (int p = 0; p < 8; ++p) {
    const uint8_t a = tip_coils(p);
    const uint8_t b = tip_coils((p + 1) % 8);  // 一周で戻る（相 7 の隣は相 0）
    TEST_ASSERT_EQUAL_INT(1, popcount8(static_cast<uint8_t>(a ^ b)));
    const int on = popcount8(a);
    TEST_ASSERT_TRUE(on == 1 || on == 2);  // ハーフステップは 1 本または 2 本だけ勵磁する
  }
  // 負の位相も 0〜7 に直る
  TEST_ASSERT_EQUAL_INT(tip_coils(0), tip_coils(-8));
  TEST_ASSERT_EQUAL_INT(tip_coils(7), tip_coils(-1));
}

void test_decode_tip() {
  UiMsg m;
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"tip\",\"dir\":\"down\"}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(UiKind::TIP), static_cast<int>(m.kind));
  TEST_ASSERT_TRUE(m.tip_down);
  TEST_ASSERT_TRUE(decode_ui("{\"t\":\"tip\",\"dir\":\"up\"}", &m));
  TEST_ASSERT_FALSE(m.tip_down);
  TEST_ASSERT_FALSE(decode_ui("{\"t\":\"tip\",\"dir\":\"side\"}", &m));
  TEST_ASSERT_FALSE(decode_ui("{\"t\":\"tip\"}", &m));
}

void test_tip_moves_only_while_held_hold_timeout_boundary() {
  TipRig rig;
  rig.settle2(30.0, true);  // IDLE（格納位置で静止）
  assert_state(ArmState::IDLE, rig.rig.out);
  UiMsg down = tip_msg(true);
  TipOutput o = rig.tick2(adc_for_angle(30.0), true, false, &down);
  TEST_ASSERT_EQUAL_INT(1, o.dir);  // 下げる向き（+1）
  TEST_ASSERT_TRUE(o.moving);
  // tip が来なくても ARM_UI_HOLD_TIMEOUT_MS（300）までは動く。境界の直前
  for (int i = 0; i < 30; ++i) {
    o = rig.tick2(adc_for_angle(30.0), true, false);  // 300 ms 経過
  }
  TEST_ASSERT_EQUAL_INT(1, o.dir);  // 300 ms の時点ではまだ動く（> で切れる）
  o = rig.tick2(adc_for_angle(30.0), true, false);  // 310 ms
  TEST_ASSERT_EQUAL_INT(0, o.dir);  // 途切れたら止まる
  TEST_ASSERT_FALSE(o.moving);
}

void test_tip_stays_while_held_and_ping_alive() {
  TipRig rig;
  rig.settle2(30.0, true);
  UiMsg down = tip_msg(true);
  TipOutput o = rig.tick2(adc_for_angle(30.0), true, false, &down);
  // 押している間（tip が 100 ms ごと）かつ ping が生きていれば、1000 ms を越えても動く
  for (int i = 0; i < 150; ++i) {
    if (i % 10 == 0) {
      o = rig.tick2(adc_for_angle(30.0), true, false, &down);
    } else {
      o = rig.tick2(adc_for_angle(30.0), true, false);
    }
  }
  TEST_ASSERT_EQUAL_INT(1, o.dir);
  TEST_ASSERT_TRUE(o.moving);
}

void test_tip_stops_when_ping_lost_boundary() {
  TipRig rig;
  rig.settle2(30.0, true);
  // tip は来続ける（押したまま）が ping が来ない。最後の ping は最初の tip の 1 周期前
  rig.rig.ping = false;
  UiMsg down = tip_msg(true);
  rig.tick2(adc_for_angle(30.0), true, false, &down);  // 最初の tip
  TipOutput o;
  for (int i = 0; i < 99; ++i) {
    o = rig.tick2(adc_for_angle(30.0), true, false, &down);  // 最後の ping から 1000 ms
  }
  TEST_ASSERT_EQUAL_INT(1, o.dir);  // 1000 ms の時点ではまだ動く
  o = rig.tick2(adc_for_angle(30.0), true, false, &down);  // 1010 ms
  TEST_ASSERT_EQUAL_INT(0, o.dir);  // ping の途切れで止まる
}

void test_tip_stop_message_stops() {
  TipRig rig;
  rig.settle2(30.0, true);
  UiMsg down = tip_msg(true);
  TipOutput o = rig.tick2(adc_for_angle(30.0), true, false, &down);
  TEST_ASSERT_EQUAL_INT(1, o.dir);
  UiMsg stop = ui_msg(UiKind::STOP);
  o = rig.tick2(adc_for_angle(30.0), true, false, &stop);
  TEST_ASSERT_EQUAL_INT(0, o.dir);
}

void test_tip_contact_blocks_down_not_up() {
  TipRig rig;
  rig.settle2(30.0, true);
  UiMsg down = tip_msg(true);
  UiMsg up = tip_msg(false);
  // 接触が押されていると下げる向きは 0（押され始めたら即時に止める §12.2）
  TipOutput o = rig.tick2(adc_for_angle(30.0), true, false, &down, true);
  TEST_ASSERT_EQUAL_INT(0, o.dir);
  TEST_ASSERT_TRUE(o.contact);  // 接触の読みは出る
  // 上げる向きは動く（盤から離れる向きは止めない）
  o = rig.tick2(adc_for_angle(30.0), true, false, &up, true);
  TEST_ASSERT_EQUAL_INT(-1, o.dir);
  // 接触が離れれば下げる向きも動く
  o = rig.tick2(adc_for_angle(30.0), true, false, &down, false);
  TEST_ASSERT_EQUAL_INT(1, o.dir);
}

void test_tip_contact_off_ignores_contact() {
  TipRig rig;
  ArmEquip e;
  e.tip_contact = false;
  rig.rig.machine.set_equip(e);
  rig.settle2(30.0, true);
  UiMsg down = tip_msg(true);
  // tip_contact オフなら接触を見ない（下げる向きが止まらない §12.2）
  TipOutput o = rig.tick2(adc_for_angle(30.0), true, false, &down, true);
  TEST_ASSERT_EQUAL_INT(1, o.dir);
  TEST_ASSERT_FALSE(o.contact);  // 接触の読みは出ない
}

void test_tip_drive_off_does_not_move() {
  TipRig rig;
  ArmEquip e;
  e.tip_drive = false;
  rig.rig.machine.set_equip(e);
  rig.settle2(30.0, true);
  UiMsg down = tip_msg(true);
  TipOutput o = rig.tick2(adc_for_angle(30.0), true, false, &down);
  TEST_ASSERT_EQUAL_INT(0, o.dir);
  TEST_ASSERT_FALSE(o.moving);
}

void test_tip_estop_does_not_move() {
  TipRig rig;
  rig.settle2(30.0, true);
  UiMsg estop = ui_msg(UiKind::ESTOP);
  rig.tick2(adc_for_angle(30.0), true, false, &estop);
  assert_state(ArmState::ESTOP, rig.rig.out);
  UiMsg up = tip_msg(false);
  TipOutput o = rig.tick2(adc_for_angle(30.0), true, false, &up);
  TEST_ASSERT_EQUAL_INT(0, o.dir);  // ESTOP では上げる向きも動かない
}

void test_tip_fault_moves_up_only() {
  TipRig rig;
  rig.settle2(50.0, true);  // SW_MISMATCH で FAULT（角度が上でスイッチが押されている）
  assert_state(ArmState::FAULT, rig.rig.out);
  UiMsg down = tip_msg(true);
  TipOutput o = rig.tick2(adc_for_angle(50.0), false, false, &down);
  TEST_ASSERT_EQUAL_INT(0, o.dir);  // FAULT では下げる向きは動かない
  UiMsg up = tip_msg(false);
  o = rig.tick2(adc_for_angle(50.0), false, false, &up);
  TEST_ASSERT_EQUAL_INT(-1, o.dir);  // 上げる向きだけ動く（spec §1。盤から離れる向き）
}

void test_tip_does_not_move_while_drum_moving() {
  TipRig rig;
  rig.settle2(50.0);
  rig.rig.lift_out = ArmTri::NO;  // PRECHECK が続く形にする
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick2(adc_for_angle(50.0), false, false, &go);  // PRECHECK
  assert_state(ArmState::PRECHECK, rig.rig.out);
  UiMsg down = tip_msg(true);
  TipOutput o = rig.tick2(adc_for_angle(50.0), false, false, &down);
  assert_state(ArmState::PRECHECK, rig.rig.out);
  TEST_ASSERT_EQUAL_INT(0, o.dir);  // PRECHECK の間は先端は動かない
  rig.rig.lift_out = ArmTri::YES;
  rig.tick2(adc_for_angle(50.0), false, false);  // MOVING へ
  assert_state(ArmState::MOVING, rig.rig.out);
  rig.rig.pass_preroll();  // 待ちを経てドラムの出力が出る
  o = rig.tick2(adc_for_angle(50.0), false, false, &down);
  TEST_ASSERT_EQUAL_INT(0, o.dir);  // MOVING の間も動かない
  TEST_ASSERT_TRUE(rig.rig.out.duty != 0.0);  // ドラムの出力が出ていることも確かめる
}

void test_tip_moving_rejects_drum_goto_hold_jog() {
  TipRig rig;
  rig.settle2(30.0, true);
  UiMsg down = tip_msg(true);
  TipOutput o = rig.tick2(adc_for_angle(30.0), true, false, &down);
  TEST_ASSERT_TRUE(o.moving);  // 先端が動いている
  // goto を受けない（IDLE のまま、出力 0）
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.rig.tip_moving = true;
  rig.rig.tick(adc_for_angle(30.0), true, false, &go);
  assert_state(ArmState::IDLE, rig.rig.out);
  TEST_ASSERT_TRUE(near(rig.rig.out.duty, 0.0, 0.001));
  // hold を受けない
  UiMsg hold = ui_msg(UiKind::HOLD, true);
  rig.rig.tick(adc_for_angle(30.0), true, false, &hold);
  assert_state(ArmState::IDLE, rig.rig.out);
  TEST_ASSERT_TRUE(near(rig.rig.out.duty, 0.0, 0.001));
  // jog を受けない（PRECHECK にも入らない）
  UiMsg jog = ui_msg(UiKind::JOG, true);
  rig.rig.tick(adc_for_angle(30.0), true, false, &jog);
  assert_state(ArmState::IDLE, rig.rig.out);
  TEST_ASSERT_TRUE(near(rig.rig.out.duty, 0.0, 0.001));
}

void test_tip_moving_still_accepts_stop_and_estop() {
  TipRig rig;
  rig.settle2(30.0, true);
  rig.rig.tip_moving = true;
  UiMsg estop = ui_msg(UiKind::ESTOP);
  rig.rig.tick(adc_for_angle(30.0), true, false, &estop);  // estop は受ける
  assert_state(ArmState::ESTOP, rig.rig.out);
}

void test_tip_moving_rejects_equip() {
  TipRig rig;
  rig.settle2(30.0, true);
  rig.rig.tip_moving = true;
  UiMsg off = equip_msg(all_off_equip());
  rig.rig.tick(adc_for_angle(30.0), true, false, &off);  // 先端が動いているので受けない
  TEST_ASSERT_TRUE(rig.rig.out.equip_rejected);
  TEST_ASSERT_TRUE(rig.rig.machine.equip().stow_sw);  // 構成は変わらない
  rig.rig.tip_moving = false;
  rig.rig.tick(adc_for_angle(30.0), true, false, &off);  // 止まれば受けられる
  TEST_ASSERT_FALSE(rig.rig.machine.equip().stow_sw);
}

void test_tip_moving_rejects_equip_in_fault() {
  TipRig rig;
  rig.settle2(50.0);  // IDLE（角度 50°）
  UiMsg up = tip_msg(false);
  TipOutput o = rig.tick2(adc_for_angle(50.0), false, false, &up);  // 先端を上げる
  TEST_ASSERT_EQUAL_INT(-1, o.dir);
  // 格納位置のスイッチを押されたまま角度が上 → SW_MISMATCH で FAULT。
  // 上げる向きは FAULT でも動くので、先端は動き続ける
  o = rig.tick2(adc_for_angle(50.0), true, false);
  assert_state(ArmState::FAULT, rig.rig.out);
  assert_reason(FaultReason::SW_MISMATCH, rig.rig.out);
  TEST_ASSERT_EQUAL_INT(-1, o.dir);  // FAULT のまま先端を上げている（tip_moving=true）
  // FAULT の間、equip は受けない（FAULT・ESTOP の側の受け付け §11.2・§12.2）
  UiMsg off = equip_msg(all_off_equip());
  rig.tick2(adc_for_angle(50.0), false, false, &off);
  TEST_ASSERT_TRUE(rig.rig.out.equip_rejected);
  TEST_ASSERT_TRUE(rig.rig.machine.equip().stow_sw);  // 構成は変わらない
  // 先端が止まれば受けられる（FAULT は解かない）
  UiMsg stop = ui_msg(UiKind::STOP);
  o = rig.tick2(adc_for_angle(50.0), false, false, &stop);
  TEST_ASSERT_EQUAL_INT(0, o.dir);
  rig.tick2(adc_for_angle(50.0), false, false, &off);
  TEST_ASSERT_FALSE(rig.rig.machine.equip().stow_sw);
  assert_state(ArmState::FAULT, rig.rig.out);  // FAULT は解かない
}

void test_tip_steps_count_while_moving() {
  TipRig rig;
  rig.settle2(30.0, true);
  UiMsg down = tip_msg(true);
  const int before = rig.tick2(adc_for_angle(30.0), true, false, &down).steps;
  int last = before;
  for (int i = 0; i < 10; ++i) {
    last = rig.tick2(adc_for_angle(30.0), true, false).steps;
  }
  TEST_ASSERT_TRUE(last > before);  // 動きながら歩数を数える
  // 上げる向きでは歩数が減る（符号つき）
  UiMsg up = tip_msg(false);
  const int before_up = rig.tick2(adc_for_angle(30.0), true, false, &up).steps;
  int last_up = before_up;
  for (int i = 0; i < 10; ++i) {
    last_up = rig.tick2(adc_for_angle(30.0), true, false).steps;
  }
  TEST_ASSERT_TRUE(last_up < before_up);
}

// --- 距離計 GP2Y0E03 のレジスタから距離（§12.1。アプリケーションノートの式）---
// 距離 [cm] = (Distance[11:4] × 16 + Distance[3:0]) / 16 / 2^n。範囲は 4〜50 cm

void test_gp2y0e03_basic() {
  // (0x20×16+0)/16/4 = 8 cm = 80 mm
  const Gp2y0e03Reading r = gp2y0e03_from_registers(0x20, 0x00, 0x02);
  TEST_ASSERT_TRUE(r.valid);
  TEST_ASSERT_TRUE(near(r.mm, 80.0, 0.001));
}

void test_gp2y0e03_near_lower_boundary() {
  // (0x10×16+8)/16/4 = 4.125 cm = 41.25 mm（範囲 40 mm の境界付近。手で計算した期待値）
  const Gp2y0e03Reading r = gp2y0e03_from_registers(0x10, 0x08, 0x02);
  TEST_ASSERT_TRUE(r.valid);
  TEST_ASSERT_TRUE(near(r.mm, 41.25, 0.001));
  // 境界そのもの: (0x10×16+0)/16/4 = 4 cm = 40 mm（範囲内）
  const Gp2y0e03Reading lo_edge = gp2y0e03_from_registers(0x10, 0x00, 0x02);
  TEST_ASSERT_TRUE(lo_edge.valid);
  TEST_ASSERT_TRUE(near(lo_edge.mm, 40.0, 0.001));
}

void test_gp2y0e03_upper_boundary() {
  // (0xC8×16+0)/16/4 = 50 cm = 500 mm（範囲内）
  const Gp2y0e03Reading r = gp2y0e03_from_registers(0xC8, 0x00, 0x02);
  TEST_ASSERT_TRUE(r.valid);
  TEST_ASSERT_TRUE(near(r.mm, 500.0, 0.001));
}

void test_gp2y0e03_out_of_range_is_invalid() {
  // 500 mm 超: (0xFF×16+15)/16/2 = 127.96875 cm = 1279.6875 mm
  TEST_ASSERT_FALSE(gp2y0e03_from_registers(0xFF, 0x0F, 0x01).valid);
  // 40 mm 未満: (0x08×16+0)/16/4 = 2 cm = 20 mm
  TEST_ASSERT_FALSE(gp2y0e03_from_registers(0x08, 0x00, 0x02).valid);
  // 40 mm の直前: (0x0F×16+15)/16/4 = 3.984375 cm = 39.84375 mm
  TEST_ASSERT_FALSE(gp2y0e03_from_registers(0x0F, 0x0F, 0x02).valid);
}

void test_gp2y0e03_lo_upper_bits_discarded() {
  // 0x5F の上位 4 ビットは捨てる: 0xF8 は 0x08 と同じ
  const Gp2y0e03Reading with_upper = gp2y0e03_from_registers(0x10, 0xF8, 0x02);
  const Gp2y0e03Reading plain = gp2y0e03_from_registers(0x10, 0x08, 0x02);
  TEST_ASSERT_TRUE(with_upper.valid);
  TEST_ASSERT_TRUE(near(with_upper.mm, plain.mm, 0.001));
  TEST_ASSERT_TRUE(near(with_upper.mm, 41.25, 0.001));
  // 0xF0 は 0x00 と同じ（40 mm）
  const Gp2y0e03Reading masked = gp2y0e03_from_registers(0x10, 0xF0, 0x02);
  TEST_ASSERT_TRUE(masked.valid);
  TEST_ASSERT_TRUE(near(masked.mm, 40.0, 0.001));
}

void test_gp2y0e03_shift_one() {
  // n=1: (0x20×16+0)/16/2 = 16 cm = 160 mm
  const Gp2y0e03Reading r = gp2y0e03_from_registers(0x20, 0x00, 0x01);
  TEST_ASSERT_TRUE(r.valid);
  TEST_ASSERT_TRUE(near(r.mm, 160.0, 0.001));
}

void test_gp2y0e03_shift_uses_lower_bits() {
  // 0x35 の下位ビットで n を取る: 0x06 は n=2 として 80 mm
  const Gp2y0e03Reading r = gp2y0e03_from_registers(0x20, 0x00, 0x06);
  TEST_ASSERT_TRUE(r.valid);
  TEST_ASSERT_TRUE(near(r.mm, 80.0, 0.001));
  // n が 1 か 2 でなければ無し
  TEST_ASSERT_FALSE(gp2y0e03_from_registers(0x20, 0x00, 0x00).valid);
  TEST_ASSERT_FALSE(gp2y0e03_from_registers(0x20, 0x00, 0x03).valid);
}

void test_encode_ui_state_includes_tip() {
  UiState st;
  st.state = "IDLE";
  st.tip_dir = "down";
  st.tip_steps = 123;
  st.tip_contact_valid = true;
  st.tip_contact = true;
  st.tip_range_valid = true;
  st.tip_range_mm = 456;
  char buf[1024];  // warn の欄（§16.4）が増えたため大きくした
  size_t n = encode_ui_state(st, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"tip\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"dir\":\"down\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"steps\":123"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"contact\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"range_mm\":456"));
  // 止まっている間は dir null、tip_contact・tip_range がオフなら contact・range_mm null
  st.tip_dir = nullptr;
  st.tip_contact_valid = false;
  st.tip_range_valid = false;
  n = encode_ui_state(st, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"dir\":null"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"contact\":null"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"range_mm\":null"));
}

// --- 本システムからの指示と測定の流れ（§13・§13.5）---
// ArmMachine・TipMachine・MeasureMachine を本番（main.cpp）と同じ順で呼ぶ道具。
// 本システムの hello・ping は、pc_alive=true なら毎周期送る形で合成する。

struct MeasRig {
  Rig rig;
  TipMachine tip{rig.cfg};
  MeasureMachine meas{rig.cfg};
  TipOutput tout;
  MeasureOutput mout;
  int prev_tip_dir = 0;
  int prev_meas_dir = 0;
  bool prev_meas_active = false;
  bool pc_alive = true;
  bool hello_sent = false;
  int height_mm = 2000;
  bool height_ok = true;
  std::string owner = "arm";  // 昇降部の持ち主。hve の偽の昇降部と同じ動きで自動で変わる（差し戻し）
  std::string goto_status = "MOVING";
  std::string goto_reason = "NONE";
  std::string goto_by = "fk-arm";  // 昇降部が覚えた goto の送り主（自分の goto かを見分ける）
  int goto_press = 0;
  bool range_valid = true;
  int range_mm = 500;
  bool contact = false;

  PcMsg pc_msg(PcKind kind) {
    PcMsg m;
    m.kind = kind;
    return m;
  }
  PcMsg measure_msg(int target = 180, int lower_max = 400, int id = 7) {
    PcMsg m;
    m.kind = PcKind::MEASURE;
    m.id = id;
    m.range_target_mm = target;
    m.lower_max_mm = lower_max;
    return m;
  }

  MeasureOutput tick(const UiMsg* ui = nullptr, const PcMsg* pc = nullptr) {
    rig.measure_active = prev_meas_active;
    PcMsg pc_in;
    if (pc != nullptr) {
      pc_in = *pc;
      if (pc->kind == PcKind::HELLO) hello_sent = true;
    } else if (pc_alive) {
      pc_in = pc_msg(!hello_sent ? PcKind::HELLO : PcKind::PING);
      hello_sent = true;
    }
    rig.next_pc = pc_in;
    rig.tip_moving = (prev_tip_dir != 0);
    rig.tick(adc_for_angle(cur_deg_), stow_, deploy_, ui);
    // ArmMachine のあとに TipMachine（本番と同じ順）
    TipInput tin;
    tin.now_ms = rig.t;
    if (ui != nullptr) {
      tin.ui = *ui;
    } else if (rig.ping) {
      tin.ui = ui_msg(UiKind::PING);
    }
    tin.contact_pressed = contact;
    tin.equip = rig.out.equip;
    tin.arm_state = rig.out.state;
    tin.drum_duty = rig.out.duty;
    tin.measure_active = prev_meas_active;
    tin.measure_dir = prev_meas_dir;
    tin.steps_elapsed = (prev_tip_dir > 0) ? 1 : (prev_tip_dir < 0 ? -1 : 0);
    tout = tip.step(tin);
    prev_tip_dir = tout.dir;
    // TipMachine のあとに MeasureMachine（本番と同じ順）
    MeasureInput min;
    min.now_ms = rig.t;
    min.pc = pc_in;
    if (ui != nullptr) min.ui = *ui;
    min.pc_link = rig.out.pc_link;
    min.arm_state = rig.out.state;
    min.deployed = rig.out.deployed;
    min.meas_ready = rig.out.meas_ready;
    min.meas_touch = rig.out.meas_touch;  // §14.1（本番と同じ受け渡し）
    min.tip_moving = tout.moving;
    min.tip_steps = tout.steps;
    min.tip_range_valid = range_valid;
    min.tip_range_mm = range_mm;
    min.contact_pressed = contact;
    min.have_lift_state = rig.have_lift;
    min.lift.has_height = true;
    min.lift.height_mm = height_mm;
    min.lift.height_ok = height_ok;
    min.lift.owner = owner;
    min.lift.owner_name = "fk-arm";
    min.lift.goto_status = goto_status;
    min.lift.goto_reason = goto_reason;
    min.lift.goto_by = goto_by;
    min.lift.goto_press = goto_press;
    min.lift_state_at_ms = rig.lift_ready ? rig.t : rig.lift_at;
    mout = meas.step(min);
    prev_meas_dir = mout.tip_dir;
    prev_meas_active = (mout.phase != MeasPhase::IDLE);
    // 昇降部の動きの合成（hve の偽の昇降部と同じ動き。差し戻し）
    // hold・goto を受けたら持ち主は arm（goto は by・press つきで覚える）。
    // stop・release を受けたら持ち主を離す（owner が null になる）
    for (int i = 0; i < mout.cmd_count; ++i) {
      const LiftCmd& c = mout.cmds[i];
      if (c.kind == LiftCmdKind::HOLD_DOWN) {
        height_mm -= 10;
        owner = "arm";
      }
      if (c.kind == LiftCmdKind::GOTO) {
        owner = "arm";
        goto_by = "fk-arm";
        goto_press = c.press;
        goto_status = "MOVING";
        goto_reason = "NONE";
        if (height_mm < c.target_mm) height_mm = std::min(c.target_mm, height_mm + 20);
        if (height_mm > c.target_mm) height_mm = std::max(c.target_mm, height_mm - 20);
      }
      if (c.kind == LiftCmdKind::HOLD_STOP || c.kind == LiftCmdKind::RELEASE) {
        owner = "";
      }
    }
    if (goto_status == "ARRIVED") {
      owner = "";  // goto の ARRIVED の周期で持ち主を離す（hve と同じ）
    }
    return mout;
  }

  double cur_deg_ = 30.0;
  bool stow_ = true;
  bool deploy_ = false;

  // 展開位置（HOLD・90°）まで起こす（本システムの goto で起こす）
  void deploy() {
    if (rig.out.state == ArmState::HOLD) {
      // 前の流れのあと（HOLD のまま）。格納まで下ろしてから起こし直す
      PcMsg gs;
      gs.kind = PcKind::GOTO;
      gs.to_deploy = false;
      tick(nullptr, &gs);
      double deg = 90.0;
      stow_ = false;
      for (int i = 0; i < 400 && rig.out.state != ArmState::IDLE; ++i) {
        deg = std::max(30.0, deg - 0.5);
        cur_deg_ = deg;
        if (deg <= 31.0) stow_ = true;  // 格納位置のスイッチが押された（到着）
        tick();
      }
      assert_state(ArmState::IDLE, rig.out);
    }
    cur_deg_ = 30.0;
    stow_ = true;
    for (int i = 0; i < 50; ++i) tick();  // IDLE で格納位置に落着ける（pc の hello・ping を送る）
    const PcMsg go = pc_msg(PcKind::GOTO);
    (void)go;
    PcMsg g;
    g.kind = PcKind::GOTO;
    g.to_deploy = true;
    tick(nullptr, &g);
    stow_ = false;
    double deg = 30.0;
    for (int i = 0; i < 400 && rig.out.state != ArmState::HOLD; ++i) {
      deg = std::min(90.0, deg + 0.5);
      cur_deg_ = deg;
      tick();
    }
    assert_state(ArmState::HOLD, rig.out);
    TEST_ASSERT_TRUE(rig.out.deployed);
    TEST_ASSERT_TRUE(rig.out.pc_link);
    for (int i = 0; i < 20; ++i) tick();  // HOLD で落着ける
  }

  // 測定の流れを始める（既定の例は距離 180 mm・上限 400 mm）
  MeasureOutput start(int target = 180, int lower_max = 400, int id = 7) {
    PcMsg m = measure_msg(target, lower_max, id);
    return tick(nullptr, &m);
  }
};

bool has_cmd(const MeasureOutput& o, LiftCmdKind kind) {
  for (int i = 0; i < o.cmd_count; ++i) {
    if (o.cmds[i].kind == kind) return true;
  }
  return false;
}
bool has_stop_release(const MeasureOutput& o) {
  return o.cmd_count == 2 && o.cmds[0].kind == LiftCmdKind::HOLD_STOP &&
         o.cmds[1].kind == LiftCmdKind::RELEASE;
}
void assert_phase(MeasPhase expected, const MeasureOutput& o) {
  TEST_ASSERT_EQUAL_INT(static_cast<int>(expected), static_cast<int>(o.phase));
}
void assert_result(MeasResult expected, const MeasureOutput& o) {
  TEST_ASSERT_EQUAL_INT(static_cast<int>(expected), static_cast<int>(o.result));
}

void test_pc_hello_before_discard_and_pc_link() {
  // hello の前に来た goto は捨てる（IDLE のまま）
  Rig rig;
  rig.settle(30.0, true);
  PcMsg g;
  g.kind = PcKind::GOTO;
  g.to_deploy = true;
  rig.next_pc = g;
  rig.tick(adc_for_angle(30.0), true, false);
  assert_state(ArmState::IDLE, rig.out);
  // hello の前に来た ping も捨てる（pc_link は false のまま）
  PcMsg p;
  p.kind = PcKind::PING;
  rig.next_pc = p;
  rig.tick(adc_for_angle(30.0), true, false);
  TEST_ASSERT_FALSE(rig.out.pc_link);
  // hello が来て ping が続くと pc_link は true
  PcMsg h;
  h.kind = PcKind::HELLO;
  rig.next_pc = h;
  rig.tick(adc_for_angle(30.0), true, false);
  TEST_ASSERT_FALSE(rig.out.pc_link);  // hello だけでは ping が無いので false
  rig.next_pc = p;
  rig.tick(adc_for_angle(30.0), true, false);
  TEST_ASSERT_TRUE(rig.out.pc_link);
}

void test_stowed_two_forms_and_deployed_and_meas_ready() {
  // stow_sw オン: IDLE で格納位置のスイッチが押されていれば stowed
  Rig rig;
  rig.settle(30.0, true);
  assert_state(ArmState::IDLE, rig.out);
  TEST_ASSERT_TRUE(rig.out.stowed);
  TEST_ASSERT_FALSE(rig.out.deployed);
  TEST_ASSERT_TRUE(rig.out.meas_ready);  // 既定は全部オン
  // stow_sw オフ: §14.2（W-4）で改めた。人が確かめるまで stowed は false（角度で格納したことにならない）
  ArmEquip e;
  e.stow_sw = false;
  rig.machine.set_equip(e);
  rig.settle(30.0, false);
  TEST_ASSERT_FALSE(rig.out.stowed);
  rig.settle(35.0, false);  // stow_angle(30) + deadband(1) の上
  TEST_ASSERT_FALSE(rig.out.stowed);
  // meas_ready は tip の 3 つが全部オンのときだけ
  ArmEquip e2;
  e2.tip_range = false;
  Rig rig2;
  rig2.machine.set_equip(e2);
  rig2.settle(30.0, true);
  TEST_ASSERT_FALSE(rig2.out.meas_ready);
  // deployed は HOLD で展開位置のときだけ（HOLD の確かめは goto の試験で縛る）
}

void test_pc_goto_moves_with_pc_ping_only() {
  // 本システムが指示した動きは本システムの ping だけを見る（§13.3）。
  // 画面の ping が来ていなくても動く
  MeasRig r;
  r.rig.ping = false;  // 画面の ping は来ない
  r.deploy();
  assert_state(ArmState::HOLD, r.rig.out);
  // 本システムの ping が途切れたら PC_LINK で IDLE（FAULT にはしない）
  r.pc_alive = false;
  // HOLD からずれさせる（HOLD → MOVING で戻し始める。指示した側は本システム）
  r.cur_deg_ = 85.0;
  MeasureOutput o;
  for (int i = 0; i < 110; ++i) {
    o = r.tick();
  }
  TEST_ASSERT_TRUE(r.rig.out.state == ArmState::IDLE || r.rig.out.state == ArmState::HOLD);
  TEST_ASSERT_FALSE(r.rig.out.pc_link);
  // IDLE に戻ったら FAULT ではない
  if (r.rig.out.state == ArmState::IDLE) {
    assert_reason(FaultReason::NONE, r.rig.out);
  }
}

void test_pc_link_boundary() {
  // PC_LINK の境界（直前と直後）。本システムの goto で動かし、ping を止める
  MeasRig r;
  r.deploy();
  // もう一度展開の goto を本システムから出し、MOVING に入れる
  r.cur_deg_ = 60.0;  // HOLD からずれさせて戻し始める形にする
  r.pc_alive = false;
  // 最後の pc ping から 1000 ms の時点ではまだ動く（境界の直前）
  // 残りの時間は deploy で落着けた 20 周期（200 ms）なので、80 周期後に確かめる
  for (int i = 0; i < 100; ++i) {
    r.tick();
  }
  TEST_ASSERT_TRUE(r.rig.out.pc_link);  // 1000 ms の時点ではまだ true
  r.tick();
  TEST_ASSERT_FALSE(r.rig.out.pc_link);  // 1000 ms を越えたら false
}

void test_measure_rejected_conditions() {
  // deployed でない
  {
    MeasRig r;  // IDLE（格納位置）のまま起こさない
    for (int i = 0; i < 10; ++i) r.tick();
    MeasureOutput o = r.start();
    assert_phase(MeasPhase::IDLE, o);
    assert_result(MeasResult::REJECTED, o);
    TEST_ASSERT_EQUAL_STRING("not_deployed", o.reason);
    TEST_ASSERT_EQUAL_INT(0, o.cmd_count);
  }
  // meas_ready でない（tip_range オフ。§14.1 で tip_range だけに緩めた）
  {
    MeasRig r;
    ArmEquip e;
    e.tip_range = false;
    r.rig.machine.set_equip(e);
    r.deploy();
    MeasureOutput o = r.start();
    assert_phase(MeasPhase::IDLE, o);
    assert_result(MeasResult::REJECTED, o);
    TEST_ASSERT_EQUAL_STRING("not_ready", o.reason);
  }
  // 高さが読めない（height_ok=false）
  {
    MeasRig r;
    r.deploy();
    r.height_ok = false;
    MeasureOutput o = r.start();
    assert_result(MeasResult::REJECTED, o);
    TEST_ASSERT_EQUAL_STRING("height_unknown", o.reason);
  }
  // 先端が動いている
  {
    MeasRig r;
    r.deploy();
    UiMsg down;
    down.kind = UiKind::TIP;
    down.tip_down = true;
    r.tick(&down);
    TEST_ASSERT_TRUE(r.tout.moving);
    MeasureOutput o = r.start();
    assert_result(MeasResult::REJECTED, o);
    TEST_ASSERT_EQUAL_STRING("tip_moving", o.reason);
  }
}

void test_measure_lower_confirm_boundary() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;  // 目標（180）より遠い
  MeasureOutput o = r.start();
  assert_phase(MeasPhase::LOWER, o);
  TEST_ASSERT_TRUE(has_cmd(o, LiftCmdKind::HOLD_DOWN));
  TEST_ASSERT_EQUAL_INT(2000, o.start_height_mm);
  // 目標以下を 2 回だけ読んでも止まらない（ARM_MEAS_RANGE_CONFIRM=3 の直前）
  r.range_mm = 180;
  for (int i = 0; i < 2; ++i) {
    o = r.tick();
    assert_phase(MeasPhase::LOWER, o);
    TEST_ASSERT_TRUE(has_cmd(o, LiftCmdKind::HOLD_DOWN));
  }
  // 3 回目で stop → release を出して contact へ
  o = r.tick();
  assert_phase(MeasPhase::CONTACT, o);
  TEST_ASSERT_TRUE(has_stop_release(o));
}

void test_measure_lower_range_reset_and_none_keeps_lowering() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  // 180 を 2 回 → 181 でリセット → 180 を 2 回ではまだ lower
  r.range_mm = 180;
  r.tick();
  r.tick();
  r.range_mm = 181;
  MeasureOutput o = r.tick();
  assert_phase(MeasPhase::LOWER, o);
  r.range_mm = 180;
  o = r.tick();
  assert_phase(MeasPhase::LOWER, o);
  o = r.tick();
  assert_phase(MeasPhase::LOWER, o);
  // 距離計が「無し」の間は下げ続ける
  r.range_valid = false;
  o = r.tick();
  assert_phase(MeasPhase::LOWER, o);
  TEST_ASSERT_TRUE(has_cmd(o, LiftCmdKind::HOLD_DOWN));
}

void test_measure_lower_max_not_reached_and_boundary() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;  // 目標に届かない
  r.start(180, 400);
  MeasureOutput o;
  // 下げた量が上限（400）に届く直前（390）ではまだ lower
  for (int i = 0; i < 39; ++i) {
    o = r.tick();
  }
  TEST_ASSERT_EQUAL_INT(390, o.lowered_mm);
  assert_phase(MeasPhase::LOWER, o);
  // 上限に届いたら止めて raise_back へ（当てずに上げ戻す。結果 not_reached）
  o = r.tick();
  assert_result(MeasResult::NOT_REACHED, o);
  TEST_ASSERT_TRUE(has_cmd(o, LiftCmdKind::GOTO));
  assert_phase(MeasPhase::RAISE_BACK, o);
  // 昇降機は上げ戻っている（高さが戻る）
  for (int i = 0; i < 30; ++i) {
    o = r.tick();
  }
  TEST_ASSERT_EQUAL_INT(2000, r.height_mm);
  // ARRIVED で idle。結果は not_reached のまま
  r.goto_status = "ARRIVED";
  o = r.tick();
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::NOT_REACHED, o);
}

void test_measure_contact_saved_tip_up_done() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();
  assert_phase(MeasPhase::CONTACT, r.mout);
  // 先端を下げ、接触で止める（下げた歩数を数える）
  const int base_steps = r.tout.steps;
  for (int i = 0; i < 6; ++i) {
    MeasureOutput o = r.tick();
    TEST_ASSERT_EQUAL_INT(1, o.tip_dir);  // 下げる向き
  }
  r.contact = true;
  MeasureOutput o = r.tick();
  TEST_ASSERT_EQUAL_INT(0, o.tip_dir);  // 接触したら止める
  TEST_ASSERT_TRUE(r.tout.steps - base_steps >= 5);
  const int contact_steps = r.tout.steps - base_steps;
  // saved を 1 周期出す
  o = r.tick();
  TEST_ASSERT_TRUE(o.phase == MeasPhase::SAVED || o.phase == MeasPhase::TIP_UP);
  bool saw_saved = (o.phase == MeasPhase::SAVED);
  if (!saw_saved) {
    for (int i = 0; i < 3 && !saw_saved; ++i) {
      o = r.tick();
      saw_saved = (o.phase == MeasPhase::SAVED);
    }
  }
  TEST_ASSERT_TRUE(saw_saved);
  r.contact = false;
  // tip_up: 下げた歩数だけ上げる（歩数が contact 前に戻るまで）
  for (int i = 0; i < 30 && r.mout.phase != MeasPhase::RAISE_BACK; ++i) {
    o = r.tick();
    if (o.phase == MeasPhase::TIP_UP) TEST_ASSERT_EQUAL_INT(-1, o.tip_dir);
  }
  TEST_ASSERT_TRUE(r.tout.steps - base_steps <= 1);  // 下げた歩数だけ戻している
  TEST_ASSERT_TRUE(contact_steps >= 5);
  assert_phase(MeasPhase::RAISE_BACK, o);
  TEST_ASSERT_TRUE(has_cmd(o, LiftCmdKind::GOTO));
  // raise_back が ARRIVED で done
  for (int i = 0; i < 30; ++i) o = r.tick();
  TEST_ASSERT_EQUAL_INT(2000, r.height_mm);
  r.goto_status = "ARRIVED";
  o = r.tick();
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::DONE, o);
}

void test_measure_no_contact_at_tip_max() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();
  assert_phase(MeasPhase::CONTACT, r.mout);
  // 接触が来ず ARM_MEAS_TIP_MAX_STEPS（4096）まで下げたら no_contact で tip_up へ
  MeasureOutput o;
  for (int i = 0; i < 4200 && r.mout.phase == MeasPhase::CONTACT; ++i) {
    o = r.tick();
  }
  assert_result(MeasResult::NO_CONTACT, o);
  TEST_ASSERT_EQUAL_INT(-1, o.tip_dir);  // 上げる向きへ
  assert_phase(MeasPhase::TIP_UP, o);
  // 上げ戻して raise_back → ARRIVED。結果は no_contact のまま
  for (int i = 0; i < 4200 && r.mout.phase == MeasPhase::TIP_UP; ++i) {
    o = r.tick();
  }
  assert_phase(MeasPhase::RAISE_BACK, o);
  r.goto_status = "ARRIVED";
  o = r.tick();
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::NO_CONTACT, o);
}

void test_measure_raise_back_goto_fault() {
  // NOT_ARRIVED
  {
    MeasRig r;
    r.deploy();
    r.range_mm = 500;
    r.start(180, 400);
    for (int i = 0; i < 45; ++i) r.tick();  // not_reached → raise_back
    assert_phase(MeasPhase::RAISE_BACK, r.mout);
    r.goto_status = "NOT_ARRIVED";
    r.goto_reason = "TIMEOUT";
    MeasureOutput o = r.tick();
    assert_phase(MeasPhase::IDLE, o);
    assert_result(MeasResult::FAULT, o);
    TEST_ASSERT_EQUAL_STRING("TIMEOUT", o.reason);
  }
  // PREEMPTED
  {
    MeasRig r;
    r.deploy();
    r.range_mm = 500;
    r.start(180, 400);
    for (int i = 0; i < 45; ++i) r.tick();
    assert_phase(MeasPhase::RAISE_BACK, r.mout);
    r.goto_status = "PREEMPTED";
    r.goto_reason = "PREEMPTED";
    MeasureOutput o = r.tick();
    assert_phase(MeasPhase::IDLE, o);
    assert_result(MeasResult::FAULT, o);
    TEST_ASSERT_EQUAL_STRING("PREEMPTED", o.reason);
  }
}

void test_measure_abort_pc_stop() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  const PcMsg stop = r.pc_msg(PcKind::STOP);
  MeasureOutput o = r.tick(nullptr, &stop);
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::STOPPED, o);
  TEST_ASSERT_TRUE(has_stop_release(o));
  TEST_ASSERT_EQUAL_INT(0, o.tip_dir);
  // 上げ戻さない（その後も goto を出さない）
  o = r.tick();
  TEST_ASSERT_EQUAL_INT(0, o.cmd_count);
}

void test_measure_abort_ui_stop() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  const UiMsg stop = ui_msg(UiKind::STOP);
  MeasureOutput o = r.tick(&stop);
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::STOPPED, o);
  TEST_ASSERT_TRUE(has_stop_release(o));
  TEST_ASSERT_EQUAL_INT(0, o.tip_dir);
}

void test_measure_abort_estop() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  const UiMsg estop = ui_msg(UiKind::ESTOP);
  MeasureOutput o = r.tick(&estop);
  assert_state(ArmState::ESTOP, r.rig.out);
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::FAULT, o);
  TEST_ASSERT_TRUE(has_stop_release(o));
  TEST_ASSERT_EQUAL_INT(0, o.tip_dir);
}

void test_measure_abort_arm_fault() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  // 腕の FAULT を起こす（格納位置のスイッチが押されたまま角度が上 → SW_MISMATCH）
  r.stow_ = true;
  MeasureOutput o = r.tick();
  assert_state(ArmState::FAULT, r.rig.out);
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::FAULT, o);
  TEST_ASSERT_TRUE(has_stop_release(o));
  TEST_ASSERT_EQUAL_INT(0, o.tip_dir);
}

void test_measure_abort_pc_link() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();  // contact まで進める（下げる量の上限に当たらないように）
  assert_phase(MeasPhase::CONTACT, r.mout);
  r.pc_alive = false;  // 本システムの ping が途切れる
  MeasureOutput o;
  // PC_LINK の境界（1000 ms）。途切れの直前はまだ contact
  for (int i = 0; i < 99; ++i) {
    o = r.tick();
  }
  assert_phase(MeasPhase::CONTACT, o);
  for (int i = 0; i < 10 && o.phase != MeasPhase::IDLE; ++i) {
    o = r.tick();  // やめた周期の出力をそのまま見る（後の idle は命令を出さない）
  }
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::STOPPED, o);
  TEST_ASSERT_EQUAL_STRING("PC_LINK", o.reason);
  TEST_ASSERT_TRUE(has_stop_release(o));
}

void test_measure_abort_lift_state_stale() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();  // contact まで進める（下げる量の上限に当たらないように）
  assert_phase(MeasPhase::CONTACT, r.mout);
  r.rig.lift_ready = false;  // 昇降部の state が届かなくなる
  const uint32_t last_state_t = r.rig.lift_at;
  const uint32_t timeout_ms = r.rig.cfg.lift_state_timeout_ms;
  MeasureOutput o;
  // 途切れの境界の直前（差が timeout ちょうど）はまだ contact
  while (r.rig.t - last_state_t < timeout_ms) {
    o = r.tick();
  }
  TEST_ASSERT_EQUAL_UINT32(timeout_ms, r.rig.t - last_state_t);
  assert_phase(MeasPhase::CONTACT, o);
  // 境界を越えたらやめる
  o = r.tick();  // やめた周期の出力をそのまま見る（後の idle は命令を出さない）
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::FAULT, o);
  TEST_ASSERT_TRUE(has_stop_release(o));
}

void test_measure_abort_owner_lost() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.tick();  // LOWER のまま owner が arm になったのを見る（見た印が付く）
  // 持ち主が arm でなくなる（人などに取って代わられた）
  r.owner = "ui";
  MeasureOutput o = r.tick();
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::STOPPED, o);
  TEST_ASSERT_TRUE(has_stop_release(o));
  TEST_ASSERT_EQUAL_INT(0, o.tip_dir);
  // 上げ戻さない
  for (int i = 0; i < 5; ++i) {
    o = r.tick();
  }
  TEST_ASSERT_EQUAL_INT(0, o.cmd_count);
}

void test_measure_rejects_drum_equip_tip_during() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  assert_phase(MeasPhase::LOWER, r.mout);
  // ドラムの goto（画面）を受けない
  {
    UiMsg go = ui_msg(UiKind::GOTO, false);
    r.tick(&go);
    assert_state(ArmState::HOLD, r.rig.out);  // 展開のまま
  }
  // ドラムの goto（本システム）も受けない
  {
    PcMsg go;
    go.kind = PcKind::GOTO;
    go.to_deploy = false;
    r.tick(nullptr, &go);
    assert_state(ArmState::HOLD, r.rig.out);
  }
  // drum hold・jog も受けない
  {
    UiMsg hold = ui_msg(UiKind::HOLD, false);
    r.tick(&hold);
    assert_state(ArmState::HOLD, r.rig.out);
    UiMsg jog = ui_msg(UiKind::JOG, false);
    r.tick(&jog);
    assert_state(ArmState::HOLD, r.rig.out);
  }
  // equip を受けない（拒まれたことが出る）
  {
    UiMsg off = equip_msg(all_off_equip());
    r.tick(&off);
    TEST_ASSERT_TRUE(r.rig.out.equip_rejected);
    TEST_ASSERT_TRUE(r.rig.machine.equip().tip_drive);  // 構成は変わらない
  }
  // 先端の画面からの寸動を受けない（lower の間は先端は止まっている）
  {
    UiMsg down;
    down.kind = UiKind::TIP;
    down.tip_down = true;
    MeasureOutput o = r.tick(&down);
    TEST_ASSERT_FALSE(r.tout.moving);
    TEST_ASSERT_EQUAL_INT(0, o.tip_dir);
  }
  // stop は受ける（測定の流れはやめる）
  {
    const UiMsg stop = ui_msg(UiKind::STOP);
    MeasureOutput o = r.tick(&stop);
    assert_phase(MeasPhase::IDLE, o);
    assert_result(MeasResult::STOPPED, o);
  }
}

// --- 差し戻し（hve と同じ動きの偽の昇降部で通す）---

void run_full_flow(MeasRig& r) {
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();
  assert_phase(MeasPhase::CONTACT, r.mout);
  for (int i = 0; i < 6; ++i) r.tick();
  r.contact = true;
  r.tick();
  r.contact = false;
  for (int i = 0; i < 60 && r.mout.phase != MeasPhase::IDLE; ++i) r.tick();
  // hve の偽の昇降部と同じ動き: ARRIVED の周期で持ち主を離す（owner が null になる）
  r.goto_status = "ARRIVED";
  r.tick();
}

void test_measure_hve_like_fake_full_flow() {
  // release のあと owner が null になる hve と同じ動きで一通りの流れを通す（差し戻し）
  MeasRig r;
  // raise_back に入る時点で，他の接続の goto（by "fk"・ARRIVED）が残っている場面
  // （本システムが腕を起こす前に昇降機を上げた goto）
  r.deploy();
  r.range_mm = 500;
  r.start(180, 400);
  for (int i = 0; i < 45; ++i) r.tick();  // not_reached → raise_back
  assert_phase(MeasPhase::RAISE_BACK, r.mout);
  // 他の接続の goto の結果が残っている。自分の press でないので「まだ」として続ける
  r.goto_by = "fk";
  r.goto_press = 99;
  r.goto_status = "ARRIVED";
  MeasureOutput o = r.tick();
  assert_phase(MeasPhase::RAISE_BACK, o);  // 上げ戻さずに done にならない
  assert_result(MeasResult::NOT_REACHED, o);
  TEST_ASSERT_TRUE(has_cmd(o, LiftCmdKind::GOTO));  // goto を送り続ける
  // 自分の goto が ARRIVED になって初めて done（結果は not_reached のまま）
  // （直前の周期で送った goto を偽の昇降部が by・press つきで覚えている）
  r.goto_status = "ARRIVED";
  o = r.tick();
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::NOT_REACHED, o);
}

void test_measure_contact_owner_null_continues() {
  // contact の間に owner が null のままでも続ける（自分で release したあと。差し戻し）
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();
  assert_phase(MeasPhase::CONTACT, r.mout);
  TEST_ASSERT_TRUE(r.owner.empty());  // stop → release のあとで null
  for (int i = 0; i < 10; ++i) {
    MeasureOutput o = r.tick();
    assert_phase(MeasPhase::CONTACT, o);  // null でもやめない
  }
}

void test_measure_contact_owner_other_aborts() {
  // contact の間に owner が他（人など）になったらやめる（差し戻し）
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();
  assert_phase(MeasPhase::CONTACT, r.mout);
  r.owner = "human";
  MeasureOutput o = r.tick();
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::STOPPED, o);
  TEST_ASSERT_EQUAL_STRING("owner", o.reason);
  TEST_ASSERT_TRUE(has_stop_release(o));
}

void test_measure_lower_owner_other_aborts() {
  // lower の間に他の持ち主に取って代わられたらやめる（差し戻し）
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.tick();  // LOWER のまま owner が arm になったのを見る（見た印が付く）
  assert_phase(MeasPhase::LOWER, r.mout);
  // 自分の命令を出したあと owner が arm になったのを見たあとで，他になったらやめる
  r.owner = "ui";
  MeasureOutput o = r.tick();
  assert_phase(MeasPhase::IDLE, o);
  assert_result(MeasResult::STOPPED, o);
  TEST_ASSERT_TRUE(has_stop_release(o));
}

void test_measure_two_flows_in_a_row() {
  // 前の流れの印が次の流れに持ち越されない（2 回続けて流す。差し戻し）
  MeasRig r;
  r.height_mm = 2000;
  run_full_flow(r);
  assert_phase(MeasPhase::IDLE, r.mout);
  assert_result(MeasResult::DONE, r.mout);
  TEST_ASSERT_TRUE(r.owner.empty());  // ARRIVED のあとで持ち主は離れている
  // 2 回目も同じ一通りで完走する
  r.height_mm = 2000;
  run_full_flow(r);
  assert_phase(MeasPhase::IDLE, r.mout);
  assert_result(MeasResult::DONE, r.mout);
}

// --- 差し戻し 2 回目（measure の id・tip_clear）---

void test_measure_id_in_state_accepted_and_rejected() {
  // 受けた measure の id が状態に返る
  MeasRig r;
  r.deploy();
  MeasureOutput o = r.start(180, 400, 7);
  TEST_ASSERT_EQUAL_INT(7, o.id);
  assert_phase(MeasPhase::LOWER, o);
  // 拒んだ measure の id も状態に返る（deployed でない）
  MeasRig r2;
  for (int i = 0; i < 10; ++i) r2.tick();
  MeasureOutput o2 = r2.start(180, 400, 42);
  assert_result(MeasResult::REJECTED, o2);
  TEST_ASSERT_EQUAL_INT(42, o2.id);
  // まだ measure が無い間は null（id=0）
  MeasRig r3;
  MeasureOutput o3;
  for (int i = 0; i < 3; ++i) o3 = r3.tick();
  TEST_ASSERT_EQUAL_INT(0, o3.id);
}

void test_measure_tip_clear_flow() {
  MeasRig r;
  // 流れの前は true（一度も流していない）
  MeasureOutput o;
  for (int i = 0; i < 3; ++i) o = r.tick();
  TEST_ASSERT_TRUE(o.tip_clear);
  r.deploy();
  TEST_ASSERT_TRUE(r.mout.tip_clear);  // 流す前も true
  r.range_mm = 500;
  r.start();
  TEST_ASSERT_TRUE(r.mout.tip_clear);  // lower の間は先端を下げていないので true
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();
  assert_phase(MeasPhase::CONTACT, r.mout);
  // contact の途中（下げたまま）は false
  for (int i = 0; i < 5; ++i) o = r.tick();
  TEST_ASSERT_FALSE(o.tip_clear);
  // tip_up で戻しきったら true
  r.contact = true;
  r.tick();
  r.contact = false;
  for (int i = 0; i < 30 && r.mout.phase != MeasPhase::RAISE_BACK; ++i) r.tick();
  assert_phase(MeasPhase::RAISE_BACK, r.mout);
  TEST_ASSERT_TRUE(r.mout.tip_clear);
  // raise_back の間も true のまま
  r.goto_status = "ARRIVED";
  o = r.tick();
  assert_phase(MeasPhase::IDLE, o);
  TEST_ASSERT_TRUE(o.tip_clear);
}

void test_measure_tip_clear_stop_mid_contact_then_manual_up() {
  MeasRig r;
  r.deploy();
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();
  assert_phase(MeasPhase::CONTACT, r.mout);
  for (int i = 0; i < 5; ++i) r.tick();
  TEST_ASSERT_FALSE(r.mout.tip_clear);  // 下げたまま
  const int lowered_steps = r.tout.steps;
  // contact の途中で stop すると false のまま（上げ戻さない）
  const UiMsg stop = ui_msg(UiKind::STOP);
  MeasureOutput o = r.tick(&stop);
  assert_phase(MeasPhase::IDLE, o);
  TEST_ASSERT_FALSE(o.tip_clear);
  for (int i = 0; i < 5; ++i) {
    o = r.tick();
    TEST_ASSERT_FALSE(o.tip_clear);  // 止めたあとも false のまま
  }
  // 人が腕の画面の寸動で先端を上げる。下げた歩数を戻した直前は false、直後は true
  UiMsg down;
  down.kind = UiKind::TIP;
  down.tip_down = true;
  (void)down;
  UiMsg up;
  up.kind = UiKind::TIP;
  up.tip_down = false;
  r.tick(&up);  // 先端を上げる向きの寸動
  // 上げきるまでの残り歩数を 1 ずつ戻す。戻しきる直前は false、戻しきった時点で true
  bool was_false = false;
  bool saw_true = false;
  for (int i = 0; i < 40 && !saw_true; ++i) {
    o = r.tick(&up);
    if (!o.tip_clear) was_false = true;
    if (o.tip_clear) saw_true = true;
  }
  TEST_ASSERT_TRUE(was_false);  // 戻しきる直前は false
  TEST_ASSERT_TRUE(saw_true);   // 戻した時点で true
  TEST_ASSERT_TRUE(r.tout.steps <= lowered_steps);  // 下げた歩数（それ以上）に戻している
}

// --- 中間発表までの特例（§14・§14.3。W-3・W-4）---

void test_waiver_meas_touch_false_no_tip_command() {
  // meas_touch が false なら lower → saved → raise_back で done。先端に一度も指示が出ない
  MeasRig r;
  ArmEquip e;
  e.tip_drive = false;
  e.tip_contact = false;
  r.rig.machine.set_equip(e);
  r.deploy();
  TEST_ASSERT_TRUE(r.rig.out.meas_ready);   // §14.1: tip_range だけ見ている
  TEST_ASSERT_FALSE(r.rig.out.meas_touch);
  bool any_tip_dir = false;
  bool saw_contact = false;
  bool saw_saved = false;
  r.range_mm = 180;
  MeasureOutput o = r.start();
  assert_phase(MeasPhase::LOWER, o);
  for (int i = 0; i < 60 && o.phase != MeasPhase::IDLE; ++i) {
    if (r.mout.phase == MeasPhase::RAISE_BACK) r.goto_status = "ARRIVED";
    o = r.tick();
    if (r.tout.dir != 0 || o.tip_dir != 0) any_tip_dir = true;
    if (o.phase == MeasPhase::CONTACT) saw_contact = true;
    if (o.phase == MeasPhase::SAVED) saw_saved = true;
  }
  TEST_ASSERT_FALSE(any_tip_dir);  // 先端の出力が一度も出ない
  TEST_ASSERT_FALSE(saw_contact);  // contact を通らない
  TEST_ASSERT_TRUE(saw_saved);
  assert_result(MeasResult::DONE, o);
  TEST_ASSERT_EQUAL_INT(0, o.touched);  // 当てずに止めた
  TEST_ASSERT_TRUE(o.tip_clear);
  TEST_ASSERT_EQUAL_INT(0, r.tout.steps);
}

void test_waiver_meas_touch_true_flow_touched() {
  // meas_touch が true なら §13 のまま（当てる）。touched は最後の流れで当てたか
  MeasRig r;
  MeasureOutput o;
  for (int i = 0; i < 3; ++i) o = r.tick();
  TEST_ASSERT_EQUAL_INT(-1, o.touched);  // 流していなければ null
  r.deploy();
  TEST_ASSERT_TRUE(r.rig.out.meas_touch);
  r.range_mm = 500;
  r.start();
  r.range_mm = 180;
  for (int i = 0; i < 3; ++i) r.tick();
  assert_phase(MeasPhase::CONTACT, r.mout);
  TEST_ASSERT_EQUAL_INT(1, r.mout.touched);
  for (int i = 0; i < 6; ++i) r.tick();
  r.contact = true;
  r.tick();
  r.contact = false;
  for (int i = 0; i < 60 && r.mout.phase != MeasPhase::IDLE; ++i) r.tick();
  r.goto_status = "ARRIVED";
  o = r.tick();
  assert_result(MeasResult::DONE, o);
  TEST_ASSERT_EQUAL_INT(1, o.touched);
}

void test_waiver_decode_stow_confirm_pc_only() {
  PcMsg pc;
  TEST_ASSERT_TRUE(decode_pc("{\"t\":\"stow_confirm\"}", &pc));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PcKind::STOW_CONFIRM), static_cast<int>(pc.kind));
  UiMsg ui;
  TEST_ASSERT_FALSE(decode_ui("{\"t\":\"stow_confirm\"}", &ui));  // 腕の画面からは受けない
}

void make_confirmed(Rig& rig) {
  ArmEquip e;
  e.stow_sw = false;
  rig.machine.set_equip(e);
  rig.settle(30.0, false);
  PcMsg h;
  h.kind = PcKind::HELLO;
  rig.next_pc = h;
  rig.tick(adc_for_angle(30.0), false, false);
  TEST_ASSERT_FALSE(rig.out.stow_confirmed);  // 起動直後は立っていない
  TEST_ASSERT_TRUE(rig.out.stow_confirm_wait);
  TEST_ASSERT_FALSE(rig.out.stowed);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(rig.out.lift_out));
  PcMsg sc;
  sc.kind = PcKind::STOW_CONFIRM;
  rig.next_pc = sc;
  rig.tick(adc_for_angle(30.0), false, false);
  TEST_ASSERT_TRUE(rig.out.stow_confirmed);
  TEST_ASSERT_TRUE(rig.out.stowed);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NO), static_cast<int>(rig.out.lift_out));
  TEST_ASSERT_FALSE(rig.out.stow_confirm_wait);
  TEST_ASSERT_FALSE(rig.out.stow_confirm_rejected);
}

void test_waiver_stow_confirm_accept_outputs() {
  Rig rig;
  make_confirmed(rig);
}

void test_waiver_stow_confirm_rejected_conditions() {
  // stow_sw がオン
  {
    Rig rig;
    rig.settle(30.0, true);
    PcMsg h; h.kind = PcKind::HELLO; rig.next_pc = h;
    rig.tick(adc_for_angle(30.0), true, false);
    PcMsg sc; sc.kind = PcKind::STOW_CONFIRM; rig.next_pc = sc;
    rig.tick(adc_for_angle(30.0), true, false);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_TRUE(rig.out.stow_confirm_rejected);
  }
  // 窓の外（角度が stow_angle + deadband より上）
  {
    Rig rig;
    ArmEquip e; e.stow_sw = false; rig.machine.set_equip(e);
    rig.settle(35.0, false);
    TEST_ASSERT_FALSE(rig.out.stow_confirm_wait);
    PcMsg h; h.kind = PcKind::HELLO; rig.next_pc = h;
    rig.tick(adc_for_angle(35.0), false, false);
    PcMsg sc; sc.kind = PcKind::STOW_CONFIRM; rig.next_pc = sc;
    rig.tick(adc_for_angle(35.0), false, false);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_TRUE(rig.out.stow_confirm_rejected);
  }
  // IDLE でない（PRECHECK）
  {
    Rig rig;
    ArmEquip e; e.stow_sw = false; rig.machine.set_equip(e);
    rig.settle(30.0, false);
    PcMsg h; h.kind = PcKind::HELLO; rig.next_pc = h;
    rig.tick(adc_for_angle(30.0), false, false);
    PcMsg g; g.kind = PcKind::GOTO; g.to_deploy = true; rig.next_pc = g;
    rig.tick(adc_for_angle(30.0), false, false);
    assert_state(ArmState::PRECHECK, rig.out);
    PcMsg sc; sc.kind = PcKind::STOW_CONFIRM; rig.next_pc = sc;
    rig.tick(adc_for_angle(30.0), false, false);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_TRUE(rig.out.stow_confirm_rejected);
  }
  // 基準合わせが無い
  {
    Rig rig;
    ArmEquip e; e.stow_sw = false; rig.machine.set_equip(e);
    rig.machine.set_cal_points(CalPoints());
    for (int i = 0; i < 50; ++i) rig.tick(adc_for_angle(30.0), false, false);
    TEST_ASSERT_FALSE(rig.out.calibrated);
    PcMsg h; h.kind = PcKind::HELLO; rig.next_pc = h;
    rig.tick(adc_for_angle(30.0), false, false);
    PcMsg sc; sc.kind = PcKind::STOW_CONFIRM; rig.next_pc = sc;
    rig.tick(adc_for_angle(30.0), false, false);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_TRUE(rig.out.stow_confirm_rejected);
  }
}

void test_waiver_stow_confirm_cleared_by_each_condition() {
  // ドラムが動き出す（PRECHECK に入る）
  {
    Rig rig;
    make_confirmed(rig);
    UiMsg go = ui_msg(UiKind::GOTO, true);  // 画面の展開
    rig.tick(adc_for_angle(30.0), false, false, &go);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_FALSE(rig.out.stowed);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::YES), static_cast<int>(rig.out.lift_out));
  }
  // 角度が窓を出る
  {
    Rig rig;
    make_confirmed(rig);
    rig.settle(35.0, false);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_FALSE(rig.out.stowed);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(rig.out.lift_out));
  }
  // 角度が読めない（レールの外の生の値）
  {
    Rig rig;
    make_confirmed(rig);
    rig.tick(5000, false, false);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_FALSE(rig.out.stowed);
    TEST_ASSERT_TRUE(rig.out.lift_out != ArmTri::NO);
  }
  // 基準合わせの変更
  {
    Rig rig;
    make_confirmed(rig);
    UiMsg cal = ui_msg(UiKind::CAL, false);
    cal.cal_stow_point = false;
    rig.tick(adc_for_angle(30.0), false, false, &cal);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_FALSE(rig.out.stowed);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(rig.out.lift_out));
  }
  // equip の変更
  {
    Rig rig;
    make_confirmed(rig);
    ArmEquip e;  // stow_sw はオフのまま、ほかを切り替える
    e.stow_sw = false;
    UiMsg eq = equip_msg(e);
    rig.tick(adc_for_angle(30.0), false, false, &eq);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_FALSE(rig.out.stowed);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(ArmTri::NUL), static_cast<int>(rig.out.lift_out));
  }
  // FAULT/ESTOP（非常停止）
  {
    Rig rig;
    make_confirmed(rig);
    UiMsg estop = ui_msg(UiKind::ESTOP);
    rig.tick(adc_for_angle(30.0), false, false, &estop);
    assert_state(ArmState::ESTOP, rig.out);
    TEST_ASSERT_FALSE(rig.out.stow_confirmed);
    TEST_ASSERT_FALSE(rig.out.stowed);
    TEST_ASSERT_TRUE(rig.out.lift_out != ArmTri::NO);
  }
}

void test_waiver_encode_ui_state_fields() {
  char buf[1024];
  UiState st;
  st.meas_touch = false;
  st.stow_confirmed = true;
  st.stow_confirm_wait = false;
  st.stow_confirm_rejected = false;
  st.meas_touched_valid = true;
  st.meas_touched = false;
  TEST_ASSERT_TRUE(encode_ui_state(st, buf, sizeof(buf)) > 0);
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"meas_touch\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"stow_confirmed\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"stow_confirm_wait\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"stow_confirm_rejected\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"touched\":false"));
  UiState st2;  // 流していなければ touched は null
  TEST_ASSERT_TRUE(encode_ui_state(st2, buf, sizeof(buf)) > 0);
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"touched\":null"));
}

// --- ファームのネットワーク経由の更新（§15.2・§15.7）---
// 純関数の真偽（手で作った値）
void test_ota_allowed_truth_table() {
  ArmOutput arm;
  TipOutput tip;
  // BOOT・IDLE・HOLD（duty == 0）・FAULT・ESTOP は真
  for (ArmState s : {ArmState::BOOT, ArmState::IDLE, ArmState::HOLD, ArmState::FAULT, ArmState::ESTOP}) {
    arm.state = s;
    arm.duty = 0.0;
    tip.moving = false;
    TEST_ASSERT_TRUE(ota_allowed(arm, tip, false));
  }
  // PRECHECK・MOVING は偽（duty が 0 でも）
  for (ArmState s : {ArmState::PRECHECK, ArmState::MOVING}) {
    arm.state = s;
    arm.duty = 0.0;
    TEST_ASSERT_FALSE(ota_allowed(arm, tip, false));
  }
  // HOLD で duty != 0 は偽（ずれを戻している最中）
  arm.state = ArmState::HOLD;
  arm.duty = 0.30;
  TEST_ASSERT_FALSE(ota_allowed(arm, tip, false));
  arm.duty = -0.30;
  TEST_ASSERT_FALSE(ota_allowed(arm, tip, false));
  arm.duty = 0.0;
  // 先端が動いている間は偽
  tip.moving = true;
  TEST_ASSERT_FALSE(ota_allowed(arm, tip, false));
  tip.moving = false;
  // 測定の流れの途中は偽
  TEST_ASSERT_FALSE(ota_allowed(arm, tip, true));
  TEST_ASSERT_TRUE(ota_allowed(arm, tip, false));
}

namespace {
bool ota_now(MeasRig& r) {
  return ota_allowed(r.rig.out, r.tout, r.meas.active());
}
void settle_meas(MeasRig& r, double deg, bool stow) {
  r.cur_deg_ = deg;
  r.stow_ = stow;
  r.deploy_ = false;
  for (int i = 0; i < 50; ++i) r.tick();
}
}  // namespace

// 本番（main.cpp）と同じ順で ArmMachine・TipMachine・MeasureMachine を回して出した出力で確かめる。
// 手で作った値だけで済ませない（§15.7）。
void test_ota_production_order_idle_and_hold_are_allowed() {
  MeasRig r;
  settle_meas(r, 30.0, true);
  assert_state(ArmState::IDLE, r.rig.out);
  TEST_ASSERT_TRUE(ota_now(r));
  r.deploy();
  assert_state(ArmState::HOLD, r.rig.out);
  TEST_ASSERT_TRUE(near(r.rig.out.duty, 0.0, 0.001));  // 展開して保っている（出力 0）
  TEST_ASSERT_TRUE(ota_now(r));
}

void test_ota_production_order_goto_precheck_and_moving_are_rejected() {
  MeasRig r;
  settle_meas(r, 30.0, true);
  r.rig.lift_out = ArmTri::NO;  // PRECHECK が続く形にする
  UiMsg go = ui_msg(UiKind::GOTO, true);
  r.tick(&go);
  assert_state(ArmState::PRECHECK, r.rig.out);
  TEST_ASSERT_FALSE(ota_now(r));
  r.rig.lift_out = ArmTri::YES;
  r.tick();  // PRECHECK を通って MOVING へ
  assert_state(ArmState::MOVING, r.rig.out);
  TEST_ASSERT_FALSE(ota_now(r));
  for (int i = 0; i < 210; ++i) {
    r.tick();  // 待ち（§16.1）を経てドラムの出力が出るまで進める
  }
  r.cur_deg_ = 31.0;
  r.tick();
  assert_state(ArmState::MOVING, r.rig.out);
  TEST_ASSERT_TRUE(r.rig.out.duty != 0.0);
  TEST_ASSERT_FALSE(ota_now(r));
}

void test_ota_production_order_hold_and_jog_are_rejected() {
  // 押している間だけ動く操作（hold）の途中
  {
    MeasRig r;
    settle_meas(r, 50.0, false);
    UiMsg hold = ui_msg(UiKind::HOLD, true);
    r.tick(&hold);
    r.tick(&hold);  // PRECHECK を通って MOVING
    assert_state(ArmState::MOVING, r.rig.out);
    TEST_ASSERT_FALSE(ota_now(r));
    for (int i = 0; i < 5; ++i) {
      r.cur_deg_ = 50.0 + i * 0.1;
      r.tick(i % 2 == 0 ? &hold : nullptr);
    }
    assert_state(ArmState::MOVING, r.rig.out);
    TEST_ASSERT_FALSE(ota_now(r));
  }
  // 寸動（jog）の途中
  {
    MeasRig r;
    settle_meas(r, 50.0, false);
    UiMsg jog = ui_msg(UiKind::JOG, true);
    r.tick(&jog);
    assert_state(ArmState::PRECHECK, r.rig.out);
    TEST_ASSERT_FALSE(ota_now(r));
    r.tick(&jog);  // MOVING へ（寸動は待たず、この周期から出力が出る）
    TEST_ASSERT_TRUE(near(r.rig.out.duty, r.rig.cfg.jog_duty_raise, 0.001));
    for (int i = 0; i < 5; ++i) {
      r.tick(i % 2 == 0 ? &jog : nullptr);  // 寸動と ping を交互に送る
    }
    assert_state(ArmState::MOVING, r.rig.out);
    TEST_ASSERT_TRUE(r.rig.out.duty != 0.0);
    TEST_ASSERT_FALSE(ota_now(r));
  }
}

void test_ota_production_order_tip_and_measure_are_rejected() {
  // 先端の寸動の途中（腕は IDLE・出力 0。先端だけが動いている）
  {
    MeasRig r;
    settle_meas(r, 30.0, true);
    UiMsg down = tip_msg(true);
    r.tick(&down);
    TEST_ASSERT_TRUE(r.tout.moving);
    assert_state(ArmState::IDLE, r.rig.out);
    TEST_ASSERT_FALSE(ota_now(r));
  }
  // 測定の流れの途中（腕は HOLD・出力 0。流れだけが途中）
  {
    MeasRig r;
    r.deploy();
    r.range_mm = 500;
    r.start();
    TEST_ASSERT_TRUE(r.meas.active());
    assert_state(ArmState::HOLD, r.rig.out);
    TEST_ASSERT_TRUE(near(r.rig.out.duty, 0.0, 0.001));
    TEST_ASSERT_FALSE(ota_now(r));
  }
}

void test_ota_production_order_fault_and_estop_are_allowed() {
  // FAULT（角度が範囲の外。止めて解除待ち。出力 0）
  {
    MeasRig r;
    settle_meas(r, 30.0, true);
    r.cur_deg_ = 120.0;
    r.stow_ = false;
    for (int i = 0; i < 10 && r.rig.out.state != ArmState::FAULT; ++i) r.tick();
    assert_state(ArmState::FAULT, r.rig.out);
    TEST_ASSERT_TRUE(near(r.rig.out.duty, 0.0, 0.001));
    TEST_ASSERT_TRUE(ota_now(r));
  }
  // ESTOP（非常停止。解除待ち。出力 0）
  {
    MeasRig r;
    settle_meas(r, 30.0, true);
    UiMsg estop = ui_msg(UiKind::ESTOP);
    r.tick(&estop);
    assert_state(ArmState::ESTOP, r.rig.out);
    TEST_ASSERT_TRUE(near(r.rig.out.duty, 0.0, 0.001));
    TEST_ASSERT_TRUE(ota_now(r));
  }
}


// --- 動き出す前の警告の音（§16）---

void test_warn_preroll_stow_two_seconds_then_moves() {
  Rig rig;
  rig.settle(90.0);
  TEST_ASSERT_FALSE(rig.out.warn_on);  // IDLE では頼まない
  UiMsg go = ui_msg(UiKind::GOTO, false);
  rig.tick(adc_for_angle(90.0), false, false, &go);  // 格納は PRECHECK を通らない。待ちの段へ
  assert_state(ArmState::MOVING, rig.out);
  TEST_ASSERT_TRUE(rig.out.warn_on);
  TEST_ASSERT_TRUE(rig.out.warn_preroll);
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  const uint32_t t0 = rig.t;
  // 2000 ms の直前（1990 ms）まではデューティ 0 で待ち続ける
  for (int i = 0; i < 199; ++i) {
    rig.tick(adc_for_angle(90.0), false, false);
  }
  TEST_ASSERT_EQUAL_UINT32(1990, rig.t - t0);
  assert_state(ArmState::MOVING, rig.out);
  TEST_ASSERT_TRUE(rig.out.warn_preroll);
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  rig.tick(adc_for_angle(90.0), false, false);  // 2000 ms で明ける
  TEST_ASSERT_FALSE(rig.out.warn_preroll);
  TEST_ASSERT_TRUE(rig.out.warn_on);  // 動いている間も鳴らし続ける
  TEST_ASSERT_TRUE(rig.out.duty < 0.0);
}

void test_warn_preroll_hold_and_deploy_jog_no_wait() {
  // hold（格納する向き）
  {
    Rig rig;
    rig.settle(90.0);
    UiMsg hold = ui_msg(UiKind::HOLD, false);
    rig.tick(adc_for_angle(90.0), false, false, &hold);
    assert_state(ArmState::MOVING, rig.out);
    TEST_ASSERT_TRUE(rig.out.warn_preroll);
    TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
    rig.pass_preroll();  // hold を送り続けて待ちを明けさせる
    TEST_ASSERT_TRUE(rig.out.duty < 0.0);
    TEST_ASSERT_FALSE(rig.out.warn_preroll);
  }
  // goto 展開（PRECHECK の間は頼まず、通って MOVING に入った待ちの段で頼む）
  {
    Rig rig;
    rig.settle(30.0, true);
    UiMsg go = ui_msg(UiKind::GOTO, true);
    rig.tick(adc_for_angle(30.0), true, false, &go);
    assert_state(ArmState::PRECHECK, rig.out);
    TEST_ASSERT_FALSE(rig.out.warn_on);
    rig.tick(adc_for_angle(30.0), false, false);
    assert_state(ArmState::MOVING, rig.out);
    TEST_ASSERT_TRUE(rig.out.warn_on);
    TEST_ASSERT_TRUE(rig.out.warn_preroll);
    TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
    rig.pass_preroll();
    TEST_ASSERT_TRUE(rig.out.duty > 0.0);
  }
  // jog（起こす向き。基準合わせ無しでも PRECHECK は通るが、待ちの段には入らない §16.1 WP-ARM-12）
  {
    Rig rig;
    rig.machine.set_cal_points(CalPoints());
    rig.tick(1500, false, false);
    UiMsg jog = ui_msg(UiKind::JOG, true);
    rig.tick(1500, false, false, &jog);
    assert_state(ArmState::PRECHECK, rig.out);
    TEST_ASSERT_FALSE(rig.out.warn_on);  // PRECHECK の間は頼まない
    rig.tick(1500, false, false, &jog);
    assert_state(ArmState::MOVING, rig.out);  // PRECHECK を通った最初の MOVING の周期
    TEST_ASSERT_TRUE(rig.out.warn_on);
    TEST_ASSERT_FALSE(rig.out.warn_preroll);
    TEST_ASSERT_TRUE(near(rig.out.duty, rig.cfg.jog_duty_raise, 0.001));
    TEST_ASSERT_TRUE(near(rig.out.duty, 0.25, 0.001));
  }
}

void test_warn_preroll_no_stall_and_stall_after() {
  // 待ち（2 秒）は STALL の窓（1.5 秒）より長い。角度が変わらなくても待ちの間は止まらない
  Rig rig;
  rig.settle(50.0);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(50.0), false, false, &go);  // PRECHECK
  rig.tick(adc_for_angle(50.0), false, false);        // MOVING（待ちの始点）
  const uint32_t t0 = rig.t;
  ArmOutput o;
  for (int i = 0; i < 600 && o.state != ArmState::FAULT; ++i) {
    o = rig.tick(adc_for_angle(50.0), false, false);
  }
  assert_state(ArmState::FAULT, o);
  assert_reason(FaultReason::STALL, o);
  // STALL は待ちが明けて（t0+2000）窓（1500）を過ぎてから。待ちの始めから数えない
  TEST_ASSERT_TRUE(rig.t - t0 > 2000 + 1500);
}

void test_warn_preroll_timeout_counts_from_preroll_end() {
  Rig rig;
  rig.cfg.move_timeout_ms = 500;  // 短くして境界を見る（stall_window 1500 より短い）
  rig.settle(90.0);
  UiMsg go = ui_msg(UiKind::GOTO, false);
  rig.tick(adc_for_angle(90.0), false, false, &go);
  const uint32_t t0 = rig.t;
  uint32_t preroll_end_t = 0;
  ArmOutput o;
  double deg = 90.0;
  for (int i = 0; i < 400; ++i) {
    deg -= 0.005;  // 少しずつ下げる（目標 30° には届かない）
    o = rig.tick(adc_for_angle(deg), false, false);
    if (preroll_end_t == 0 && !o.warn_preroll && o.state == ArmState::MOVING) {
      preroll_end_t = rig.t;
    }
    if (o.state == ArmState::FAULT) {
      break;
    }
  }
  assert_state(ArmState::FAULT, o);
  assert_reason(FaultReason::TIMEOUT, o);
  TEST_ASSERT_EQUAL_UINT32(2000, preroll_end_t - t0);
  // TIMEOUT は待ちが明けてから 500 ms。goto の時刻から数えれば 2500 になる
  TEST_ASSERT_TRUE(rig.t - preroll_end_t > 500);
  TEST_ASSERT_TRUE(rig.t - preroll_end_t < 600);
  TEST_ASSERT_TRUE(rig.t - t0 > 2400);
}

void test_warn_preroll_stop_handoff_estop_lift_link() {
  // stop: 動き出さない
  {
    Rig rig;
    rig.settle(90.0);
    UiMsg go = ui_msg(UiKind::GOTO, false);
    rig.tick(adc_for_angle(90.0), false, false, &go);
    TEST_ASSERT_TRUE(rig.out.warn_preroll);
    UiMsg stop = ui_msg(UiKind::STOP);
    rig.tick(adc_for_angle(90.0), false, false, &stop);
    assert_state(ArmState::IDLE, rig.out);
    TEST_ASSERT_FALSE(rig.out.warn_on);
    for (int i = 0; i < 250; ++i) rig.tick(adc_for_angle(90.0), false, false);
    assert_state(ArmState::IDLE, rig.out);
    TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  }
  // 手を離した（hold が途切れた）: 動き出さない
  {
    Rig rig;
    rig.settle(90.0);
    UiMsg hold = ui_msg(UiKind::HOLD, false);
    rig.tick(adc_for_angle(90.0), false, false, &hold);
    TEST_ASSERT_TRUE(rig.out.warn_preroll);
    ArmOutput o;
    for (int i = 0; i < 100; ++i) {
      o = rig.tick(adc_for_angle(90.0), false, false);  // ping だけ。hold は送らない
    }
    assert_state(ArmState::IDLE, o);
    TEST_ASSERT_FALSE(o.warn_on);
    TEST_ASSERT_TRUE(near(o.duty, 0.0, 0.001));
  }
  // estop: FAULT（ESTOP）で動き出さない
  {
    Rig rig;
    rig.settle(30.0, true);
    UiMsg go = ui_msg(UiKind::GOTO, true);
    rig.tick(adc_for_angle(30.0), true, false, &go);
    rig.tick(adc_for_angle(30.0), false, false);  // MOVING（待ち）
    TEST_ASSERT_TRUE(rig.out.warn_preroll);
    UiMsg es = ui_msg(UiKind::ESTOP);
    rig.tick(adc_for_angle(30.0), false, false, &es);
    assert_state(ArmState::ESTOP, rig.out);
    TEST_ASSERT_FALSE(rig.out.warn_on);
    TEST_ASSERT_TRUE(near(rig.out.duty, 0.0, 0.001));
  }
  // LIFT_LINK（起こす向き。待ちの間も効く）: 動き出さない
  {
    Rig rig;
    rig.settle(30.0, true);
    UiMsg go = ui_msg(UiKind::GOTO, true);
    rig.tick(adc_for_angle(30.0), true, false, &go);
    rig.tick(adc_for_angle(30.0), false, false);  // MOVING（待ち）
    TEST_ASSERT_TRUE(rig.out.warn_preroll);
    rig.lift_link = ArmTri::NO;
    rig.tick(adc_for_angle(30.0), false, false);
    assert_state(ArmState::FAULT, rig.out);
    assert_reason(FaultReason::LIFT_LINK, rig.out);
    TEST_ASSERT_FALSE(rig.out.warn_on);
  }
  // SW_MISMATCH と ANGLE_RANGE も待ちの間に効く
  {
    Rig rig;
    rig.settle(90.0);
    UiMsg go = ui_msg(UiKind::GOTO, false);
    rig.tick(adc_for_angle(90.0), false, false, &go);
    rig.tick(adc_for_angle(90.0), true, false);  // 格納スイッチが押されたまま角度が上
    assert_state(ArmState::FAULT, rig.out);
    assert_reason(FaultReason::SW_MISMATCH, rig.out);
  }
  {
    Rig rig;
    rig.settle(90.0);
    UiMsg go = ui_msg(UiKind::GOTO, false);
    rig.tick(adc_for_angle(90.0), false, false, &go);
    rig.tick(4056, false, false);  // 生の値がレールの外
    assert_state(ArmState::FAULT, rig.out);
    assert_reason(FaultReason::ANGLE_RANGE, rig.out);
  }
}

void test_warn_rehold_does_not_wait() {
  Rig rig;
  rig.settle(30.0, true);
  UiMsg go = ui_msg(UiKind::GOTO, true);
  rig.tick(adc_for_angle(30.0), true, false, &go);
  double deg = 30.0;
  ArmOutput o;
  for (int i = 0; i < 400 && o.state != ArmState::HOLD; ++i) {
    deg = std::min(90.0, deg + 0.5);
    o = rig.tick(adc_for_angle(deg), false, false);
  }
  assert_state(ArmState::HOLD, o);
  TEST_ASSERT_FALSE(o.warn_on);  // HOLD では頼まない
  // ずれを戻すときは待たない（次の周期ですぐデューティが出る。鳴らすだけ）
  // 角度の読み（中央値＋EMA）がずれを捉えた周期に MOVING へ戻る。2 秒の待ちは入らない
  for (int i = 0; i < 20 && rig.out.state == ArmState::HOLD; ++i) {
    rig.tick(adc_for_angle(80.0), false, false);
  }
  assert_state(ArmState::MOVING, rig.out);
  TEST_ASSERT_TRUE(rig.out.warn_on);
  TEST_ASSERT_FALSE(rig.out.warn_preroll);
  rig.tick(adc_for_angle(80.0), false, false);
  TEST_ASSERT_TRUE(rig.out.duty > 0.0);
  TEST_ASSERT_FALSE(rig.out.warn_preroll);
}

void test_warn_link_frames_and_seq() {
  ArmConfig cfg;
  WarnLink link(cfg);
  char buf[128];
  // 立ち上がりで即 1 回目。以後は 100 ms ごと。seq は送るたびに増える
  size_t n = link.update(true, 0, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"src\":\"arm\""));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"on\":true"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"seq\":0"));
  TEST_ASSERT_EQUAL_UINT32(0, link.update(true, 50, buf, sizeof(buf)));
  n = link.update(true, 100, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"seq\":1"));
  n = link.update(true, 200, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"seq\":2"));
  // 下りたら on:false を 3 回で終わる
  n = link.update(false, 250, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"on\":false"));
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"seq\":3"));
  TEST_ASSERT_EQUAL_UINT32(0, link.update(false, 300, buf, sizeof(buf)));
  n = link.update(false, 350, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"seq\":4"));
  n = link.update(false, 450, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(buf, "\"seq\":5"));
  TEST_ASSERT_EQUAL_UINT32(0, link.update(false, 550, buf, sizeof(buf)));
  TEST_ASSERT_EQUAL_UINT32(0, link.update(false, 10000, buf, sizeof(buf)));
}

void test_warn_link_reply_audible_and_reason() {
  ArmConfig cfg;
  WarnLink link(cfg);
  char buf[128];
  link.update(true, 0, buf, sizeof(buf));
  TEST_ASSERT_FALSE(link.audible(0));
  TEST_ASSERT_EQUAL_STRING("no_reply", link.reason(0).c_str());
  // 壊れた返事と src 違いは捨てる
  TEST_ASSERT_FALSE(link.on_reply_json("{broken", 10));
  TEST_ASSERT_FALSE(link.on_reply_json(
      "{\"src\":\"lift\",\"seq\":1,\"playing\":true,\"cue\":\"lift\",\"reason\":\"\"}", 20));
  TEST_ASSERT_FALSE(link.audible(20));
  TEST_ASSERT_EQUAL_STRING("no_reply", link.reason(20).c_str());
  // playing:true の返事で鳴っている（600 ms 以内。境界ちょうどはまだ鳴っている）
  TEST_ASSERT_TRUE(link.on_reply_json(
      "{\"src\":\"arm\",\"seq\":1,\"playing\":true,\"cue\":\"arm\",\"reason\":\"\"}", 100));
  TEST_ASSERT_TRUE(link.audible(100));
  TEST_ASSERT_TRUE(link.audible(700));
  TEST_ASSERT_EQUAL_STRING("", link.reason(700).c_str());
  TEST_ASSERT_FALSE(link.audible(710));
  TEST_ASSERT_EQUAL_STRING("no_reply", link.reason(710).c_str());
  // playing:false のときは返事の reason を残す
  TEST_ASSERT_TRUE(link.on_reply_json(
      "{\"src\":\"arm\",\"seq\":2,\"playing\":false,\"cue\":\"none\",\"reason\":\"muted\"}", 1000));
  TEST_ASSERT_FALSE(link.audible(1000));
  TEST_ASSERT_EQUAL_STRING("muted", link.reason(1000).c_str());
  TEST_ASSERT_EQUAL_STRING("muted", link.reason(1600).c_str());
  TEST_ASSERT_EQUAL_STRING("no_reply", link.reason(1610).c_str());
  // 頼んでいない間は audible でない
  link.update(false, 2000, buf, sizeof(buf));
  TEST_ASSERT_FALSE(link.audible(2000));
}

void test_encode_ui_state_includes_warn() {
  UiState st;
  st.state = "MOVING";
  st.warn_on = true;
  st.warn_preroll = true;
  st.warn_audible = false;
  st.warn_reason = "no_reply";
  char buf[1024];
  size_t n = encode_ui_state(st, buf, sizeof(buf));
  TEST_ASSERT_TRUE(n > 0);
  buf[n] = '\0';
  TEST_ASSERT_NOT_NULL(std::strstr(
      buf, "\"warn\":{\"on\":true,\"preroll\":true,\"audible\":false,\"reason\":\"no_reply\"}"));
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_config_defaults_match_config_h);
  RUN_TEST(test_drum_deadband_is_zero);
  RUN_TEST(test_drum_slows_near_target_and_caps_at_max);
  RUN_TEST(test_drum_ramp_limits_rise_but_not_fall);
  RUN_TEST(test_drum_switch_ahead_is_zero_and_stow_creep);
  RUN_TEST(test_drum_direction_caps_raise_and_lower);
  RUN_TEST(test_drum_lower_slows_from_30_to_min_020);
  RUN_TEST(test_drum_direction_never_exceeds_duty_max);
  RUN_TEST(test_jog_both_directions_immediate_jog_duty);
  RUN_TEST(test_jog_stall_both_directions);
  RUN_TEST(test_goto_deploy_reaches_and_holds);
  RUN_TEST(test_goto_stow_stops_at_stow_switch);
  RUN_TEST(test_precheck_waits_for_lift_state);
  RUN_TEST(test_precheck_no_state_does_not_move_and_times_out);
  RUN_TEST(test_precheck_link_false_does_not_move);
  RUN_TEST(test_stow_direction_ignores_lift_link);
  RUN_TEST(test_angle_range_on_raw_rail_boundary);
  RUN_TEST(test_angle_range_on_angle_outside);
  RUN_TEST(test_limit_deploy_when_raising);
  RUN_TEST(test_estop_latches_until_clear_with_seq);
  RUN_TEST(test_stall_boundary);
  RUN_TEST(test_timeout_boundary);
  RUN_TEST(test_sw_mismatch_boundary);
  RUN_TEST(test_lift_link_when_raising_boundary);
  RUN_TEST(test_lift_link_on_stale_state_boundary);
  RUN_TEST(test_fault_latches_duty_zero_until_clear);
  RUN_TEST(test_ping_loss_stops_goto_to_idle);
  RUN_TEST(test_hold_loss_stops_to_idle);
  RUN_TEST(test_ping_loss_stops_hold_too);
  RUN_TEST(test_uncalibrated_goto_does_not_move_but_jog_does);
  RUN_TEST(test_cal_requires_stow_switch_for_stow_point);
  RUN_TEST(test_cal_stow_point_without_switch_when_stow_sw_off);
  RUN_TEST(test_lift_out_three_values);
  RUN_TEST(test_decode_ui_kinds);
  RUN_TEST(test_decode_lift_state_arm);
  RUN_TEST(test_decode_pc_kinds_and_measure_range);
  RUN_TEST(test_decode_lift_state_full);
  RUN_TEST(test_decode_lift_frame_accepts_long_state);
  RUN_TEST(test_encode_lift_commands);
  RUN_TEST(test_encode_ui_state_includes_pc_and_meas);
  RUN_TEST(test_encode_hello_and_arm);
  RUN_TEST(test_encode_ui_state);
  RUN_TEST(test_encode_ui_state_lift_height);
  RUN_TEST(test_encode_ui_state_longest_fits);
  RUN_TEST(test_angle_median_rejects_spike);
  RUN_TEST(test_cal_two_points_line);
  RUN_TEST(test_check_faults_priority_order);
  RUN_TEST(test_stow_arrives_when_switch_presses_below_stow_angle);
  RUN_TEST(test_stow_first_cycle_duty_within_ramp);
  RUN_TEST(test_raise_first_cycle_duty_within_ramp_from_hold);
  RUN_TEST(test_drum_ramp_both_directions_and_zero_crossing);
  RUN_TEST(test_raise_from_mid_position_needs_lift_out_yes);
  RUN_TEST(test_jog_raise_from_mid_position_needs_precheck);
  RUN_TEST(test_lift_out_nul_while_raising_is_lift_link);
  RUN_TEST(test_equip_bits_roundtrip_ignores_unknown);
  RUN_TEST(test_equip_output_fields_reflect_config);
  RUN_TEST(test_stow_sw_off_mismatch_does_not_fault);
  RUN_TEST(test_stow_sw_off_below_stow_angle_no_sw_mismatch);
  RUN_TEST(test_stow_sw_on_below_stow_angle_sw_mismatch);
  RUN_TEST(test_deploy_sw_off_deploy_sw_pressed_no_sw_mismatch);
  RUN_TEST(test_deploy_sw_on_deploy_sw_pressed_sw_mismatch);
  RUN_TEST(test_stow_sw_off_stow_stops_by_angle);
  RUN_TEST(test_equip_restored_turns_switch_guards_back_on);
  RUN_TEST(test_deploy_sw_off_over_raise_boundary);
  RUN_TEST(test_deploy_sw_restored_by_equip_on);
  RUN_TEST(test_equip_rejected_in_precheck_and_moving);
  RUN_TEST(test_equip_accepted_in_fault_does_not_clear);
  RUN_TEST(test_equip_decode_requires_all_five);
  RUN_TEST(test_encode_ui_state_includes_equip);
  RUN_TEST(test_tip_coils_adjacent_differ_by_one);
  RUN_TEST(test_decode_tip);
  RUN_TEST(test_tip_moves_only_while_held_hold_timeout_boundary);
  RUN_TEST(test_tip_stays_while_held_and_ping_alive);
  RUN_TEST(test_tip_stops_when_ping_lost_boundary);
  RUN_TEST(test_tip_stop_message_stops);
  RUN_TEST(test_tip_contact_blocks_down_not_up);
  RUN_TEST(test_tip_contact_off_ignores_contact);
  RUN_TEST(test_tip_drive_off_does_not_move);
  RUN_TEST(test_tip_estop_does_not_move);
  RUN_TEST(test_tip_fault_moves_up_only);
  RUN_TEST(test_tip_does_not_move_while_drum_moving);
  RUN_TEST(test_tip_moving_rejects_drum_goto_hold_jog);
  RUN_TEST(test_tip_moving_still_accepts_stop_and_estop);
  RUN_TEST(test_tip_moving_rejects_equip);
  RUN_TEST(test_tip_moving_rejects_equip_in_fault);
  RUN_TEST(test_tip_steps_count_while_moving);
  RUN_TEST(test_encode_ui_state_includes_tip);
  RUN_TEST(test_pc_hello_before_discard_and_pc_link);
  RUN_TEST(test_stowed_two_forms_and_deployed_and_meas_ready);
  RUN_TEST(test_pc_goto_moves_with_pc_ping_only);
  RUN_TEST(test_pc_link_boundary);
  RUN_TEST(test_measure_rejected_conditions);
  RUN_TEST(test_measure_lower_confirm_boundary);
  RUN_TEST(test_measure_lower_range_reset_and_none_keeps_lowering);
  RUN_TEST(test_measure_lower_max_not_reached_and_boundary);
  RUN_TEST(test_measure_contact_saved_tip_up_done);
  RUN_TEST(test_measure_no_contact_at_tip_max);
  RUN_TEST(test_measure_raise_back_goto_fault);
  RUN_TEST(test_measure_abort_pc_stop);
  RUN_TEST(test_measure_abort_ui_stop);
  RUN_TEST(test_measure_abort_estop);
  RUN_TEST(test_measure_abort_arm_fault);
  RUN_TEST(test_measure_abort_pc_link);
  RUN_TEST(test_measure_abort_lift_state_stale);
  RUN_TEST(test_measure_abort_owner_lost);
  RUN_TEST(test_measure_rejects_drum_equip_tip_during);
  RUN_TEST(test_measure_hve_like_fake_full_flow);
  RUN_TEST(test_measure_contact_owner_null_continues);
  RUN_TEST(test_measure_contact_owner_other_aborts);
  RUN_TEST(test_measure_lower_owner_other_aborts);
  RUN_TEST(test_measure_two_flows_in_a_row);
  RUN_TEST(test_measure_id_in_state_accepted_and_rejected);
  RUN_TEST(test_measure_tip_clear_flow);
  RUN_TEST(test_measure_tip_clear_stop_mid_contact_then_manual_up);
  RUN_TEST(test_waiver_meas_touch_false_no_tip_command);
  RUN_TEST(test_waiver_meas_touch_true_flow_touched);
  RUN_TEST(test_waiver_decode_stow_confirm_pc_only);
  RUN_TEST(test_waiver_stow_confirm_accept_outputs);
  RUN_TEST(test_waiver_stow_confirm_rejected_conditions);
  RUN_TEST(test_waiver_stow_confirm_cleared_by_each_condition);
  RUN_TEST(test_waiver_encode_ui_state_fields);
  RUN_TEST(test_gp2y0e03_basic);
  RUN_TEST(test_gp2y0e03_near_lower_boundary);
  RUN_TEST(test_gp2y0e03_upper_boundary);
  RUN_TEST(test_gp2y0e03_out_of_range_is_invalid);
  RUN_TEST(test_gp2y0e03_lo_upper_bits_discarded);
  RUN_TEST(test_gp2y0e03_shift_one);
  RUN_TEST(test_ota_allowed_truth_table);
  RUN_TEST(test_ota_production_order_idle_and_hold_are_allowed);
  RUN_TEST(test_ota_production_order_goto_precheck_and_moving_are_rejected);
  RUN_TEST(test_ota_production_order_hold_and_jog_are_rejected);
  RUN_TEST(test_ota_production_order_tip_and_measure_are_rejected);
  RUN_TEST(test_ota_production_order_fault_and_estop_are_allowed);
  RUN_TEST(test_gp2y0e03_shift_uses_lower_bits);
  RUN_TEST(test_warn_preroll_stow_two_seconds_then_moves);
  RUN_TEST(test_warn_preroll_hold_and_deploy_jog_no_wait);
  RUN_TEST(test_warn_preroll_no_stall_and_stall_after);
  RUN_TEST(test_warn_preroll_timeout_counts_from_preroll_end);
  RUN_TEST(test_warn_preroll_stop_handoff_estop_lift_link);
  RUN_TEST(test_warn_rehold_does_not_wait);
  RUN_TEST(test_warn_link_frames_and_seq);
  RUN_TEST(test_warn_link_reply_audible_and_reason);
  RUN_TEST(test_encode_ui_state_includes_warn);
  UNITY_END();
  return 0;
}
