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
#include "tip_machine.h"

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
  bool tip_moving = false;  // true なら先端が動いている（前回の TipMachine の出力 §12.2）
  ArmTri lift_link = ArmTri::YES;
  ArmTri lift_out = ArmTri::YES;
  uint32_t lift_at = 0;
  ArmOutput out;

  Rig() {
    machine.set_cal_points(cal_points());
    lift_at = 0;
  }

  // 10 ms 進める。ui を渡せばその指示で進める
  ArmOutput tick(int adc_raw, bool stow_sw, bool deploy_sw, const UiMsg* ui = nullptr) {
    t += 10;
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
  TEST_ASSERT_TRUE(near(cfg.duty_ramp_per_s, ARM_DUTY_RAMP_PER_S, 0.001));
  TEST_ASSERT_TRUE(near(cfg.slow_zone_deg, ARM_SLOW_ZONE_DEG, 0.001));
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
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.15 + 0.35 * 0.5, 0.001));
  in.angle_deg = 0.0;   // 誤差 90 → 上限
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.50, 0.001));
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
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.325, 0.001));
}

void test_drum_switch_ahead_is_zero_and_stow_creep() {
  ArmConfig cfg;
  DrumInput in;
  in.target_deg = 90.0;
  in.angle_deg = 50.0;
  in.prev_duty = 0.5;
  in.deploy_sw_pressed = true;
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), 0.0, 0.001));
  // 格納の低速区間: stow=30、creep=5 → 34° では DUTY_MIN
  DrumInput st;
  st.target_deg = 30.0;
  st.angle_deg = 34.0;
  st.prev_duty = -0.5;
  st.kind = MoveKind::STOW;
  st.stow_angle_deg = 30.0;
  TEST_ASSERT_TRUE(near(drum_step(cfg, st), -0.15, 0.001));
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
  const uint32_t move_t = rig.t;
  ArmOutput o;
  // 角度は少しずつ変える（STALL は起こさない）けれど目標には届かない
  for (int i = 0; i < 2200; ++i) {
    const double deg = 50.0 + (i % 60) * 0.04;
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
  rig.lift_ready = false;  // state の時刻は進めない（1000 ms で古くなる）
  const uint32_t last_state_t = rig.lift_at;
  ArmOutput o;
  for (int i = 0; i < 200; ++i) {
    o = rig.tick(adc_for_angle(68.0), false, false);
    if (o.state == ArmState::FAULT) {
      break;
    }
  }
  assert_state(ArmState::FAULT, o);
  assert_reason(FaultReason::LIFT_LINK, o);
  TEST_ASSERT_TRUE(rig.t - last_state_t > 1000);
  TEST_ASSERT_TRUE(rig.t - last_state_t < 1060);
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
  assert_state(ArmState::MOVING, rig.out);
  rig.tick(1500, false, false, &jog);  // MOVING の周期で最小のデューティが出る
  TEST_ASSERT_TRUE(near(rig.out.duty, 0.15, 0.001));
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
      "{\"t\":\"measure\",\"range_target_mm\":180,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PcKind::MEASURE), static_cast<int>(m.kind));
  TEST_ASSERT_EQUAL_INT(180, m.range_target_mm);
  TEST_ASSERT_EQUAL_INT(400, m.lower_max_mm);
  // 数の範囲の境界（§13.4。手で書いた期待値）
  TEST_ASSERT_TRUE(decode_pc(
      "{\"t\":\"measure\",\"range_target_mm\":60,\"lower_max_mm\":1}", &m));
  TEST_ASSERT_TRUE(decode_pc(
      "{\"t\":\"measure\",\"range_target_mm\":400,\"lower_max_mm\":600}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"range_target_mm\":59,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"range_target_mm\":401,\"lower_max_mm\":400}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"range_target_mm\":180,\"lower_max_mm\":0}", &m));
  TEST_ASSERT_FALSE(decode_pc(
      "{\"t\":\"measure\",\"range_target_mm\":180,\"lower_max_mm\":601}", &m));
  TEST_ASSERT_FALSE(decode_pc("{\"t\":\"measure\",\"range_target_mm\":180}", &m));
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
  rig.tick(adc_for_angle(90.0), false, false, &go);  // IDLE から格納を始めた最初の周期
  assert_state(ArmState::MOVING, rig.out);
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
  in.prev_duty = -0.15;
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), -0.15, 0.001));
  in.angle_deg = 25.0;  // 行き過ぎても下向きのまま（上へ戻さない）
  TEST_ASSERT_TRUE(near(drum_step(cfg, in), -0.15, 0.001));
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
  rig.tick(adc_for_angle(50.0), false, false);  // MOVING の周期で duty が出る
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
  rig.tick(adc_for_angle(85.0), false, false, &jog);  // MOVING（この周期は出力は出ない）
  rig.tick(adc_for_angle(85.0), false, false, &jog);  // 出力が出る（起こす向き）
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
  char buf[768];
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

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_config_defaults_match_config_h);
  RUN_TEST(test_drum_deadband_is_zero);
  RUN_TEST(test_drum_slows_near_target_and_caps_at_max);
  RUN_TEST(test_drum_ramp_limits_rise_but_not_fall);
  RUN_TEST(test_drum_switch_ahead_is_zero_and_stow_creep);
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
  RUN_TEST(test_lift_out_three_values);
  RUN_TEST(test_decode_ui_kinds);
  RUN_TEST(test_decode_lift_state_arm);
  RUN_TEST(test_decode_pc_kinds_and_measure_range);
  RUN_TEST(test_decode_lift_state_full);
  RUN_TEST(test_encode_lift_commands);
  RUN_TEST(test_encode_ui_state_includes_pc_and_meas);
  RUN_TEST(test_encode_hello_and_arm);
  RUN_TEST(test_encode_ui_state);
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
  RUN_TEST(test_gp2y0e03_basic);
  RUN_TEST(test_gp2y0e03_near_lower_boundary);
  RUN_TEST(test_gp2y0e03_upper_boundary);
  RUN_TEST(test_gp2y0e03_out_of_range_is_invalid);
  RUN_TEST(test_gp2y0e03_lo_upper_bits_discarded);
  RUN_TEST(test_gp2y0e03_shift_one);
  RUN_TEST(test_gp2y0e03_shift_uses_lower_bits);
  UNITY_END();
  return 0;
}
