#include "faults.h"

const char* fault_reason_name(FaultReason reason) {
  switch (reason) {
    case FaultReason::LIMIT_DEPLOY:
      return "LIMIT_DEPLOY";
    case FaultReason::ANGLE_RANGE:
      return "ANGLE_RANGE";
    case FaultReason::ESTOP:
      return "ESTOP";
    case FaultReason::STALL:
      return "STALL";
    case FaultReason::TIMEOUT:
      return "TIMEOUT";
    case FaultReason::SW_MISMATCH:
      return "SW_MISMATCH";
    case FaultReason::LIFT_LINK:
      return "LIFT_LINK";
    case FaultReason::UI_LINK:
      return "UI_LINK";
    case FaultReason::OVER_RAISE:
      return "OVER_RAISE";
    case FaultReason::NONE:
      break;
  }
  return "NONE";
}

FaultReason check_faults(const ArmConfig& cfg, const FaultInput& in) {
  // LIMIT_DEPLOY: 起こす向きの出力が出ているときに展開位置のスイッチが押された
  if (in.raising && in.deploy_sw_pressed) {
    return FaultReason::LIMIT_DEPLOY;
  }
  // ANGLE_RANGE: 生の値がレールの外、または角度が範囲の外
  if (in.adc_raw < cfg.adc_rail_lo || in.adc_raw > cfg.adc_rail_hi) {
    return FaultReason::ANGLE_RANGE;
  }
  if (in.angle_valid && (in.angle_deg < cfg.angle_min_deg || in.angle_deg > cfg.angle_max_deg)) {
    return FaultReason::ANGLE_RANGE;
  }
  // ESTOP
  if (in.estop) {
    return FaultReason::ESTOP;
  }
  // STALL
  if (in.stalled) {
    return FaultReason::STALL;
  }
  // TIMEOUT
  if (in.move_timeout) {
    return FaultReason::TIMEOUT;
  }
  // SW_MISMATCH: 角度が読めて基準合わせが済んでいるときだけ確かめる（§2）。
  // 付いていない機器の SW_MISMATCH は両方とも見ない（§11.3）
  if (in.calibrated && in.angle_valid) {
    if (in.stow_sw_equipped && in.stow_sw_pressed &&
        in.angle_deg > in.stow_angle_deg + cfg.sw_tol_deg) {
      return FaultReason::SW_MISMATCH;
    }
    if (in.deploy_sw_equipped && in.deploy_sw_pressed && in.angle_deg < 90.0 - cfg.sw_tol_deg) {
      return FaultReason::SW_MISMATCH;
    }
    if (in.stow_sw_equipped && !in.stow_sw_pressed &&
        in.angle_deg < in.stow_angle_deg - cfg.sw_tol_deg) {
      return FaultReason::SW_MISMATCH;
    }
  }
  // LIFT_LINK: 起こす向きに動いている間に昇降部の link が切れた・state が古い
  if (in.raising && in.lift_link_bad) {
    return FaultReason::LIFT_LINK;
  }
  return FaultReason::NONE;
}
