#include "drum.h"

#include <algorithm>
#include <cmath>

double drum_step(const ArmConfig& cfg, const DrumInput& in) {
  const bool stow = (in.kind == MoveKind::STOW);
  const double e = in.target_deg - in.angle_deg;

  // 向きの先のスイッチ（§4 の止める条件にもなる）
  if (stow) {
    if (in.stow_sw_pressed) {
      return 0.0;  // 格納位置のスイッチが押された（到着）
    }
  } else {
    if (e > 0.0 && in.deploy_sw_pressed) {
      return 0.0;
    }
    if (e < 0.0 && in.stow_sw_pressed) {
      return 0.0;
    }
  }

  double desired = 0.0;
  if (stow) {
    // 格納では不感帯で止めない（§3）。stow_angle_deg + ARM_STOW_CREEP_DEG より下は
    // 角度によらず下向きに ARM_DUTY_MIN で、スイッチが押されるまで下ろす。
    // 行き過ぎて角度が下がっても上へ戻さない（下がり過ぎは SW_MISMATCH が止める）。
    if (in.angle_deg < in.stow_angle_deg + cfg.stow_creep_deg) {
      desired = -cfg.duty_min;
    } else {
      double mag = cfg.duty_min + (cfg.duty_max - cfg.duty_min) * std::fabs(e) / cfg.slow_zone_deg;
      mag = std::min(mag, cfg.duty_max);
      desired = -mag;
    }
  } else {
    // 1. 不感帯で停止（到着）
    if (std::fabs(e) <= cfg.deadband_deg) {
      return 0.0;
    }
    // 2. 大きさ: 上限と、近づいたら比例で減速する値の小さい方
    double mag = cfg.duty_min + (cfg.duty_max - cfg.duty_min) * std::fabs(e) / cfg.slow_zone_deg;
    mag = std::min(mag, cfg.duty_max);
    desired = (e > 0.0 ? mag : -mag);
  }

  // 3. 加速の上限は向きによらず効く（§3）。向きが変わるときは一度 0 を通す。
  if (desired != 0.0 && in.prev_duty != 0.0 && ((desired > 0.0) != (in.prev_duty > 0.0))) {
    return 0.0;
  }
  // 大きさを増やす場合だけ ramp で抑える（減らすのは即時）。前回 0 のときも効く。
  const double max_rise = cfg.duty_ramp_per_s * in.dt_s;
  if (std::fabs(desired) > std::fabs(in.prev_duty)) {
    const double limit = std::fabs(in.prev_duty) + max_rise;
    if (limit < std::fabs(desired)) {
      desired = (desired > 0.0 ? limit : -limit);
    }
  }
  // 最後に上限を再び押しつける（ramp の足し算で越えないように）
  if (desired > cfg.duty_max) {
    desired = cfg.duty_max;
  }
  if (desired < -cfg.duty_max) {
    desired = -cfg.duty_max;
  }
  return desired;
}
