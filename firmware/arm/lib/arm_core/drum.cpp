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

  // 上限・最小・減速を始める誤差は向きで別（§3・§8）。起こす向きは
  // duty_max_raise・duty_min・slow_zone_deg、下ろす向き（格納と NORMAL で e<0）は
  // duty_max_lower・duty_min_lower・slow_zone_lower_deg。
  const bool lowering = stow || e < 0.0;
  const double dmax = lowering ? cfg.duty_max_lower : cfg.duty_max_raise;
  const double dmin = lowering ? cfg.duty_min_lower : cfg.duty_min;
  const double slow_zone = lowering ? cfg.slow_zone_lower_deg : cfg.slow_zone_deg;

  double desired = 0.0;
  if (stow) {
    // 格納では不感帯で止めない（§3）。stow_angle_deg + ARM_STOW_CREEP_DEG より下は
    // 角度によらず下向きに ARM_DUTY_MIN_LOWER で、スイッチが押されるまで下ろす。
    // 行き過ぎて角度が下がっても上へ戻さない（下がり過ぎは SW_MISMATCH が止める）。
    if (in.angle_deg < in.stow_angle_deg + cfg.stow_creep_deg) {
      desired = -dmin;
    } else {
      // 比例の値（上限への押しつけは最後にまとめて行う。§3 の 2. の「小さい方」と同じ）
      double mag = dmin + (dmax - dmin) * std::fabs(e) / slow_zone;
      desired = -mag;
    }
  } else {
    // 1. 不感帯で停止（到着）
    if (std::fabs(e) <= cfg.deadband_deg) {
      return 0.0;
    }
    // 2. 大きさ: 近づいたら比例で減速する値（上限への押しつけは最後にまとめて行う）
    double mag = dmin + (dmax - dmin) * std::fabs(e) / slow_zone;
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
  // 最後に上限を再び押しつける（ramp の足し算で越えないように）。
  // どの向きでも duty_max（0.50）を超えず、向きごとの上限も越えない（§3）。
  if (desired > dmax) {
    desired = dmax;
  }
  if (desired < -dmax) {
    desired = -dmax;
  }
  if (desired > cfg.duty_max) {
    desired = cfg.duty_max;
  }
  if (desired < -cfg.duty_max) {
    desired = -cfg.duty_max;
  }
  return desired;
}
