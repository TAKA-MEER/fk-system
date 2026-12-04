#include "drum.h"

#include <algorithm>
#include <cmath>

double drum_step(const ArmConfig& cfg, const DrumInput& in) {
  const double e = in.target_deg - in.angle_deg;
  // 1. 不感帯で停止（到着）
  if (std::fabs(e) <= cfg.deadband_deg) {
    return 0.0;
  }
  // 4. 向きの先のスイッチ（§4 の止める条件にもなる）
  if (e > 0.0 && in.deploy_sw_pressed) {
    return 0.0;
  }
  if (e < 0.0 && in.stow_sw_pressed) {
    return 0.0;
  }
  // 2. 大きさ: 上限と、近づいたら比例で減速する値の小さい方
  double mag = cfg.duty_min + (cfg.duty_max - cfg.duty_min) * std::fabs(e) / cfg.slow_zone_deg;
  mag = std::min(mag, cfg.duty_max);
  // 格納の最後の低速区間（§3）
  if (in.kind == MoveKind::STOW && in.angle_deg < in.stow_angle_deg + cfg.stow_creep_deg) {
    mag = std::min(mag, cfg.duty_min);
  }
  double desired = (e > 0.0 ? mag : -mag);
  // 3. 加速の上限（大きさを増やす場合だけ ramp で抑える。減らすのは即時）
  const double max_rise = cfg.duty_ramp_per_s * in.dt_s;
  if (std::fabs(desired) > std::fabs(in.prev_duty) &&
      ((in.prev_duty >= 0.0) == (desired >= 0.0))) {
    const double limit = std::fabs(in.prev_duty) + max_rise;
    const double capped = (desired >= 0.0 ? limit : -limit);
    if (std::fabs(capped) < std::fabs(desired)) {
      desired = capped;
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
