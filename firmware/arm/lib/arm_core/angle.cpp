#include "angle.h"

#include <algorithm>

void AngleReader::push(int adc_raw) {
  // 直近 5 回を保持する
  for (int i = 0; i < 4; ++i) {
    samples_[i] = samples_[i + 1];
  }
  samples_[4] = adc_raw;
  if (count_ < 5) {
    ++count_;
  }
  int sorted[5];
  for (int i = 0; i < count_; ++i) {
    sorted[i] = samples_[5 - count_ + i];
  }
  std::sort(sorted, sorted + count_);
  median_ = sorted[count_ / 2];
  if (adc_raw < cfg_.adc_rail_lo || adc_raw > cfg_.adc_rail_hi) {
    valid_ = false;
    return;
  }
  // 中央値への EMA（最初の標本で初期化する）
  if (count_ == 1) {
    ema_ = static_cast<double>(median_);
  } else {
    ema_ += cfg_.angle_ema * (static_cast<double>(median_) - ema_);
  }
  valid_ = true;
}

bool cal_done(const CalPoints& cal, const ArmConfig& cfg) {
  if (!cal.has_stow || !cal.has_level) {
    return false;
  }
  int span = cal.level_adc - cal.stow_adc;
  if (span < 0) {
    span = -span;
  }
  return span >= cfg.cal_min_span;
}

bool cal_angle(const CalPoints& cal, const ArmConfig& cfg, int adc_raw, double* out_deg) {
  if (!cal_done(cal, cfg)) {
    return false;
  }
  const double span = static_cast<double>(cal.level_adc - cal.stow_adc);
  *out_deg = cal.stow_angle_deg +
             (static_cast<double>(adc_raw - cal.stow_adc) * (90.0 - cal.stow_angle_deg)) / span;
  return true;
}
