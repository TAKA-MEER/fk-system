// 角度の読みと基準合わせ（DetailedDesign-arm.md §2）。Arduino.h は include しない。
#pragma once

#include <cstdint>

#include "arm_config.h"

// 生の ADC 値 5 回の中央値 → 指数移動平均（§2）。
// 生の値がレールの外のときは角度の検知の故障として valid=false。
class AngleReader {
 public:
  explicit AngleReader(const ArmConfig& cfg) : cfg_(cfg) {}

  // 1 周期ぶんの生の値を入れる。valid() が真のとき filtered_raw() が角度への変換に使える。
  void push(int adc_raw);
  bool valid() const { return valid_; }
  double filtered_raw() const { return ema_; }  // 中央値→EMA した生の値（ADC  Counts）
  int median_raw() const { return median_; }
  bool has_sample() const { return count_ > 0; }

 private:
  const ArmConfig& cfg_;
  int samples_[5] = {};
  int count_ = 0;
  int median_ = 0;
  double ema_ = 0.0;
  bool valid_ = false;
};

// 基準合わせ（§2）。格納位置の点と水平の点の生の値、格納位置の角度（人が測って画面で入れる）。
struct CalPoints {
  bool has_stow = false;
  bool has_level = false;
  int stow_adc = 0;
  int level_adc = 0;
  double stow_angle_deg = 30.0;  // 仮。人が測って画面で入れる
};

// 2 点で直線にする（§2）。済んでいない（点が無い・差が ARM_CAL_MIN_SPAN 未満）ときは false。
bool cal_angle(const CalPoints& cal, const ArmConfig& cfg, int adc_raw, double* out_deg);
bool cal_done(const CalPoints& cal, const ArmConfig& cfg);
