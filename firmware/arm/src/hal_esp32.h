// アームの制御器の実物側（DetailedDesign-arm.md §1・§7）。
// ハードウェアに触る操作（LEDC・ADC・スイッチ・NVS）だけをここに置く。
// 判定は lib/arm_core の ArmMachine だけが行い、ここでは読んで渡すだけ。
#pragma once

#include <Arduino.h>

#include "angle.h"     // CalPoints（NVS の保存・読み出し用）
#include "arm_equip.h"  // ArmEquip（付いている機器の構成 §11）

class ArmEsp32Hal {
 public:
  // ピンを整えて起動する。起動時は PWM を 0 にしてから DIR を出力にする（§1）。
  void begin();

  // 腕の角度の生の ADC 値（ADC1・11 dB）を読む
  int read_adc_raw();

  // 2 つのスイッチ（内部プルアップ。NC の読みは ARM_SW_ACTIVE_OPEN で切り替える）
  bool stow_sw_pressed();
  bool deploy_sw_pressed();

  // 符号つきデューティをモータへ出す（正で起こす）。判定の結果をそのまま出さないこと
  void motor_set(double duty);

  // 基準合わせの点（NVS への保存・起動時の読み込み）
  bool load_cal_points(CalPoints* out);
  bool save_cal_points(const CalPoints& cal);

  // 付いている機器の構成（NVS の鍵 equip。無い・読めないときは false を返し、
  // 呼び出し側が全部オンにする §11.1）
  bool load_equip(ArmEquip* out);
  bool save_equip(const ArmEquip& equip);
};
