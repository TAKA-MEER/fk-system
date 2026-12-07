// ファームのネットワーク経由の更新（ArduinoOTA）を受け付けるか
// （DetailedDesign-arm.md §15.2）。Arduino.h は include しない。
// main.cpp は制御の周期のあと、直前の周期の出力でこの判定が真のときだけ
// ArduinoOTA.handle() を呼ぶ。呼ばなければ招待に答えないので、
// PC 側は "No response from the ESP" で失敗する（＝断る）。
#pragma once

#include "arm_machine.h"  // ArmOutput・ArmState
#include "tip_machine.h"  // TipOutput

// 次のすべてが成り立つときだけ更新してよい:
//  1. 腕の状態が PRECHECK・MOVING でない（BOOT・IDLE・HOLD・FAULT・ESTOP は可）
//  2. ドラムの出力が 0（HOLD でずれを戻している最中は断る）
//  3. 先端が動いていない
//  4. 測定の流れの途中でない
bool ota_allowed(const ArmOutput& arm, const TipOutput& tip, bool measure_active);
