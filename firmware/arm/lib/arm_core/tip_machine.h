// 先端（上下・接触・距離計）の手動操作の判定（DetailedDesign-arm.md §12.2）。
// Arduino.h は include しない。機器名は知らない（FD-6）。
// step() が制御の周期で呼ばれる 1 つの入口。ArmMachine::step() のあとに呼ぶ
// （本番と同じ順。main.cpp）。出力は向き（-1／0／+1）と数えた歩数。
#pragma once

#include <cstdint>

#include "arm_codec.h"  // UiMsg・UiKind
#include "arm_config.h"
#include "arm_equip.h"  // ArmEquip（付いている機器の切り替え §11）
#include "arm_machine.h"  // ArmState（腕の状態。ドラムとの排他に使う）

struct TipInput {
  uint32_t now_ms = 0;
  UiMsg ui;                       // 画面の指示（無いときは UiKind::NONE。ArmMachine と同じもの）
  bool contact_pressed = false;   // 先端の接触のスイッチが押されている（§12.1。オフのときは見ない）
  ArmEquip equip;                 // 付いている機器（§11.1）
  ArmState arm_state = ArmState::BOOT;  // 腕の状態（ArmMachine の出力）
  double drum_duty = 0.0;               // ドラムの出力（ArmMachine の出力。0 でない間は先端は動かない）
  bool measure_active = false;          // 測定の流れの間か（前回の MeasureMachine の出力。§13.2。
                                        // 画面からの寸動は受けず、measure_dir で動く）
  int measure_dir = 0;                  // 測定の流れが指示した先端の向き（+1=下げる、-1=上げる、0=止める）
  int steps_elapsed = 0;  // HAL のタイマが進めた歩数（前回の step() から今まで。符号つき）
};

struct TipOutput {
  int dir = 0;           // 向き。+1=下げる、-1=上げる、0=止まっている（§12.1 の仮）
  int steps = 0;         // 起動したときを 0 として数えた歩数（原点は無い。画面に出すだけ §12.2）
  bool contact = false;  // 接触のスイッチが押されている（tip_contact オフなら false）
  bool moving = false;   // 動いているか
};

// 励磁の順（ハーフステップ 8 相。§12.2）。位相 0〜7 を返し、0〜3 の bit が
// 4 本のコイル（IN1〜IN4）の High／Low。隣の相とは 1 本ずつ違う。
uint8_t tip_coils(int phase);

class TipMachine {
 public:
  explicit TipMachine(const ArmConfig& cfg) : cfg_(cfg) {}

  // 制御の周期で呼ばれる 1 つの入口（ArmMachine::step() のあと）
  TipOutput step(const TipInput& in);

 private:
  const ArmConfig& cfg_;
  int requested_dir_ = 0;  // 画面から来た向き（押している間だけ来る §12.2）
  uint32_t last_tip_ms_ = 0;
  bool have_tip_ = false;
  uint32_t last_ping_ms_ = 0;
  bool have_ping_ = false;
  int steps_ = 0;
};
