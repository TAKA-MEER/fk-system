// 付いている機器の構成（DetailedDesign-arm.md §11.1）。Arduino.h は include しない。
// ドラムと腕の角度は常に付いているものとし、欄を持たない（spec §4）。
#pragma once

#include <cstdint>

struct ArmEquip {
  bool stow_sw = true;     // 格納位置のスイッチ
  bool deploy_sw = true;   // 展開位置のスイッチ
  bool tip_drive = true;   // 先端の上下（§12）
  bool tip_contact = true; // 先端の接触のスイッチ（§12）
  bool tip_range = true;   // 先端の距離計（§12）

  bool all_on() const {
    return stow_sw && deploy_sw && tip_drive && tip_contact && tip_range;
  }
};

// NVS の鍵 equip の値（5 ビットの整数。知らないビットは無視する）。
// bit: 0=stow_sw 1=deploy_sw 2=tip_drive 3=tip_contact 4=tip_range（1=付いている）
constexpr uint32_t kArmEquipBitCount = 5;

uint32_t arm_equip_to_bits(const ArmEquip& equip);
ArmEquip arm_equip_from_bits(uint32_t bits);
