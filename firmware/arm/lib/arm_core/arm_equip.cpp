#include "arm_equip.h"

uint32_t arm_equip_to_bits(const ArmEquip& equip) {
  uint32_t bits = 0;
  if (equip.stow_sw) {
    bits |= 1u << 0;
  }
  if (equip.deploy_sw) {
    bits |= 1u << 1;
  }
  if (equip.tip_drive) {
    bits |= 1u << 2;
  }
  if (equip.tip_contact) {
    bits |= 1u << 3;
  }
  if (equip.tip_range) {
    bits |= 1u << 4;
  }
  return bits;
}

ArmEquip arm_equip_from_bits(uint32_t bits) {
  ArmEquip equip;
  equip.stow_sw = (bits & (1u << 0)) != 0;
  equip.deploy_sw = (bits & (1u << 1)) != 0;
  equip.tip_drive = (bits & (1u << 2)) != 0;
  equip.tip_contact = (bits & (1u << 3)) != 0;
  equip.tip_range = (bits & (1u << 4)) != 0;
  return equip;
}
