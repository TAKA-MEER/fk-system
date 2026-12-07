#include "ota_gate.h"

bool ota_allowed(const ArmOutput& arm, const TipOutput& tip, bool measure_active) {
  // 1. 押している間だけ動く操作・寸動・展開／格納への動き・昇降部の確かめ待ちを含む
  if (arm.state == ArmState::PRECHECK || arm.state == ArmState::MOVING) {
    return false;
  }
  // 2. HOLD でずれを戻している最中（duty != 0）は断る
  if (arm.duty != 0.0) {
    return false;
  }
  // 3. 先端が動いている間は断る
  if (tip.moving) {
    return false;
  }
  // 4. 測定の流れの途中は断る
  if (measure_active) {
    return false;
  }
  return true;
}
