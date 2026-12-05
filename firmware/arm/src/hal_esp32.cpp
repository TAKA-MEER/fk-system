#include "hal_esp32.h"

#include <Preferences.h>
#include <cmath>

#include "config.h"

namespace {

// NVS の鍵（名前空間は ARM_NVS_NAMESPACE。直書きしない）
constexpr char kCalHasStowKey[] = "cal_has_stow";
constexpr char kCalHasLevelKey[] = "cal_has_level";
constexpr char kCalStowAdcKey[] = "cal_stow_adc";
constexpr char kCalLevelAdcKey[] = "cal_level_adc";
constexpr char kCalStowAngleKey[] = "cal_stow_angle";
constexpr char kEquipKey[] = "equip";  // 付いている機器の 5 ビット（§11.1）

// スイッチの読み。NC（常時閉）配線では押すと線が開き、内部プルアップで
// HIGH になる。断線も HIGH になるので「押された」と読む（安全側）。
bool sw_pressed_from_level(int level) {
  if (ARM_SW_ACTIVE_OPEN) {
    return level == HIGH;
  }
  return level == LOW;
}

}  // namespace

void ArmEsp32Hal::begin() {
  // --- モータ（MD10C）。起動時は PWM を 0 にしてから DIR を出力にする（§1）---
  if (!ledcSetup(ARM_PWM_CH, ARM_PWM_FREQ_HZ, ARM_PWM_RESOLUTION)) {
    Serial.printf("[hal] LEDC ch%u を %u Hz / %u bit で用意できません\n", ARM_PWM_CH,
                  ARM_PWM_FREQ_HZ, ARM_PWM_RESOLUTION);
  }
  ledcAttachPin(ARM_MOTOR_PWM_PIN, ARM_PWM_CH);
  ledcWrite(ARM_PWM_CH, 0);
  pinMode(ARM_MOTOR_DIR_PIN, OUTPUT);
  digitalWrite(ARM_MOTOR_DIR_PIN, LOW);

  // --- 腕の角度（ADC1・11 dB。ADC2 は Wi-Fi と同時に使えない）---
  analogSetPinAttenuation(ARM_ANGLE_PIN, ADC_11db);

  // --- 2 つのスイッチ（内部プルアップ）---
  pinMode(ARM_STOW_SW_PIN, INPUT_PULLUP);
  pinMode(ARM_DEPLOY_SW_PIN, INPUT_PULLUP);
}

int ArmEsp32Hal::read_adc_raw() { return analogRead(ARM_ANGLE_PIN); }

bool ArmEsp32Hal::stow_sw_pressed() {
  return sw_pressed_from_level(digitalRead(ARM_STOW_SW_PIN));
}

bool ArmEsp32Hal::deploy_sw_pressed() {
  return sw_pressed_from_level(digitalRead(ARM_DEPLOY_SW_PIN));
}

void ArmEsp32Hal::motor_set(double duty) {
  if (duty == 0.0) {
    // 停止は PWM 0。DIR は動かさない
    ledcWrite(ARM_PWM_CH, 0);
    return;
  }
  const bool raise = duty > 0.0;
  digitalWrite(ARM_MOTOR_DIR_PIN, (raise == ARM_DIR_RAISE_LEVEL) ? HIGH : LOW);
  double mag = std::fabs(duty);
  if (mag > ARM_DUTY_MAX) {
    mag = ARM_DUTY_MAX;
  }
  const int max_pwm = (1 << ARM_PWM_RESOLUTION) - 1;
  const int pwm = static_cast<int>(mag * max_pwm + 0.5);
  ledcWrite(ARM_PWM_CH, pwm);
}

bool ArmEsp32Hal::load_cal_points(CalPoints* out) {
  Preferences prefs;
  if (!prefs.begin(ARM_NVS_NAMESPACE, true)) {
    return false;
  }
  CalPoints cal;
  cal.has_stow = prefs.getBool(kCalHasStowKey, false);
  cal.has_level = prefs.getBool(kCalHasLevelKey, false);
  cal.stow_adc = prefs.getInt(kCalStowAdcKey, 0);
  cal.level_adc = prefs.getInt(kCalLevelAdcKey, 0);
  cal.stow_angle_deg = prefs.getDouble(kCalStowAngleKey, 30.0);
  prefs.end();
  *out = cal;
  return cal.has_stow || cal.has_level;
}

bool ArmEsp32Hal::load_equip(ArmEquip* out) {
  Preferences prefs;
  if (!prefs.begin(ARM_NVS_NAMESPACE, true)) {
    return false;
  }
  const bool has = prefs.isKey(kEquipKey);
  const uint32_t bits =
      has ? static_cast<uint32_t>(prefs.getInt(kEquipKey, 0)) & 0x1Fu : 0u;
  prefs.end();
  if (!has) {
    return false;  // 初めては全部オン（呼び出し側が既定にする）
  }
  *out = arm_equip_from_bits(bits);  // 知らないビットは無視する
  return true;
}

bool ArmEsp32Hal::save_equip(const ArmEquip& equip) {
  Preferences prefs;
  if (!prefs.begin(ARM_NVS_NAMESPACE, false)) {
    return false;
  }
  prefs.putInt(kEquipKey, static_cast<int>(arm_equip_to_bits(equip)));
  prefs.end();
  return true;
}

bool ArmEsp32Hal::save_cal_points(const CalPoints& cal) {
  Preferences prefs;
  if (!prefs.begin(ARM_NVS_NAMESPACE, false)) {
    return false;
  }
  prefs.putBool(kCalHasStowKey, cal.has_stow);
  prefs.putBool(kCalHasLevelKey, cal.has_level);
  prefs.putInt(kCalStowAdcKey, cal.stow_adc);
  prefs.putInt(kCalLevelAdcKey, cal.level_adc);
  prefs.putDouble(kCalStowAngleKey, cal.stow_angle_deg);
  prefs.end();
  return true;
}
