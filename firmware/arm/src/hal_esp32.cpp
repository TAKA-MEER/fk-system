#include "hal_esp32.h"

#include <Preferences.h>
#include <Wire.h>
#include <cmath>

#include "config.h"
#include "range_gp2y0e03.h"  // GP2Y0E03 のレジスタから距離（§12.1）
#include "tip_machine.h"  // tip_coils（励磁の順 §12.2）

volatile int g_tip_dir = 0;

namespace {

// 歩進のタイマが進めた歩数（符号つき。前回の take から今までの合計）
volatile long g_tip_step_delta = 0;
// 励磁の位相（8 相の今の位置。タイマの割り込みだけが触る）
volatile int g_tip_phase = 0;
// 4 本のコイルをいま出している形（0 は全部 Low）。割り込みの中で毎回書かないため
volatile uint8_t g_tip_coils_now = 0;

void tip_apply_coils(uint8_t coils) {
  if (coils == g_tip_coils_now) {
    return;
  }
  g_tip_coils_now = coils;
  digitalWrite(ARM_TIP_IN1_PIN, (coils & 0b0001) ? HIGH : LOW);
  digitalWrite(ARM_TIP_IN2_PIN, (coils & 0b0010) ? HIGH : LOW);
  digitalWrite(ARM_TIP_IN3_PIN, (coils & 0b0100) ? HIGH : LOW);
  digitalWrite(ARM_TIP_IN4_PIN, (coils & 0b1000) ? HIGH : LOW);
}

// ハードウェアタイマの割り込み（§12.3）。TipMachine が決めた向きを読んで相を進め、
// 向きが 0 なら 4 本とも Low にする（止まっている間は励磁を切る）
void IRAM_ATTR tip_step_isr() {
  const int dir = g_tip_dir;
  if (dir == 0) {
    tip_apply_coils(0);
    return;
  }
  g_tip_phase = (g_tip_phase + (dir > 0 ? 1 : 7)) & 7;
  tip_apply_coils(tip_coils(g_tip_phase));
  g_tip_step_delta += (dir > 0) ? 1 : -1;
}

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

  // --- 先端（§12.1・§12.3）。4 本とも出力で、起動時は Low（励磁を切っている）---
  pinMode(ARM_TIP_IN1_PIN, OUTPUT);
  pinMode(ARM_TIP_IN2_PIN, OUTPUT);
  pinMode(ARM_TIP_IN3_PIN, OUTPUT);
  pinMode(ARM_TIP_IN4_PIN, OUTPUT);
  digitalWrite(ARM_TIP_IN1_PIN, LOW);
  digitalWrite(ARM_TIP_IN2_PIN, LOW);
  digitalWrite(ARM_TIP_IN3_PIN, LOW);
  digitalWrite(ARM_TIP_IN4_PIN, LOW);
  g_tip_coils_now = 0;
  g_tip_dir = 0;

  // --- 先端の接触のスイッチ（内部プルアップ。NC。断線を押されたと読む）---
  pinMode(ARM_TIP_CONTACT_PIN, INPUT_PULLUP);

  // --- 先端の距離計（GP2Y0E03。I2C。読みの上限は設定する）---
  Wire.begin(ARM_TIP_I2C_SDA_PIN, ARM_TIP_I2C_SCL_PIN);
  Wire.setTimeOut(ARM_TIP_RANGE_TIMEOUT_MS);

  // --- 先端の歩進のハードウェアタイマ（§12.3）---
  hw_timer_t* timer = timerBegin(ARM_TIP_TIMER_NUM, ARM_TIP_TIMER_PRESCALER, true);
  timerAttachInterrupt(timer, tip_step_isr, true);
  const uint32_t tick_us = 1000000 / ARM_TIP_STEP_HZ;
  timerAlarmWrite(timer, tick_us, true);
  timerAlarmEnable(timer);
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

void ArmEsp32Hal::set_tip_dir(int dir) { g_tip_dir = dir; }

int ArmEsp32Hal::take_tip_step_delta() {
  noInterrupts();
  const long delta = g_tip_step_delta;
  g_tip_step_delta = 0;
  interrupts();
  return static_cast<int>(delta);
}

bool ArmEsp32Hal::tip_contact_pressed() {
  return sw_pressed_from_level(digitalRead(ARM_TIP_CONTACT_PIN));
}

bool ArmEsp32Hal::read_tip_range(int* mm) {
  // 0x5E／0x5F が距離の生の値、0x35 がシフト（§12.1。データシートの式）
  Wire.beginTransmission(ARM_TIP_RANGE_ADDR);
  Wire.write(0x5E);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(ARM_TIP_RANGE_ADDR, 2) != 2) {
    return false;
  }
  const int hi = Wire.read();
  const int lo = Wire.read();
  Wire.beginTransmission(ARM_TIP_RANGE_ADDR);
  Wire.write(0x35);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(ARM_TIP_RANGE_ADDR, 1) != 1) {
    return false;
  }
  const int shift = Wire.read();
  // 式はライブラリ range_gp2y0e03 の純関数だけが行う（HAL は読んで渡すだけ）
  const Gp2y0e03Reading reading = gp2y0e03_from_registers(
      static_cast<uint8_t>(hi), static_cast<uint8_t>(lo), static_cast<uint8_t>(shift));
  if (!reading.valid) {
    return false;  // 範囲外は「無し」（§12.1）
  }
  *mm = static_cast<int>(reading.mm + 0.5);
  return true;
}
