// ドラムのモータドライバ（MD10C）と配線の確認用。
// 正転 → 止める → 逆転 → 止める を繰り返す。向きは PWM が 0 の間だけ切り替える。
// MD10C の出力の LED（A・B）が交互に点けば、PWM・DIR の配線とドライバは正しい。
#include <Arduino.h>

#include "config.h"  // firmware/arm/src/config.h（本番と同じピン・PWM の設定）

namespace {

constexpr float CHECK_DUTY = 0.5f;          // 回すときのデューティ
constexpr uint32_t CHECK_RUN_MS = 3000;     // 1 回に回す長さ
constexpr uint32_t CHECK_PAUSE_MS = 1000;   // 向きを替える前に止める長さ

void set_duty(float duty) {
  const uint32_t max_duty = (1u << ARM_PWM_RESOLUTION) - 1;
  ledcWrite(ARM_PWM_CH, static_cast<uint32_t>(duty * max_duty));
}

void run(bool dir_level, const char* label) {
  digitalWrite(ARM_MOTOR_DIR_PIN, dir_level ? HIGH : LOW);
  Serial.printf("[check] %s  DIR(GPIO%u)=%s  PWM(GPIO%u)=%d %%\n", label,
                ARM_MOTOR_DIR_PIN, dir_level ? "HIGH" : "LOW", ARM_MOTOR_PWM_PIN,
                static_cast<int>(CHECK_DUTY * 100));
  set_duty(CHECK_DUTY);
  delay(CHECK_RUN_MS);
  set_duty(0.0f);
  Serial.println("[check] 止める（PWM 0 %）");
  delay(CHECK_PAUSE_MS);
}

}  // namespace

void setup() {
  Serial.begin(115200);
  // 起動時は PWM を 0 にしてから DIR を出力にする（本番と同じ順。DetailedDesign-arm.md §1）
  ledcSetup(ARM_PWM_CH, ARM_PWM_FREQ_HZ, ARM_PWM_RESOLUTION);
  ledcAttachPin(ARM_MOTOR_PWM_PIN, ARM_PWM_CH);
  set_duty(0.0f);
  pinMode(ARM_MOTOR_DIR_PIN, OUTPUT);
  digitalWrite(ARM_MOTOR_DIR_PIN, LOW);
  Serial.println("[check] モータドライバの確認用ファーム。正転・逆転を繰り返します");
  delay(CHECK_PAUSE_MS);
}

void loop() {
  run(true, "正転");
  run(false, "逆転");
}
