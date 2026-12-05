// 画面（/ws/ui）と昇降部（/ws/module）の JSON の読み書き。
// DetailedDesign-arm.md §5・§6、protocol-arm §2.1・§4・§7（hve）。
// ArduinoJson は cpp 側だけで使う。Arduino.h は include しない。
#pragma once

#include <cstddef>
#include <cstdint>

#include "arm_equip.h"  // ArmEquip（付いている機器の切り替え §11）

// null / false / true の 3 値（protocol-arm §4 の arm の out、state.arm）
enum class ArmTri : uint8_t {
  NUL = 0,  // 分からない（JSON の null）
  NO,       // false
  YES,      // true
};

// 画面の指示（§5 の表）。t で区別する
enum class UiKind : int {
  NONE = 0,
  GOTO,    // {"t":"goto","pos":"deploy"|"stow"}
  HOLD,    // {"t":"hold","dir":"raise"|"stow"}（100 ms ごとに送り続ける）
  JOG,     // {"t":"jog","dir":"raise"|"stow"}（寸動。基準合わせ用）
  STOP,    // {"t":"stop"}
  ESTOP,   // {"t":"estop"}
  CLEAR,   // {"t":"clear","seq":n}
  CAL,     // {"t":"cal","point":"stow"|"level","stow_angle_deg":30}
  PING,    // {"t":"ping"}（200 ms ごと。接続の確かめ）
  EQUIP,   // {"t":"equip",5 つ全部}（付いている機器の切り替え §11.2）
  TIP,     // {"t":"tip","dir":"up"|"down"}（押している間 100 ms ごと。先端の手動操作 §12.2）
};

struct UiMsg {
  UiKind kind = UiKind::NONE;
  bool to_deploy = false;  // goto: true=deploy（90°）、false=stow。hold/jog: true=raise、false=stow
  int clear_seq = 0;       // clear の seq
  bool cal_stow_point = false;  // cal: true=stow、false=level
  bool has_stow_angle = false;  // cal の stow_angle_deg が来たか
  double stow_angle_deg = 30.0;
  ArmEquip equip;  // equip の切り替え（EQUIP のときだけ有効）
  bool tip_down = false;  // tip: true=down（下げる）、false=up（上げる。TIP のときだけ有効）
};

// 画面の指示を読む。読めなければ false。知らない t も false。
bool decode_ui(const char* text, UiMsg* out);

// 昇降部の state の arm の欄（§6・protocol-arm §7）。
// t == "state" で読む。arm が無い・欄が欠けたときは NUL（分からないに倒す）。
struct LiftArmState {
  ArmTri attached = ArmTri::NUL;
  ArmTri link = ArmTri::NUL;
  ArmTri out = ArmTri::NUL;
  int confirm = 0;  // 0 は確認待ちでない（null）
};

bool decode_lift_state_arm(const char* text, LiftArmState* out);

// hello（protocol-arm §2.1）。書き込んだバイト数を返す（足りなければ 0）
size_t encode_hello(char* out, size_t out_size);

// arm（protocol-arm §4）。書き込んだバイト数を返す（足りなければ 0）
size_t encode_arm(ArmTri value, char* out, size_t out_size);

// 状態の配信（/ws/ui へ 100 ms ごと。§5）。書き込んだバイト数を返す（足りなければ 0）
struct UiState {
  const char* state = "BOOT";  // BOOT/IDLE/PRECHECK/MOVING/HOLD/FAULT/ESTOP
  double angle_deg = 0.0;
  bool angle_valid = false;
  int adc_raw = 0;
  bool stow_sw = false;
  bool deploy_sw = false;
  double duty = 0.0;
  const char* reason = "NONE";  // FaultReason の名前
  int seq = 0;
  bool calibrated = false;
  ArmTri lift_link = ArmTri::NUL;
  ArmTri lift_out = ArmTri::NUL;
  bool precheck_failed = false;  // PRECHECK が時間切れで IDLE に戻った（画面へ出す）
  ArmEquip equip;         // 付いている機器（§11.4）
  bool equip_full = true; // 全部付いているか
  bool equip_rejected = false;  // 動いている間の equip 指示を受けなかった（1 秒間）
  const char* tip_dir = nullptr;  // 先端の向き（"up"／"down"。止まっている間は nullptr＝null。§12.5）
  int tip_steps = 0;              // 先端の歩数（起動したときを 0 として数えたもの §12.2）
  bool tip_contact_valid = false; // 接触のスイッチが付いているか（オフなら contact は null §12.5）
  bool tip_contact = false;       // 接触のスイッチが押されている
  bool tip_range_valid = false;   // 距離計の読みが有るか（オフ・読めなければ null §12.5）
  int tip_range_mm = 0;           // 先端から天面までの距離（mm）
};

size_t encode_ui_state(const UiState& state, char* out, size_t out_size);
