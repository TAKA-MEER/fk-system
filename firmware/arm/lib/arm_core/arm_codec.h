// 画面（/ws/ui）と昇降部（/ws/module）の JSON の読み書き。
// DetailedDesign-arm.md §5・§6、protocol-arm §2.1・§4・§7（hve）。
// ArduinoJson は cpp 側だけで使う。Arduino.h は include しない。
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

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

// 本システムの指示（§13.1 の /ws/pc）。t で区別する。
// hello の前に来たものは呼び出し側（ArmMachine・MeasureMachine）で捨てる。
enum class PcKind : int {
  NONE = 0,
  HELLO,   // {"t":"hello","name":"fk"}（最初に 1 回。来るまでほかの指示は捨てる）
  PING,    // {"t":"ping"}（200 ms ごと。接続の確かめ）
  GOTO,    // {"t":"goto","pos":"deploy"|"stow"}（画面の展開・格納と同じ §5）
  MEASURE, // {"t":"measure","range_target_mm":100,"lower_max_mm":400}（測定の流れを始める §13.2）
  STOP,    // {"t":"stop"}（測定の流れの途中なら「やめる」）
  ESTOP,   // {"t":"estop"}（画面の非常停止と同じ）
  STOW_CONFIRM,  // {"t":"stow_confirm"}（格納を人が確かめた。/ws/pc だけ §14.2）
};

struct PcMsg {
  PcKind kind = PcKind::NONE;
  bool to_deploy = false;  // goto: true=deploy（90°）、false=stow
  int id = 0;              // measure の指示ごとの id（本システムが指示ごとに増やす正の整数 §13.1）
  int range_target_mm = 0; // measure の距離の目標（ARM_MEAS_RANGE_TARGET_MIN〜MAX の範囲のときだけ読む）
  int lower_max_mm = 0;    // measure の下げる量の上限（1〜ARM_MEAS_LOWER_MAX_MM の範囲のときだけ読む）
};

// 本システムの指示を読む。読めなければ false。知らない t も false。
// 数が範囲の外の measure は読めない扱い（受けない §13.1）。
bool decode_pc(const char* text, PcMsg* out);

// 昇降部の state の arm の欄（§6・protocol-arm §7）。
// t == "state" で読む。arm が無い・欄が欠けたときは NUL（分からないに倒す）。
struct LiftArmState {
  ArmTri attached = ArmTri::NUL;
  ArmTri link = ArmTri::NUL;
  ArmTri out = ArmTri::NUL;
  int confirm = 0;  // 0 は確認待ちでない（null）
};

bool decode_lift_state_arm(const char* text, LiftArmState* out);

// 昇降部の state の測定の流れに要る欄（§13.2。hve protocol-modules §3）。
// t == "state" で読む。高さ・持ち主・goto の結果が無いときは既定（"" は無し）。
struct LiftFullState {
  bool has_height = false;
  int height_mm = 0;
  bool height_ok = false;
  std::string owner;        // ui / module / arm / button。無ければ ""（無し）
  std::string owner_name;   // module・arm のときの接続の name。それ以外は ""
  std::string goto_status;  // MOVING / ARRIVED / NOT_ARRIVED。無ければ ""
  std::string goto_reason;  // NONE / PREEMPTED など。無ければ ""
  std::string goto_by;      // goto を送った接続の name（自分の goto かを見分ける §13.2）。無ければ ""
  int goto_press = 0;       // goto を送った press（自分の goto かを見分ける §13.2）
};

bool decode_lift_state_full(const char* text, LiftFullState* out);

// 昇降部の state の長さの上限（hve LIFT_STATE_TEXT_MAX。firmware/lift/lib/lift_core/cmd_codec.h）。
// state は繋がっている上部モジュールの数で伸び、最悪で約 1.8 KB。
// 画面・本システムの指示の上限（1024）とは別に持つ（2026-12-11。1024 で切っていて、
// dg が繋ぐと state を 1 通も受けられず展開が LIFT_LINK で断られた）。
constexpr size_t kLiftStateTextMax = 2304;

// 昇降部から受けた 1 フレーム（NUL 終端なし）を読む。長すぎる・どちらかが読めなければ false
// （両方とも読めたときだけ書く）。同じタスクからしか呼ばない（中の写しは static）。
bool decode_lift_frame(const char* data, size_t len, LiftArmState* arm, LiftFullState* full);

// hello（protocol-arm §2.1）。書き込んだバイト数を返す（足りなければ 0）
size_t encode_hello(char* out, size_t out_size);

// arm（protocol-arm §4）。書き込んだバイト数を返す（足りなければ 0）
size_t encode_arm(ArmTri value, char* out, size_t out_size);

// 昇降部への昇降の命令（§13.2。hve protocol-modules §2.1・§2.2 と protocol-arm §3
// の形のまま。press は新しく始めるたびに増やす。ceiling は載せない）。
// *_dir は "down"（下げ）／"stop"（止め）。書き込んだバイト数を返す（足りなければ 0）。
size_t encode_lift_hold(int press, const char* dir, int speed, char* out, size_t out_size);
size_t encode_lift_goto(int press, int target_mm, int speed, char* out, size_t out_size);
size_t encode_lift_release(int press, char* out, size_t out_size);

// 状態の配信（/ws/ui へ 100 ms ごと。§5）。書き込んだバイト数を返す（足りなければ 0）
// 状態の配信の置き場の大きさ。あふれると 1 通も出ないので、いちばん長い状態が入る大きさにする
constexpr size_t kUiStateTextMax = 1280;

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
  bool lift_height_valid = false;  // 昇降機の高さが読めるか（読めなければ null。表示だけ §5.1）
  int lift_height_mm = 0;          // 昇降機の下端からの高さ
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
  // 本システムとの口（§13.1）。画面にも同じものを送る
  bool stowed = false;     // 格納し終えているか
  bool deployed = false;   // HOLD で目標が展開位置（90°）か
  bool pc_link = false;    // 本システムと繋がっているか（hello を受けて ping が途切れていない）
  bool meas_ready = false; // 測定の流れを受けられる機器がそろっているか（§14.1 で tip_range だけに緩めた）
  bool meas_touch = false; // 先端で当てる機器がそろっているか（tip_drive && tip_contact。§14.1）
  bool stow_confirm_wait = false;   // 格納の確かめを受けられる状態で、まだ立っていない（§14.2）
  bool stow_confirmed = false;      // 格納を人が確かめた（NVS に書かない。起動したら消えている）
  bool stow_confirm_rejected = false;  // stow_confirm を受けなかった（1 秒間）
  const char* meas_phase = "idle";    // idle／lower／contact／saved／tip_up／raise_back
  const char* meas_result = nullptr;  // nullptr＝null。done／not_reached／no_contact／stopped／fault／rejected
  const char* meas_reason = nullptr;  // 結果の理由（無ければ nullptr＝null）
  int meas_id = 0;                    // 最後に受けた・拒んだ measure の id（0 は nullptr＝null）
  bool meas_tip_clear = true;         // 先端が上がっているか（下げた歩数をすべて戻しているか §13.1）
  int meas_start_height_mm = 0;       // 測定の流れを始めたときの高さ（mm）
  int meas_lowered_mm = 0;            // 下げた量（mm。始めの高さから今の高さを引いたもの）
  int meas_tip_steps = 0;             // contact で下げた歩数（tip_up で戻す量）
  bool meas_touched_valid = false;    // 最後の流れで当てたかが分かるか（流していなければ false＝null。§14.1）
  bool meas_touched = false;          // 最後の流れで当てたか（当てずに止めたら false）
  // 警告の音（§16.4。画面にも本システムにも同じものを送る）
  bool warn_on = false;               // 鳴らすよう頼んでいるか（MOVING の間。待ちの段も含む）
  bool warn_preroll = false;          // 動き出す前の待ちの段か
  bool warn_audible = false;          // 鳴っているか（返事が playing:true で新しいときだけ）
  const char* warn_reason = "";       // 鳴っていない理由（no_reply・muted など。鳴っていれば ""）
};

size_t encode_ui_state(const UiState& state, char* out, size_t out_size);
