#include "arm_codec.h"

#include <ArduinoJson.h>

#include <cstring>

namespace {

bool read_object(const char* text, JsonDocument* doc, JsonObject* obj) {
  if (text == nullptr) {
    return false;
  }
  if (deserializeJson(*doc, text) != DeserializationError::Ok) {
    return false;
  }
  *obj = doc->as<JsonObject>();
  return !obj->isNull();
}

bool has_type(JsonObject obj, const char* type) {
  return obj["t"].is<const char*>() && std::strcmp(obj["t"].as<const char*>(), type) == 0;
}

bool read_tri(JsonObject obj, const char* key, ArmTri* out) {
  if (obj[key].is<bool>()) {
    *out = obj[key].as<bool>() ? ArmTri::YES : ArmTri::NO;
    return true;
  }
  *out = ArmTri::NUL;
  return obj[key].isNull();
}

void set_tri(JsonObject obj, const char* key, ArmTri value) {
  if (value == ArmTri::NUL) {
    obj[key] = nullptr;
  } else {
    obj[key] = (value == ArmTri::YES);
  }
}

bool dir_is_raise(JsonObject obj, bool* to_deploy) {
  if (!obj["dir"].is<const char*>()) {
    return false;
  }
  const char* dir = obj["dir"].as<const char*>();
  if (std::strcmp(dir, "raise") == 0) {
    *to_deploy = true;
    return true;
  }
  if (std::strcmp(dir, "stow") == 0) {
    *to_deploy = false;
    return true;
  }
  return false;
}

size_t finish(JsonDocument& doc, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) {
    return 0;
  }
  const size_t needed = measureJson(doc);
  if (needed >= out_size) {
    return 0;
  }
  return serializeJson(doc, out, out_size);
}

}  // namespace

bool decode_ui(const char* text, UiMsg* out) {
  *out = UiMsg();
  JsonDocument doc;
  JsonObject obj;
  if (!read_object(text, &doc, &obj)) {
    return false;
  }
  UiMsg msg;
  if (has_type(obj, "goto")) {
    if (!obj["pos"].is<const char*>()) {
      return false;
    }
    const char* pos = obj["pos"].as<const char*>();
    if (std::strcmp(pos, "deploy") == 0) {
      msg.kind = UiKind::GOTO;
      msg.to_deploy = true;
    } else if (std::strcmp(pos, "stow") == 0) {
      msg.kind = UiKind::GOTO;
      msg.to_deploy = false;
    } else {
      return false;
    }
  } else if (has_type(obj, "hold")) {
    msg.kind = UiKind::HOLD;
    if (!dir_is_raise(obj, &msg.to_deploy)) {
      return false;
    }
  } else if (has_type(obj, "jog")) {
    msg.kind = UiKind::JOG;
    if (!dir_is_raise(obj, &msg.to_deploy)) {
      return false;
    }
  } else if (has_type(obj, "stop")) {
    msg.kind = UiKind::STOP;
  } else if (has_type(obj, "estop")) {
    msg.kind = UiKind::ESTOP;
  } else if (has_type(obj, "clear")) {
    if (!obj["seq"].is<int>()) {
      return false;
    }
    msg.kind = UiKind::CLEAR;
    msg.clear_seq = obj["seq"].as<int>();
  } else if (has_type(obj, "cal")) {
    if (!obj["point"].is<const char*>()) {
      return false;
    }
    const char* point = obj["point"].as<const char*>();
    if (std::strcmp(point, "stow") == 0) {
      msg.cal_stow_point = true;
    } else if (std::strcmp(point, "level") == 0) {
      msg.cal_stow_point = false;
    } else {
      return false;
    }
    msg.kind = UiKind::CAL;
    if (obj["stow_angle_deg"].is<double>() || obj["stow_angle_deg"].is<int>()) {
      msg.has_stow_angle = true;
      msg.stow_angle_deg = obj["stow_angle_deg"].as<double>();
    }
  } else if (has_type(obj, "ping")) {
    msg.kind = UiKind::PING;
  } else if (has_type(obj, "tip")) {
    // §12.2: {"t":"tip","dir":"up"|"down"}（押している間 100 ms ごと）
    if (!obj["dir"].is<const char*>()) {
      return false;
    }
    const char* dir = obj["dir"].as<const char*>();
    if (std::strcmp(dir, "down") == 0) {
      msg.kind = UiKind::TIP;
      msg.tip_down = true;
    } else if (std::strcmp(dir, "up") == 0) {
      msg.kind = UiKind::TIP;
      msg.tip_down = false;
    } else {
      return false;
    }
  } else if (has_type(obj, "equip")) {
    // §11.2: 5 つ全部そろったときだけ受ける。欠けたら読めない扱い
    if (!obj["stow_sw"].is<bool>() || !obj["deploy_sw"].is<bool>() ||
        !obj["tip_drive"].is<bool>() || !obj["tip_contact"].is<bool>() ||
        !obj["tip_range"].is<bool>()) {
      return false;
    }
    msg.kind = UiKind::EQUIP;
    msg.equip.stow_sw = obj["stow_sw"].as<bool>();
    msg.equip.deploy_sw = obj["deploy_sw"].as<bool>();
    msg.equip.tip_drive = obj["tip_drive"].as<bool>();
    msg.equip.tip_contact = obj["tip_contact"].as<bool>();
    msg.equip.tip_range = obj["tip_range"].as<bool>();
  } else {
    return false;
  }
  *out = msg;
  return true;
}

bool decode_pc(const char* text, PcMsg* out) {
  *out = PcMsg();
  JsonDocument doc;
  JsonObject obj;
  if (!read_object(text, &doc, &obj)) {
    return false;
  }
  PcMsg msg;
  if (has_type(obj, "hello")) {
    // §13.1: {"t":"hello","name":"fk"}。name が来ても形は問わない（名乗りは表示だけ）
    msg.kind = PcKind::HELLO;
  } else if (has_type(obj, "ping")) {
    msg.kind = PcKind::PING;
  } else if (has_type(obj, "goto")) {
    if (!obj["pos"].is<const char*>()) {
      return false;
    }
    const char* pos = obj["pos"].as<const char*>();
    if (std::strcmp(pos, "deploy") == 0) {
      msg.kind = PcKind::GOTO;
      msg.to_deploy = true;
    } else if (std::strcmp(pos, "stow") == 0) {
      msg.kind = PcKind::GOTO;
      msg.to_deploy = false;
    } else {
      return false;
    }
  } else if (has_type(obj, "measure")) {
    // §13.1: id は本システムが指示ごとに増やす正の整数。無い・正の整数でないものは読まない
    if (!obj["id"].is<int>() || obj["id"].as<int>() <= 0) {
      return false;
    }
    msg.id = obj["id"].as<int>();
    // 数は範囲の外なら受けない（読めない扱いにし、捨てる）
    if (!obj["range_target_mm"].is<int>() || !obj["lower_max_mm"].is<int>()) {
      return false;
    }
    msg.range_target_mm = obj["range_target_mm"].as<int>();
    msg.lower_max_mm = obj["lower_max_mm"].as<int>();
    if (msg.range_target_mm < 60 || msg.range_target_mm > 400 || msg.lower_max_mm < 1 ||
        msg.lower_max_mm > 600) {
      return false;
    }
    msg.kind = PcKind::MEASURE;
  } else if (has_type(obj, "stop")) {
    msg.kind = PcKind::STOP;
  } else if (has_type(obj, "estop")) {
    msg.kind = PcKind::ESTOP;
  } else if (has_type(obj, "stow_confirm")) {
    // WAIVER(demo): W-4 格納の確かめ（§14.2）。/ws/pc だけ（decode_ui は読まない）
    msg.kind = PcKind::STOW_CONFIRM;
  } else {
    return false;
  }
  *out = msg;
  return true;
}

bool decode_lift_state_full(const char* text, LiftFullState* out) {
  *out = LiftFullState();
  JsonDocument doc;
  JsonObject obj;
  if (!read_object(text, &doc, &obj) || !has_type(obj, "state")) {
    return false;
  }
  LiftFullState full;
  if (obj["height_mm"].is<int>() && obj["height_ok"].is<bool>()) {
    full.has_height = true;
    full.height_mm = obj["height_mm"].as<int>();
    full.height_ok = obj["height_ok"].as<bool>();
  }
  if (obj["owner"].is<const char*>()) {
    full.owner = obj["owner"].as<const char*>();
  }
  if (obj["owner_name"].is<const char*>()) {
    full.owner_name = obj["owner_name"].as<const char*>();
  }
  if (obj["goto"].is<JsonObject>()) {
    JsonObject go = obj["goto"].as<JsonObject>();
    if (go["status"].is<const char*>()) {
      full.goto_status = go["status"].as<const char*>();
    }
    if (go["reason"].is<const char*>()) {
      full.goto_reason = go["reason"].as<const char*>();
    }
    if (go["by"].is<const char*>()) {
      full.goto_by = go["by"].as<const char*>();
    }
    if (go["press"].is<int>()) {
      full.goto_press = go["press"].as<int>();
    }
  }
  *out = full;
  return true;
}

bool decode_lift_state_arm(const char* text, LiftArmState* out) {
  *out = LiftArmState();
  JsonDocument doc;
  JsonObject obj;
  if (!read_object(text, &doc, &obj) || !has_type(obj, "state")) {
    return false;
  }
  if (!obj["arm"].is<JsonObject>()) {
    // arm が無い・null は分からない（今までの形）
    return obj["arm"].isNull();
  }
  JsonObject arm = obj["arm"].as<JsonObject>();
  if (!read_tri(arm, "attached", &out->attached) || !read_tri(arm, "link", &out->link) ||
      !read_tri(arm, "out", &out->out)) {
    return false;
  }
  if (arm["confirm"].is<int>() && arm["confirm"].as<int>() > 0) {
    out->confirm = arm["confirm"].as<int>();
  } else if (!arm["confirm"].isNull()) {
    return false;
  }
  return true;
}

size_t encode_hello(char* out, size_t out_size) {
  JsonDocument doc;
  JsonObject obj = doc.to<JsonObject>();
  obj["t"] = "hello";
  obj["name"] = "fk-arm";
  obj["role"] = "arm";
  obj["operator"] = "auto";
  obj["ceiling_sensor"] = false;
  obj["busy_label"] = "測定操作中";  // protocol-arm §2.1（UTF-8 で 48 バイト以内。15 バイト）
  obj["fw"] = "0.1.0";
  return finish(doc, out, out_size);
}

size_t encode_lift_hold(int press, const char* dir, int speed, char* out, size_t out_size) {
  JsonDocument doc;
  JsonObject obj = doc.to<JsonObject>();
  obj["t"] = "hold";
  obj["press"] = press;
  obj["dir"] = dir;
  obj["speed"] = speed;
  return finish(doc, out, out_size);
}

size_t encode_lift_goto(int press, int target_mm, int speed, char* out, size_t out_size) {
  JsonDocument doc;
  JsonObject obj = doc.to<JsonObject>();
  obj["t"] = "goto";
  obj["press"] = press;
  obj["target_mm"] = target_mm;
  obj["speed"] = speed;
  return finish(doc, out, out_size);
}

size_t encode_lift_release(int press, char* out, size_t out_size) {
  JsonDocument doc;
  JsonObject obj = doc.to<JsonObject>();
  obj["t"] = "release";
  obj["press"] = press;
  return finish(doc, out, out_size);
}

size_t encode_arm(ArmTri value, char* out, size_t out_size) {
  JsonDocument doc;
  JsonObject obj = doc.to<JsonObject>();
  obj["t"] = "arm";
  set_tri(obj, "out", value);
  return finish(doc, out, out_size);
}

size_t encode_ui_state(const UiState& state, char* out, size_t out_size) {
  JsonDocument doc;
  JsonObject obj = doc.to<JsonObject>();
  obj["t"] = "state";
  obj["state"] = state.state;
  obj["angle_deg"] = state.angle_valid ? state.angle_deg : 0.0;
  obj["angle_ok"] = state.angle_valid;
  obj["adc"] = state.adc_raw;
  obj["stow_sw"] = state.stow_sw;
  obj["deploy_sw"] = state.deploy_sw;
  obj["duty"] = state.duty;
  obj["reason"] = state.reason;
  obj["seq"] = state.seq;
  obj["calibrated"] = state.calibrated;
  set_tri(obj, "link", state.lift_link);
  set_tri(obj, "out", state.lift_out);
  if (state.lift_height_valid) {
    obj["lift_height_mm"] = state.lift_height_mm;
  } else {
    obj["lift_height_mm"] = nullptr;
  }
  obj["precheck_failed"] = state.precheck_failed;
  JsonObject equip = doc.createNestedObject("equip");
  equip["stow_sw"] = state.equip.stow_sw;
  equip["deploy_sw"] = state.equip.deploy_sw;
  equip["tip_drive"] = state.equip.tip_drive;
  equip["tip_contact"] = state.equip.tip_contact;
  equip["tip_range"] = state.equip.tip_range;
  obj["equip_full"] = state.equip_full;
  obj["equip_rejected"] = state.equip_rejected;
  // 先端（§12.5）。dir は止まっている間 null、contact は tip_contact オフなら null、
  // range_mm は tip_range オフ・読めなければ null
  JsonObject tip = doc.createNestedObject("tip");
  if (state.tip_dir == nullptr) {
    tip["dir"] = nullptr;
  } else {
    tip["dir"] = state.tip_dir;
  }
  tip["steps"] = state.tip_steps;
  if (state.tip_contact_valid) {
    tip["contact"] = state.tip_contact;
  } else {
    tip["contact"] = nullptr;
  }
  if (state.tip_range_valid) {
    tip["range_mm"] = state.tip_range_mm;
  } else {
    tip["range_mm"] = nullptr;
  }
  // 本システムとの口（§13.1）。画面にも同じものを送る
  obj["stowed"] = state.stowed;
  obj["deployed"] = state.deployed;
  obj["pc_link"] = state.pc_link;
  obj["meas_ready"] = state.meas_ready;
  obj["meas_touch"] = state.meas_touch;
  obj["stow_confirm_wait"] = state.stow_confirm_wait;
  obj["stow_confirmed"] = state.stow_confirmed;
  obj["stow_confirm_rejected"] = state.stow_confirm_rejected;
  JsonObject meas = doc.createNestedObject("meas");
  meas["phase"] = state.meas_phase;
  if (state.meas_result == nullptr) {
    meas["result"] = nullptr;
  } else {
    meas["result"] = state.meas_result;
  }
  if (state.meas_reason == nullptr) {
    meas["reason"] = nullptr;
  } else {
    meas["reason"] = state.meas_reason;
  }
  meas["start_height_mm"] = state.meas_start_height_mm;
  meas["lowered_mm"] = state.meas_lowered_mm;
  meas["tip_steps"] = state.meas_tip_steps;
  if (state.meas_id > 0) {
    meas["id"] = state.meas_id;
  } else {
    meas["id"] = nullptr;
  }
  meas["tip_clear"] = state.meas_tip_clear;
  if (state.meas_touched_valid) {
    meas["touched"] = state.meas_touched;
  } else {
    meas["touched"] = nullptr;
  }
  // 警告の音（§16.4）
  JsonObject warn = doc.createNestedObject("warn");
  warn["on"] = state.warn_on;
  warn["preroll"] = state.warn_preroll;
  warn["audible"] = state.warn_audible;
  warn["reason"] = state.warn_reason == nullptr ? "" : state.warn_reason;
  return finish(doc, out, out_size);
}

bool decode_lift_frame(const char* data, size_t len, LiftArmState* arm, LiftFullState* full) {
  if (data == nullptr || arm == nullptr || full == nullptr || len > kLiftStateTextMax) {
    return false;
  }
  // WS のフレームは NUL 終端されていない。decode_lift_state_* は C 文字列なので写す。
  static char text[kLiftStateTextMax + 1];
  std::memcpy(text, data, len);
  text[len] = '\0';
  LiftArmState a;
  LiftFullState f;
  if (!decode_lift_state_arm(text, &a) || !decode_lift_state_full(text, &f)) {
    return false;
  }
  *arm = a;
  *full = f;
  return true;
}
