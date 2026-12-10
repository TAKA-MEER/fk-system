#include "warn_link.h"

#include <ArduinoJson.h>
#include <cstdio>
#include <cstring>

namespace {

// 周期が来たか（引き算で符号なしの回りを吸収する。ちょうど周期で送る）
bool due(uint32_t now_ms, uint32_t at_ms, uint32_t period_ms) {
  return static_cast<uint32_t>(now_ms - at_ms) >= period_ms;
}

}  // namespace

size_t WarnLink::encode(bool on, char* out, size_t out_size) {
  if (out == nullptr || out_size == 0) {
    return 0;
  }
  const int n = std::snprintf(out, out_size, "{\"src\":\"arm\",\"on\":%s,\"seq\":%d}",
                              on ? "true" : "false", seq_);
  if (n <= 0 || static_cast<size_t>(n) >= out_size) {
    return 0;
  }
  ++seq_;  // 送るたびに 1 増やす（§16.2）
  return static_cast<size_t>(n);
}

size_t WarnLink::update(bool warn_on, uint32_t now_ms, char* out, size_t out_size) {
  if (warn_on) {
    if (!warn_on_) {
      // 立ち上がり: すぐ 1 回目を送る
      warn_on_ = true;
      off_remaining_ = 0;
      last_send_ms_ = now_ms;
      return encode(true, out, out_size);
    }
    off_remaining_ = 0;
    if (due(now_ms, last_send_ms_, period_ms_)) {
      last_send_ms_ = now_ms;
      return encode(true, out, out_size);
    }
    return 0;
  }
  // warn_on が下りた: on:false を 100 ms ごとに off_repeat_ 回
  if (warn_on_) {
    warn_on_ = false;
    off_remaining_ = off_repeat_;
    next_off_ms_ = now_ms;
  }
  if (off_remaining_ > 0 && static_cast<int32_t>(now_ms - next_off_ms_) >= 0) {
    --off_remaining_;
    next_off_ms_ = now_ms + period_ms_;
    last_send_ms_ = now_ms;
    return encode(false, out, out_size);
  }
  return 0;
}

bool WarnLink::on_reply_json(const char* text, uint32_t now_ms) {
  if (text == nullptr) {
    return false;
  }
  JsonDocument doc;
  if (deserializeJson(doc, text) != DeserializationError::Ok) {
    return false;
  }
  JsonObject obj = doc.as<JsonObject>();
  if (obj.isNull()) {
    return false;
  }
  // src が "arm" でないものは捨てる（§16.2。lift の返事は昇降部のもの）
  if (!obj["src"].is<const char*>() || std::strcmp(obj["src"].as<const char*>(), "arm") != 0) {
    return false;
  }
  if (!obj["playing"].is<bool>()) {
    return false;
  }
  std::string reason;
  if (obj["reason"].is<const char*>()) {
    reason = obj["reason"].as<const char*>();
  } else if (!obj["reason"].isNull()) {
    return false;  // 理由が文字列でない壊れた返事は捨てる
  }
  playing_ = obj["playing"].as<bool>();
  reply_reason_ = reason;
  reply_at_ms_ = now_ms;
  have_reply_ = true;
  return true;
}

bool WarnLink::audible(uint32_t now_ms) const {
  return warn_on_ && have_reply_ && playing_ &&
         static_cast<uint32_t>(now_ms - reply_at_ms_) <= reply_timeout_ms_;
}

std::string WarnLink::reason(uint32_t now_ms) const {
  if (!warn_on_) {
    return "";
  }
  if (!have_reply_ || static_cast<uint32_t>(now_ms - reply_at_ms_) > reply_timeout_ms_) {
    return "no_reply";
  }
  if (playing_) {
    return "";
  }
  return reply_reason_;
}
