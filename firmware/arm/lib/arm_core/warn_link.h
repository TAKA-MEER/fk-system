// 警告の音の頼み（DetailedDesign-arm.md §16.2）。Arduino.h は include しない。
// 送るフレームの組み立てと返事の読みだけを持つ純粋な判定。実際の UDP の
// 送り・受けは main.cpp が持つ。鳴る・鳴らないで動きは変えない（spec §7）。
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "arm_config.h"

class WarnLink {
 public:
  WarnLink() = default;
  explicit WarnLink(const ArmConfig& cfg)
      : period_ms_(cfg.warn_period_ms),
        reply_timeout_ms_(cfg.warn_reply_timeout_ms),
        off_repeat_(cfg.warn_off_repeat) {}

  // 毎周期呼ぶ。warn_on の間は ARM_WARN_PERIOD_MS ごとに on:true を、下りたら
  // on:false を warn_off_repeat 回送る。送るフレームがあれば長さを返す（無ければ 0）。
  size_t update(bool warn_on, uint32_t now_ms, char* out, size_t out_size);

  // ラズパイからの返事の JSON を読む。src が "arm" でない・壊れたものは捨てる（false）。
  bool on_reply_json(const char* text, uint32_t now_ms);

  // 鳴っているか（warn_on の間に、最後の返事が timeout 以内で playing:true のときだけ）。
  bool audible(uint32_t now_ms) const;

  // 理由。返事が無い・古いときは "no_reply"、playing:false のときは返事の reason。
  // 鳴っていれば ""。頼んでいない間は ""。
  std::string reason(uint32_t now_ms) const;

  bool warn_on() const { return warn_on_; }
  int seq() const { return seq_; }

 private:
  size_t encode(bool on, char* out, size_t out_size);

  uint32_t period_ms_ = 100;
  uint32_t reply_timeout_ms_ = 600;
  int off_repeat_ = 3;

  bool warn_on_ = false;              // 直前の update の warn_on
  uint32_t last_send_ms_ = 0;
  int off_remaining_ = 0;             // 残りの on:false の回数
  uint32_t next_off_ms_ = 0;
  int seq_ = 0;                       // 送るたびに 1 増やす

  bool have_reply_ = false;
  bool playing_ = false;
  std::string reply_reason_;
  uint32_t reply_at_ms_ = 0;
};
