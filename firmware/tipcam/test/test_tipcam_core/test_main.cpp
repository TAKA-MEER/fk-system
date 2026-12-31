// WP-TIPCAM-01 の試験（env:native）。DetailedDesign-tipcam.md §2・§3。
#include <unity.h>

#include <cstdint>

#include "tipcam_core.h"

using tipcam::FrameSize;
using tipcam::FrameVerdict;
using tipcam::judge_frame;
using tipcam::parse_framesize;
using tipcam::parse_quality;

void setUp() {}
void tearDown() {}

static void verdict(FrameVerdict want, FrameVerdict got) {
  TEST_ASSERT_EQUAL_INT(static_cast<int>(want), static_cast<int>(got));
}

// tried はこのフレームを含めて受け取った枚数（1 から）
static void test_frame_before_request_is_discarded() {
  verdict(FrameVerdict::Discard, judge_frame(999, 1000, 1, 8));
  verdict(FrameVerdict::Discard, judge_frame(0, 1000, 7, 8));
}
static void test_frame_at_or_after_request_is_used() {
  verdict(FrameVerdict::Use, judge_frame(1000, 1000, 1, 8));
  verdict(FrameVerdict::Use, judge_frame(1001, 1000, 3, 8));
}
static void test_gives_up_at_limit_but_fresh_last_frame_is_used() {
  verdict(FrameVerdict::GiveUp, judge_frame(999, 1000, 8, 8));
  verdict(FrameVerdict::GiveUp, judge_frame(999, 1000, 9, 8));
  verdict(FrameVerdict::Use, judge_frame(1000, 1000, 8, 8));
}
static void test_time_beyond_32bit_us() {
  // 起動から約 71.6 分で 32 bit の us を越える
  const int64_t t = 5000000000LL;
  verdict(FrameVerdict::Discard, judge_frame(t - 1, t, 1, 8));
  verdict(FrameVerdict::Use, judge_frame(t, t, 1, 8));
}
static void test_parse_framesize() {
  FrameSize s = FrameSize::Uxga;
  TEST_ASSERT_TRUE(parse_framesize("svga", s));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(FrameSize::Svga), static_cast<int>(s));
  TEST_ASSERT_TRUE(parse_framesize("uxga", s));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(FrameSize::Uxga), static_cast<int>(s));
  const char* bad[] = {"", "vga", "UXGA", "uxga ", "13", nullptr};
  for (const char* b : bad) {
    s = FrameSize::Svga;
    TEST_ASSERT_FALSE(parse_framesize(b, s));
    TEST_ASSERT_EQUAL_INT(static_cast<int>(FrameSize::Svga), static_cast<int>(s));  // 変えない
  }
}
static void test_parse_quality() {
  int q = 0;
  TEST_ASSERT_TRUE(parse_quality("4", q));
  TEST_ASSERT_EQUAL_INT(4, q);
  TEST_ASSERT_TRUE(parse_quality("63", q));
  TEST_ASSERT_EQUAL_INT(63, q);
  const char* bad[] = {"", "3", "64", "-5", "+10", " 10", "10 ", "10a", "abc", "0x10", "1e1",
                       "4294967306", "99999999999999999999", nullptr};
  for (const char* b : bad) {
    q = 20;
    TEST_ASSERT_FALSE(parse_quality(b, q));
    TEST_ASSERT_EQUAL_INT(20, q);  // 変えない
  }
}

int main() {
  UNITY_BEGIN();
  RUN_TEST(test_frame_before_request_is_discarded);
  RUN_TEST(test_frame_at_or_after_request_is_used);
  RUN_TEST(test_gives_up_at_limit_but_fresh_last_frame_is_used);
  RUN_TEST(test_time_beyond_32bit_us);
  RUN_TEST(test_parse_framesize);
  RUN_TEST(test_parse_quality);
  return UNITY_END();
}
