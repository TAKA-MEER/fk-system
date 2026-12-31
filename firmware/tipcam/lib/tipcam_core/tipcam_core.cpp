#include "tipcam_core.h"

#include <cstdlib>
#include <cerrno>
#include <cstring>

namespace tipcam {

FrameVerdict judge_frame(int64_t frame_us, int64_t request_us, int tried, int try_max) {
  if (frame_us >= request_us) {
    return FrameVerdict::Use;
  }
  if (tried >= try_max) {
    return FrameVerdict::GiveUp;
  }
  return FrameVerdict::Discard;
}

bool parse_framesize(const char* s, FrameSize& out) {
  if (s == nullptr) {
    return false;
  }
  if (std::strcmp(s, "svga") == 0) {
    out = FrameSize::Svga;
    return true;
  }
  if (std::strcmp(s, "uxga") == 0) {
    out = FrameSize::Uxga;
    return true;
  }
  return false;
}

bool parse_quality(const char* s, int& out) {
  if (s == nullptr) {
    return false;
  }
  if (*s == '\0') {
    return false;
  }
  for (const char* p = s; *p != '\0'; ++p) {
    if (*p < '0' || *p > '9') {
      return false;
    }
  }
  errno = 0;
  char* end = nullptr;
  long long v = std::strtoll(s, &end, 10);
  if (errno != 0 || end == s || *end != '\0') {
    return false;
  }
  if (v < 4 || v > 63) {
    return false;
  }
  out = static_cast<int>(v);
  return true;
}

}  // namespace tipcam
