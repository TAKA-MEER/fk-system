#pragma once
// 先端カメラ（試し撮り）の判定と値の読み取り。Arduino に依存しない。
// DetailedDesign-tipcam.md §3。
#include <cstdint>

namespace tipcam {

enum class FrameVerdict { Use, Discard, GiveUp };
enum class FrameSize { Svga, Uxga };

// frame_us：このフレームの始まり（起動からの us）。request_us：依頼を受けた時刻。
// tried：このフレームを含めて受け取った枚数（1 から）。try_max：待つ上限。
// フレームが依頼より前なら捨てる。try_max 枚まで待っても得られなければ断念。
FrameVerdict judge_frame(int64_t frame_us, int64_t request_us, int tried, int try_max);

// "svga" / "uxga"（小文字のみ、空白なし）。読めなければ out を変えずに false。
bool parse_framesize(const char* s, FrameSize& out);

// "4".."63"（符号・空白・16進・浮動小数点なし、オーバーフローなし）。読めなければ out を変えずに false。
bool parse_quality(const char* s, int& out);

}  // namespace tipcam
