#include "range_gp2y0e03.h"

Gp2y0e03Reading gp2y0e03_from_registers(uint8_t hi, uint8_t lo, uint8_t shift_reg) {
  Gp2y0e03Reading out;
  // 0x35 の下位ビットがシフト n（1 か 2）
  const int n = shift_reg & 0x03;
  if (n != 1 && n != 2) {
    return out;
  }
  // 0x5E = Distance[11:4]、0x5F の下位 4 ビット = Distance[3:0]（上位 4 ビットは捨てる）
  const int distance = static_cast<int>(hi) * 16 + (lo & 0x0F);
  const double cm = static_cast<double>(distance) / 16.0 / static_cast<double>(1 << n);
  const double mm = cm * 10.0;
  if (mm < 40.0 || mm > 500.0) {
    return out;  // 測れる範囲（4〜50 cm）の外は「無し」§12.1
  }
  out.valid = true;
  out.mm = mm;
  return out;
}
