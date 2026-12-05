// 距離計 GP2Y0E03 のレジスタの読みから距離を求める純関数。
// 式は GP2Y0E03 のアプリケーションノートのとおり（DetailedDesign-arm.md §12.1）。
// Arduino.h は include しない。
#pragma once

#include <cstdint>

struct Gp2y0e03Reading {
  bool valid = false;  // 測れる範囲内か（範囲外は「無し」§12.1）
  double mm = 0.0;     // 距離（mm）。valid のときだけ意味がある
};

// hi はレジスタ 0x5E（Distance[11:4]）、lo は 0x5F（Distance[3:0]。上位 4 ビットは捨てる）、
// shift_reg は 0x35（シフト n。下位ビットで 1 か 2。既定 2）。
// 距離 [cm] = (Distance[11:4] × 16 + Distance[3:0]) / 16 / 2^n
// 測れる範囲は 4〜50 cm（40〜500 mm）。その外は valid=false。
Gp2y0e03Reading gp2y0e03_from_registers(uint8_t hi, uint8_t lo, uint8_t shift_reg);
