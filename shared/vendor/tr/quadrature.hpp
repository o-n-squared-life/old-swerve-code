#pragma once

// Encoder kuadratur 4x dan pengaman macet, tanpa I/O supaya bisa diuji di PC.

#include <cmath>
#include <cstdint>
#include <limits>

namespace tr {

// state = (A << 1) | B. Urutan maju: 00 -> 01 -> 11 -> 10 -> 00.
// Return +1 / -1 / 0. Lompat dua state sekaligus (A dan B berubah bersamaan)
// tidak valid: tidak dihitung.
inline int8_t quadrature_step(uint8_t prev, uint8_t now) {
  static const int8_t kTable[16] = {0, +1, -1, 0, -1, 0, 0, +1,
                                    +1, 0, 0, -1, 0, -1, +1, 0};
  return kTable[((prev & 3u) << 2) | (now & 3u)];
}

// Dipanggil dari ISR pada setiap perubahan pin A atau B.
class QuadratureCounter {
 public:
  void reset(uint8_t state) {
    prev_ = state & 3u;
    ticks_ = 0;
    invalid_ = 0;
  }

  void update(uint8_t state) {
    const uint8_t now = state & 3u;
    if (now == prev_) return;
    if (((prev_ ^ now) & 3u) == 3u) {
      ++invalid_;  // lompat 2 state: noise atau ISR terlambat
    } else {
      const int8_t d = quadrature_step(prev_, now);
      ticks_ += static_cast<uint32_t>(d);  // defined modulo 2^32
    }
    prev_ = now;
  }

  int32_t ticks() const { return signed_ticks(ticks_); }
  static int32_t signed_ticks(uint32_t v) {
    return v <= 0x7fffffffu ? static_cast<int32_t>(v) : -1 - static_cast<int32_t>(~v);
  }
  uint32_t invalid() const { return invalid_; }

 private:
  volatile uint8_t prev_ = 0;
  volatile uint32_t ticks_ = 0;
  volatile uint32_t invalid_ = 0;
};

// Tick 4x -> derajat roda. ticks_per_rev <= 0 berarti belum dikalibrasi (0 derajat).
inline float ticks_to_deg(int32_t ticks, float ticks_per_rev, float sign) {
  if (!(ticks_per_rev > 0.0f) || !std::isfinite(ticks_per_rev) || !std::isfinite(sign)) return 0.0f;
  return static_cast<float>(ticks) * 360.0f / ticks_per_rev * sign;
}

// Mendeteksi posisi yang tidak bergerak selama time_ms (encoder mati, motor
// macet, arah salah). time_ms = 0 mematikan pengaman.
class StallWatch {
 public:
  StallWatch(float min_move_deg, uint32_t time_ms)
      : min_move_deg_(min_move_deg), time_ms_(time_ms) {}

  void reset(uint32_t now_ms, float pos_deg) {
    ref_deg_ = pos_deg;
    since_ms_ = now_ms;
    tripped_ = false;
  }

  bool update(uint32_t now_ms, float pos_deg) {
    if (tripped_ || time_ms_ == 0) return tripped_;
    if (!std::isfinite(pos_deg) || !std::isfinite(ref_deg_) || !std::isfinite(min_move_deg_) || min_move_deg_ <= 0) return tripped_ = true;
    if (std::fabs(pos_deg - ref_deg_) >= min_move_deg_) {
      ref_deg_ = pos_deg;
      since_ms_ = now_ms;
    } else if ((now_ms - since_ms_) >= time_ms_) {
      tripped_ = true;
    }
    return tripped_;
  }

  bool tripped() const { return tripped_; }

 private:
  float min_move_deg_;
  uint32_t time_ms_;
  float ref_deg_ = 0.0f;
  uint32_t since_ms_ = 0;
  bool tripped_ = false;
};

}  // namespace tr
