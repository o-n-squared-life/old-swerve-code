#pragma once

#include <cstdint>
#include <tr/quadrature.hpp>

namespace robot {

// Legacy 1x decoding: count only A rising, with B high positive.
// Observe both inputs on CHANGE to retain invalid-transition diagnostics.
class SteeringEncoder {
 public:
  void reset(uint8_t state) {
    prev_ = state & 3u;
    ticks_ = 0;
    invalid_ = 0;
  }

  void update(uint8_t state) {
    const uint8_t now = state & 3u;
    const uint8_t prev = prev_;
    if ((prev ^ now) == 3u) {
      ++invalid_;  // missed edge or noise; do not count it
    } else if (!(prev & 2u) && (now & 2u)) {
      if (now & 1u) ++ticks_;
      else --ticks_;
    }
    prev_ = now;
  }

  int32_t ticks() const { return tr::QuadratureCounter::signed_ticks(ticks_); }
  uint32_t invalid() const { return invalid_; }

 private:
  volatile uint8_t prev_ = 0;
  volatile uint32_t ticks_ = 0;
  volatile uint32_t invalid_ = 0;
};

}  // namespace robot
