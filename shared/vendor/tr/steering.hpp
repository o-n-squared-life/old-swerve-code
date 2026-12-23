#pragma once

// Logika steering modul tanpa I/O, supaya bisa diuji di PC.

#include <cmath>
#include <cstdint>

namespace tr {

// Bungkus sudut derajat ke [-180, 180]
inline float wrap_deg(float deg) {
  float r = std::fmod(deg, 360.0f);
  if (r > 180.0f) r -= 360.0f;
  if (r < -180.0f) r += 360.0f;
  return r;
}

// Kontrol P dengan deadband; hasil dalam PWM -255..255
inline float steer_pwm(float error_deg, float kp, float deadband_deg,
                       float min_pwm) {
  if (!std::isfinite(error_deg) || !std::isfinite(kp) || !std::isfinite(deadband_deg) ||
      !std::isfinite(min_pwm) || kp <= 0 || deadband_deg < 0 || min_pwm < 0) return 0.0f;
  if (std::fabs(error_deg) <= deadband_deg) return 0.0f;
  float pwm = kp * error_deg;
  if (std::fabs(pwm) < min_pwm) pwm = std::copysign(min_pwm, error_deg);
  if (pwm > 255.0f) pwm = 255.0f;
  if (pwm < -255.0f) pwm = -255.0f;
  return pwm;
}

// Homing reed switch: selalu berhenti di tepi yang sama (tidak aktif -> aktif).
class ReedHoming {
 public:
  enum class State : uint8_t { kIdle, kLeaving, kSeeking, kDone, kFailed };

  static constexpr uint32_t kDebounceMs = 3;

  explicit ReedHoming(uint32_t timeout_ms) : timeout_ms_(timeout_ms) {}

  State update(uint32_t now_ms, bool reed_active) {
    if (state_ == State::kDone || state_ == State::kFailed) return state_;
    if (timeout_ms_ == 0) return state_ = State::kFailed;
    if (state_ == State::kIdle) {
      start_ms_ = now_ms;
      change_ms_ = now_ms;
      raw_ = stable_ = reed_active;
      state_ = reed_active ? State::kLeaving : State::kSeeking;
      return state_;
    }
    if ((now_ms - start_ms_) >= timeout_ms_) return state_ = State::kFailed;
    if (reed_active != raw_) {
      raw_ = reed_active;
      change_ms_ = now_ms;
    }
    if ((now_ms - change_ms_) >= kDebounceMs) stable_ = raw_;

    if (state_ == State::kLeaving && !stable_) {
      state_ = State::kSeeking;
    } else if (state_ == State::kSeeking && stable_) {
      state_ = State::kDone;
    }
    return state_;
  }

  void abort() { state_ = State::kFailed; }

  // True selama motor steering harus berputar
  bool rotating() const {
    return state_ == State::kLeaving || state_ == State::kSeeking;
  }
  State state() const { return state_; }

 private:
  uint32_t timeout_ms_;
  uint32_t start_ms_ = 0;
  uint32_t change_ms_ = 0;
  bool raw_ = false;
  bool stable_ = false;
  State state_ = State::kIdle;
};

// Pengaman steering berputar terus (arah motor terbalik, gear lepas, magnet
// geser): error besar terlalu lama -> latch sampai reset.
class SteerGuard {
 public:
  SteerGuard(float error_deg, uint32_t time_ms)
      : error_deg_(error_deg), time_ms_(time_ms) {}

  static constexpr uint32_t kSettleMs = 100;

  // time_ms = 0 mematikan pengaman
  bool update(uint32_t now_ms, float error_deg) {
    if (tripped_ || time_ms_ == 0) return tripped_;
    if (!std::isfinite(error_deg) || !std::isfinite(error_deg_) || error_deg_ < 0) return tripped_ = true;
    if (std::fabs(error_deg) <= error_deg_) {
      // Harus menetap; sudut yang hanya lewat sekilas tidak mereset hitungan
      if (!settling_) {
        settling_ = true;
        settle_ms_ = now_ms;
      } else if ((now_ms - settle_ms_) >= kSettleMs) {
        active_ = false;
      }
      return tripped_;
    }
    settling_ = false;
    if (!active_) {
      active_ = true;
      since_ms_ = now_ms;
    } else if ((now_ms - since_ms_) >= time_ms_) {
      tripped_ = true;
    }
    return tripped_;
  }

  void pause() { active_ = settling_ = false; }  // saat output mati
  bool tripped() const { return tripped_; }

 private:
  float error_deg_;
  uint32_t time_ms_;
  uint32_t since_ms_ = 0;
  uint32_t settle_ms_ = 0;
  bool settling_ = false;
  bool active_ = false;
  bool tripped_ = false;
};

}  // namespace tr
