#pragma once
#include <algorithm>
#include <cmath>

namespace tr {
// Gains in output units per error, error-second, and error/second.
struct PidConfig {
  float kp = 0, ki = 0, kd = 0;
  float output_min = -255, output_max = 255;
  float derivative_tau_s = 0.02f;
  float max_dt_s = 0.1f;
};

class Pid {
 public:
  explicit Pid(const PidConfig& cfg = {}) : cfg_(cfg) {}
  void reset() { i_ = d_ = previous_ = 0; initialized_ = false; }
  void reset_integral() { i_ = 0; }
  float integral_output() const { return i_; }
  bool valid_config() const {
    return std::isfinite(cfg_.kp) && std::isfinite(cfg_.ki) && std::isfinite(cfg_.kd) &&
      std::isfinite(cfg_.output_min) && std::isfinite(cfg_.output_max) &&
      cfg_.output_min <= 0 && cfg_.output_max >= 0 && cfg_.output_min < cfg_.output_max &&
      std::isfinite(cfg_.derivative_tau_s) && cfg_.derivative_tau_s >= 0 &&
      std::isfinite(cfg_.max_dt_s) && cfg_.max_dt_s > 0;
  }
  // False means output is zero and controller state is reset; caller must inhibit motor.
  bool update(float target, float measured, float dt_s, float& out) {
    out = 0;
    if (!valid_config() || !std::isfinite(target) || !std::isfinite(measured) ||
        !std::isfinite(dt_s) || dt_s <= 0 || dt_s > cfg_.max_dt_s) { reset(); return false; }
    const float e = target - measured;
    const float p = cfg_.kp * e;
    const float rate = initialized_ ? -(measured - previous_) / dt_s : 0;
    const float alpha = cfg_.derivative_tau_s == 0 ? 1 : dt_s / (cfg_.derivative_tau_s + dt_s);
    const float d = cfg_.kd == 0 ? 0 : d_ + alpha * (rate - d_);
    const float step = cfg_.ki * e * dt_s;
    const float proposed = i_ + step;
    const float base = p + cfg_.kd * d;
    const float candidate = base + proposed;
    if (!std::isfinite(e) || !std::isfinite(d) || !std::isfinite(proposed) ||
        !std::isfinite(base) || !std::isfinite(candidate)) { reset(); return false; }
    // Conditional integration: allow motion toward the linear region, not into saturation.
    if (!((candidate > cfg_.output_max && step > 0) ||
          (candidate < cfg_.output_min && step < 0))) {
      i_ = std::clamp(proposed, cfg_.output_min, cfg_.output_max);
    } else {
      // Integrate at most to the reachable boundary, avoiding a dead zone for I-only control.
      if (step > 0 && base + i_ < cfg_.output_max)
        i_ = std::clamp(cfg_.output_max - base, i_, cfg_.output_max);
      if (step < 0 && base + i_ > cfg_.output_min)
        i_ = std::clamp(cfg_.output_min - base, cfg_.output_min, i_);
    }
    const float u = base + i_;
    if (!std::isfinite(u)) { reset(); return false; }
    out = std::clamp(u, cfg_.output_min, cfg_.output_max);
    d_ = d; previous_ = measured; initialized_ = true; return true;
  }
 private:
  PidConfig cfg_;
  float i_ = 0, d_ = 0, previous_ = 0;
  bool initialized_ = false;
};
} // namespace tr
