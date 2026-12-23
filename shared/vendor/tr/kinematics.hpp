#pragma once

#include <cmath>
#include <cstddef>
#include <limits>

namespace tr {

constexpr float kPi = 3.14159265358979323846f;

struct Twist2D {
  float vx;  // m/s (+maju)
  float vy;  // m/s (+kiri)
  float wz;  // rad/s (+CCW)
};

struct ModuleGeometry {
  float x;          // meter dari pusat rotasi (+maju)
  float y;          // meter dari pusat rotasi (+kiri)
  float zero_rad;   // offset nol AS5600 (rad)
};

struct ModuleTarget {
  float speed_mps;
  float steer_rad;
};

inline float wrap_angle(float rad) {
  if (!std::isfinite(rad)) return std::numeric_limits<float>::quiet_NaN();
  if (rad >= -kPi && rad <= kPi) return rad;
  rad = std::fmod(rad, 2.0f * kPi);
  if (rad > kPi) rad -= 2.0f * kPi;
  if (rad < -kPi) rad += 2.0f * kPi;
  return rad;
}

class SwerveKinematics3 {
 public:
  explicit SwerveKinematics3(const ModuleGeometry (&geom)[3]) {
    for (size_t i = 0; i < 3; ++i) {
      geom_[i] = geom[i];
    }
  }

  // Reset once after homing, disarm or a change of module calibration.
  void reset_optimization() const { for (auto& f : flipped_) f = false; }

  // Stateful per-module Schmitt trigger; one instance per chassis.
  // Hitung target 3 modul + optimasi rotasi terpendek (dengan histeresis)
  void inverse(const Twist2D& cmd, const float (&current_steer_rad)[3],
               ModuleTarget (&out)[3], float max_wheel_mps,
               float flip_hysteresis_rad = 0.087f /* ~5 deg */) const {
    const auto stop = [&]() {
      for (size_t i = 0; i < 3; ++i)
        out[i] = {0.0f, std::isfinite(current_steer_rad[i]) ?
                         wrap_angle(current_steer_rad[i]) : 0.0f};
    };
    if (!std::isfinite(max_wheel_mps) || max_wheel_mps <= 0 ||
        !std::isfinite(cmd.vx) || !std::isfinite(cmd.vy) ||
        !std::isfinite(cmd.wz) || !std::isfinite(flip_hysteresis_rad) ||
        flip_hysteresis_rad < 0 || flip_hysteresis_rad >= kPi * 0.5f) {
      stop(); return;
    }
    for (size_t i = 0; i < 3; ++i) {
      if (!std::isfinite(geom_[i].x) || !std::isfinite(geom_[i].y) ||
          !std::isfinite(geom_[i].zero_rad) || !std::isfinite(current_steer_rad[i])) {
        stop(); return;
      }
    }
    float max_speed = 0.0f;
    bool next_flipped[3] = {flipped_[0], flipped_[1], flipped_[2]};

    for (size_t i = 0; i < 3; ++i) {
      // REP-103: v_i = v + omega x r_i
      const float vix = cmd.vx - cmd.wz * geom_[i].y;
      const float viy = cmd.vy + cmd.wz * geom_[i].x;
      const float speed = std::hypot(vix, viy);

      if (!std::isfinite(speed)) { stop(); return; }
      if (speed < 1e-4f) {
        // Hold sudut terakhir saat perintah nol
        out[i].speed_mps = 0.0f;
        out[i].steer_rad = wrap_angle(current_steer_rad[i]);
        continue;
      }

      const float desired_angle = wrap_angle(std::atan2(viy, vix) - wrap_angle(geom_[i].zero_rad));
      const float delta = wrap_angle(desired_angle - wrap_angle(current_steer_rad[i]));

      const float a = std::fabs(delta);
      if (a > kPi * 0.5f + flip_hysteresis_rad) next_flipped[i] = true;
      else if (a < kPi * 0.5f - flip_hysteresis_rad) next_flipped[i] = false;
      if (next_flipped[i]) {
        out[i].speed_mps = -speed;
        out[i].steer_rad = wrap_angle(desired_angle + kPi);
      } else {
        out[i].speed_mps = speed;
        out[i].steer_rad = desired_angle;
      }

      if (std::fabs(out[i].speed_mps) > max_speed) {
        max_speed = std::fabs(out[i].speed_mps);
      }
    }

    for (size_t i = 0; i < 3; ++i) flipped_[i] = next_flipped[i];
    // Desaturasi proporsional agar arah gerak tidak berubah saat melebihi batas
    if (max_speed > max_wheel_mps && max_wheel_mps > 0.0f) {
      const float scale = max_wheel_mps / max_speed;
      for (size_t i = 0; i < 3; ++i) {
        out[i].speed_mps *= scale;
      }
    }
  }

  // Least-squares twist badan dari ketiga vektor roda terukur.
  // Return false jika geometri tidak cukup untuk menentukan twist.
  bool forward(const ModuleTarget (&meas)[3], Twist2D& out) const {
    for (size_t i = 0; i < 3; ++i)
      if (!std::isfinite(geom_[i].x) || !std::isfinite(geom_[i].y) ||
          !std::isfinite(geom_[i].zero_rad) || !std::isfinite(meas[i].speed_mps) ||
          !std::isfinite(meas[i].steer_rad)) return false;
    float mx = 0.0f, my = 0.0f;
    for (size_t i = 0; i < 3; ++i) {
      mx += geom_[i].x / 3.0f;
      my += geom_[i].y / 3.0f;
    }

    // Relatif terhadap centroid, translasi dan rotasi menjadi saling lepas
    float vx = 0.0f, vy = 0.0f, num = 0.0f, den = 0.0f;
    for (size_t i = 0; i < 3; ++i) {
      const float angle = wrap_angle(meas[i].steer_rad) + wrap_angle(geom_[i].zero_rad);
      const float wx = meas[i].speed_mps * std::cos(angle);
      const float wy = meas[i].speed_mps * std::sin(angle);
      const float rx = geom_[i].x - mx;
      const float ry = geom_[i].y - my;
      vx += wx / 3.0f;
      vy += wy / 3.0f;
      num += rx * wy - ry * wx;
      den += rx * rx + ry * ry;
    }
    if (!(den > 1e-6f) || !std::isfinite(den)) return false;

    const float wz = num / den;
    const Twist2D candidate{vx + wz * my, vy - wz * mx, wz};
    if (!std::isfinite(candidate.vx) || !std::isfinite(candidate.vy) ||
        !std::isfinite(candidate.wz)) return false;
    out = candidate;
    return true;
  }

 private:
  ModuleGeometry geom_[3]{};
  mutable bool flipped_[3]{};
};

}  // namespace tr