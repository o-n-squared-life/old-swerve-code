#pragma once
#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>
#include <tr/steering.hpp>
#include <cmath>
#include <cstdint>

#ifndef SWERVE_COMMISSIONED
#define SWERVE_COMMISSIONED 0
#endif
namespace robot {
constexpr bool kCommissioned = SWERVE_COMMISSIONED == 1;
constexpr uint32_t kPeriodMs = 20;
constexpr uint32_t kJoystickTimeoutMs = 150;
constexpr uint8_t kHome = 1u << 2; // application-specific command extension, not a library protocol flag
constexpr uint32_t kArmButton = 0x01, kSpeedButton = 0x04;
constexpr float kRadius = 0.25f; // original active Teensy radius, NOT unused config ROBOT_RADIUS
// Chassis front rotated 180 degrees. ID order and reed/encoder zero are unchanged.
constexpr float kLegacyZeroOffsetRad = tr::kPi;
constexpr tr::ModuleGeometry kGeometry[3] = {
  {-kRadius,0,kLegacyZeroOffsetRad}, // ID1: rear, Serial5
  {kRadius*0.5f,-kRadius*0.8660254f,kLegacyZeroOffsetRad}, // ID2: front-right, Serial3
  {kRadius*0.5f,kRadius*0.8660254f,kLegacyZeroOffsetRad} // ID3: front-left, Serial4
};
constexpr float kNominalFullSpeed = 8.4f * 0.85f * tr::kPi * 0.0985f;
constexpr float kBenchMaxSpeed = 0.65f; // uncalibrated conservative command cap
constexpr float kMaxDrivePwm = 80.0f;
constexpr float kSteeringCounts = 320.0f; // legacy A-rising counts per mechanical revolution; VERIFY
constexpr float kDriveAlignDeg = 8.0f;
inline float to_rad(float deg) { return deg * tr::kPi / 180.0f; }
inline float to_deg(float rad) { return rad * 180.0f / tr::kPi; }
inline float axis(int raw) {
  if (raw < 0 || raw > 255) return 0;
  const int d = raw - 128;
  if (d > -15 && d < 15) return 0;
  return d < 0 ? float(d)/128.0f : float(d)/127.0f;
}
inline float drive_pwm(float target, float error_deg) {
  if (!std::isfinite(target) || !std::isfinite(error_deg) ||
      std::fabs(error_deg) > kDriveAlignDeg || std::fabs(target) > kBenchMaxSpeed+1e-5f) return 0;
  const float pwm = target * 255.0f / kNominalFullSpeed;
  return pwm > kMaxDrivePwm ? kMaxDrivePwm : pwm < -kMaxDrivePwm ? -kMaxDrivePwm : pwm;
}
inline bool command_valid(const tr::Packet& p, uint8_t id) {
  if (p.type != tr::MsgType::kModuleCommand || p.module_id != id || !p.session ||
      !std::isfinite(p.steer_rad) || !std::isfinite(p.drive_mps) ||
      std::fabs(p.steer_rad) > tr::kPi+1e-5f || std::fabs(p.drive_mps) > kBenchMaxSpeed+1e-5f)
    return false;
  if (p.flags != tr::kCmdNone && p.flags != tr::kCmdEnable &&
      p.flags != tr::kCmdClearFault && p.flags != kHome) return false;
  return p.flags == tr::kCmdEnable || p.drive_mps == 0;
}
inline bool handshake(const tr::Packet& p,uint8_t id) {
  return command_valid(p,id) && p.flags == tr::kCmdNone && p.drive_mps == 0;
}
} // namespace robot
