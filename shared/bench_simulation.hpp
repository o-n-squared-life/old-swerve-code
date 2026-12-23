#pragma once
#include <robot_config.hpp>
#include <tr/pid.hpp>

namespace robot {
// Standalone virtual plant. No Packet, motor, GPIO or UART output API.
// All state is synthetic and must never qualify a real actuator.
class BenchSimulation {
 public:
  enum class State { Wait, Homing, Release, Ready, Armed };
  struct Module {
    float target_rad = 0, angle_rad = 0, speed_mps = 0, steering_pwm = 0, drive_pwm = 0;
  };

  const char* state_name() const {
    switch (state_) {
      case State::Wait: return "WAIT_HOME";
      case State::Homing: return "HOMING";
      case State::Release: return "RELEASE_ARM";
      case State::Ready: return "READY_ARM";
      case State::Armed: return "ARMED";
    }
    return "UNKNOWN";
  }
  const Module& module(unsigned i) const { return modules_[i]; }
  State state() const { return state_; }

  void update(uint32_t now, bool fresh, bool arm, float vx, float vy, float yaw, int level) {
    const bool neutral = vx == 0 && vy == 0 && yaw == 0;
    const bool valid = std::isfinite(vx) && std::isfinite(vy) && std::isfinite(yaw) &&
      std::fabs(vx) <= 1 && std::fabs(vy) <= 1 && std::fabs(yaw) <= 1 &&
      level >= 1 && level <= 3;
    const bool pressed = arm && !last_arm_;
    last_arm_ = arm;
    if (!fresh || !valid) {
      state_ = State::Wait;
      // Require a release after reconnect, even if the button is held.
      last_arm_ = true;
      released_ = false;
      stop();
      return;
    }
    if (!arm) released_ = true;
    switch (state_) {
      case State::Wait:
        if (pressed && released_ && neutral) { state_ = State::Homing; home_start_ = now; }
        break;
      case State::Homing:
        if (!arm || !neutral) state_ = State::Wait;
        else if (now - home_start_ >= 1000) {
          for (auto& m : modules_) m.angle_rad = 0;
          state_ = State::Release;
        }
        break;
      case State::Release:
        if (!arm) state_ = State::Ready;
        break;
      case State::Ready:
        if (pressed && neutral) { state_ = State::Armed; last_step_ = now; }
        break;
      case State::Armed:
        if (pressed) state_ = State::Ready; // virtual disarm
        break;
    }
    if (state_ != State::Armed) { stop(); return; }
    if (now - last_step_ < kPeriodMs) return;
    last_step_ = now;
    const float scale = kBenchMaxSpeed * float(level) / 3.0f;
    const float angles[3] = {modules_[0].angle_rad, modules_[1].angle_rad, modules_[2].angle_rad};
    tr::ModuleTarget targets[3]{};
    kin_.inverse({vx*scale,vy*scale,yaw*scale},angles,targets,kBenchMaxSpeed);
    constexpr float dt = float(kPeriodMs) / 1000.0f;
    for (unsigned i=0; i<3; ++i) {
      auto& m = modules_[i];
      m.target_rad = targets[i].steer_rad;
      m.speed_mps = targets[i].speed_mps;
      const float error = to_deg(tr::wrap_angle(m.target_rad - m.angle_rad));
      float pwm = 0;
      if (std::fabs(error) > 1.0f)
        pid_[i].update(to_deg(m.angle_rad)+error,to_deg(m.angle_rad),dt,pwm);
      else pid_[i].reset();
      m.steering_pwm = pwm;
      m.drive_pwm = robot::drive_pwm(m.speed_mps,error);
      // Idealized plant: full PWM corresponds to 180 deg/s. Not a measured motor model.
      float step = (pwm/255.0f)*180.0f*dt;
      if (std::fabs(step) > std::fabs(error)) step = error;
      m.angle_rad = tr::wrap_angle(m.angle_rad + to_rad(step));
    }
  }
 private:
  void stop() {
    kin_.reset_optimization();
    for (unsigned i=0; i<3; ++i) {
      pid_[i].reset();
      modules_[i].target_rad=modules_[i].angle_rad;
      modules_[i].speed_mps=modules_[i].steering_pwm=modules_[i].drive_pwm=0;
    }
  }
  State state_ = State::Wait;
  bool last_arm_ = false, released_ = false;
  uint32_t home_start_ = 0, last_step_ = 0;
  tr::SwerveKinematics3 kin_{kGeometry};
  tr::Pid pid_[3] = {tr::Pid({5,0,0,-255,255,0.02f,0.1f}),
                     tr::Pid({5,0,0,-255,255,0.02f,0.1f}),
                     tr::Pid({5,0,0,-255,255,0.02f,0.1f})};
  Module modules_[3]{};
};
} // namespace robot
