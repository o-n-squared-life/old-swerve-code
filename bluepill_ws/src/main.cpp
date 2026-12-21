#include <Arduino.h>
#include <Serial.h>
#include "config.h"
#include <robot_config.hpp>
#include <bench_telemetry.hpp>
#include <tr/quadrature.hpp>
#include <tr/pid.hpp>
#include <tr/output_safety.hpp>

#ifndef MODULE_ID
#define MODULE_ID 1
#endif
#ifndef SWERVE_ESTOP_PIN
#define SWERVE_ESTOP_PIN -1
#endif
static_assert(MODULE_ID>=1 && MODULE_ID<=3,"MODULE_ID must be 1..3");
#ifndef STEERING_ENCODER_SIGN
#define STEERING_ENCODER_SIGN 1
#endif
static_assert(STEERING_ENCODER_SIGN==1 || STEERING_ENCODER_SIGN==-1,"invalid sign");
namespace {
Uart serial1(PB7, PB6); // STM32duino RX, TX
tr::QuadratureCounter encoder;
tr::ReedHoming homing(8000);
tr::SteerGuard guard(40.0f,2000);
tr::Pid steering({5.0f,0,0,-255,255,0.02f,0.1f}); // preserve old P gain
tr::SequenceGate gate;
tr::StreamParser parser;
tr::Packet command;
uint32_t session=0, fb_seq=0,last_fb=0,last_control=0,prev_ticks=0,prev_invalid=0;
float angle_deg=0;
uint8_t fault=tr::kFaultUnhomed;
bool homed=false;
robot::BenchTelemetry telemetry;
uint32_t rx_bytes=0, decoded_frames=0, accepted_frames=0;

uint8_t encoder_state() {
  return (digitalRead(MOTOR1_ENCODER_A)==HIGH?2:0) |
         (digitalRead(MOTOR1_ENCODER_B)==HIGH?1:0);
}
void encoder_isr() { encoder.update(encoder_state()); }
void motor(int a,int b,float pwm) {
  if(!std::isfinite(pwm)) pwm=0;
  if(pwm>0) { analogWrite(b,0); analogWrite(a,static_cast<int>(pwm>255?255:pwm)); }
  else if(pwm<0) { analogWrite(a,0); analogWrite(b,static_cast<int>(pwm<-255?255:-pwm)); }
  else { analogWrite(a,0); analogWrite(b,0); }
}
void stop() { motor(MOTOR1_IN_A,MOTOR1_IN_B,0); motor(MOTOR2_IN_A,MOTOR2_IN_B,0); steering.reset(); guard.pause(); }
bool estop_clear() {
#if SWERVE_ESTOP_PIN == -1
  return false;
#else
  return digitalRead(SWERVE_ESTOP_PIN)==LOW; // NC contact to ground, open = stop
#endif
}
bool qualified() { return robot::kCommissioned && SWERVE_ESTOP_PIN!=-1; }
void sample_angle() {
  noInterrupts();
  const uint32_t ticks=static_cast<uint32_t>(encoder.ticks());
  const uint32_t invalid=encoder.invalid();
  interrupts();
  const int32_t delta=tr::QuadratureCounter::signed_ticks(ticks-prev_ticks);
  prev_ticks=ticks;
  angle_deg=tr::wrap_deg(angle_deg+float(delta)*STEERING_ENCODER_SIGN*360.0f/robot::kSteeringCounts);
  // A missed transition invalidates incremental position; reset/rehome required.
  if(invalid!=prev_invalid || !std::isfinite(angle_deg)) fault=tr::kFaultSensor;
  prev_invalid=invalid;
}
void receive(uint32_t now) {
  for(unsigned count=0;count<128 && serial1.available();++count) {
    tr::Packet p;
    ++rx_bytes;
    if(!parser.feed(static_cast<uint8_t>(serial1.read()),p)) continue;
    ++decoded_frames;
    if(!robot::command_valid(p,MODULE_ID)) continue;
    if(!session) {
      if(!robot::handshake(p,MODULE_ID)) continue;
      session=p.session; gate.bind(session);
    }
    if(!gate.accept(p,now,tr::MsgType::kModuleCommand,MODULE_ID)) continue;
    ++accepted_frames;
    command=p;
    if(p.flags==tr::kCmdClearFault && fault==tr::kFaultWatchdog && homed && estop_clear() && qualified())
      fault=tr::checked_fault_after_clear(fault,homed,true,true);
  }
}
void feedback(uint32_t now) {
  if(!session || now-last_fb<robot::kPeriodMs) return;
  last_fb=now;
  tr::Packet p; p.type=tr::MsgType::kModuleFeedback; p.module_id=MODULE_ID;
  p.session=session; p.seq=++fb_seq; p.time_ms=now; p.flags=fault; p.steer_rad=robot::to_rad(angle_deg);
  // No drive encoder: these placeholder fields are NOT odometry data.
  p.drive_mps=0; p.drive_ticks=0;
  tr::EncodedFrame f; if(tr::encode_packet(p,f)) serial1.write(f.bytes,f.size);
}
void report(uint32_t now, bool fresh, bool clear) {
  // Bench is explicitly non-actuating; operational control is not modified.
  if (robot::kCommissioned) return;
  const char* estop = SWERVE_ESTOP_PIN == -1 ? "NOT_CONFIGURED" : clear ? "CLEAR" : "OPEN";
  telemetry.report(Serial, now,
    "[SLAVE %u] mode=BENCH motion=BLOCKED commissioned=NO estop=%s "
    "uart=%s rx_bytes=%lu decoded=%lu accepted=%lu session=%lu "
    "fault=%s homed=%s reed=%s angle_mdeg=%ld ticks=%ld invalid=%lu\n",
    static_cast<unsigned>(MODULE_ID), estop, robot::link_state(fresh, accepted_frames),
    static_cast<unsigned long>(rx_bytes), static_cast<unsigned long>(decoded_frames),
    static_cast<unsigned long>(accepted_frames), static_cast<unsigned long>(session),
    robot::fault_name(fault), robot::yes_no(homed), digitalRead(REED_SWITCH)==LOW ? "ACTIVE" : "OPEN",
    robot::milli(angle_deg), static_cast<long>(tr::QuadratureCounter::signed_ticks(prev_ticks)),
    static_cast<unsigned long>(prev_invalid));
}
} // namespace

void setup() {
  // Inhibit all three existing channels before enabling serial/interrupts.
  for(int i=0;i<NUM_MOTORS;++i) {
    pinMode(cw[i],OUTPUT); pinMode(ccw[i],OUTPUT); motor(cw[i],ccw[i],0);
  }
  pinMode(REED_SWITCH,INPUT_PULLUP);
#if SWERVE_ESTOP_PIN != -1
  pinMode(SWERVE_ESTOP_PIN,INPUT_PULLUP);
#endif
  pinMode(MOTOR1_ENCODER_A,INPUT); pinMode(MOTOR1_ENCODER_B,INPUT);
  encoder.reset(encoder_state());
  attachInterrupt(digitalPinToInterrupt(MOTOR1_ENCODER_A),encoder_isr,CHANGE);
  attachInterrupt(digitalPinToInterrupt(MOTOR1_ENCODER_B),encoder_isr,CHANGE);
  if (!robot::kCommissioned) Serial.begin(115200); // USB CDC, not PB7/PB6
  serial1.begin(115200); last_control=millis();
}
void loop() {
  const uint32_t now=millis();
  receive(now); sample_angle();
  const bool fresh=gate.fresh(now);
  const bool clear=estop_clear();
  if(homed && (!fresh || !clear)) fault=tr::fault_after_watchdog(fault,true,true);
  const bool home=command.flags==robot::kHome;
  const bool can_home=qualified() && clear && fresh && home && fault==tr::kFaultUnhomed;
  if(homing.rotating() && !can_home) { homing.abort(); fault=tr::kFaultSensor; }
  if(can_home && !homed) {
    const auto state=homing.update(now,digitalRead(REED_SWITCH)==LOW);
    if(state==tr::ReedHoming::State::kDone) { angle_deg=0; homed=true; fault=tr::kFaultNone; stop(); }
    else if(state==tr::ReedHoming::State::kFailed) { fault=tr::kFaultSensor; }
  }
  tr::OutputSafetyInput in;
  in.estop_clear=clear; in.configuration_qualified=qualified(); in.link_fresh=fresh;
  in.sensor_healthy=fault!=tr::kFaultSensor; in.homed=homed; in.homing_requested=home;
  in.homing_rotating=homing.rotating(); in.fault=fault; in.cmd_flags=command.flags;
  const auto permit=tr::output_permission(in);
  if(!permit.steering) { stop(); last_control=now; }
  else if(home) { motor(MOTOR2_IN_A,MOTOR2_IN_B,0); motor(MOTOR1_IN_A,MOTOR1_IN_B,-50); last_control=now; }
  else if(now-last_control>=5) {
    const float dt=float(now-last_control)*0.001f; last_control=now;
    const float error=tr::wrap_deg(robot::to_deg(command.steer_rad)-angle_deg);
    float pwm=0;
    if(guard.update(now,error) || !steering.update(angle_deg+error,angle_deg,dt,pwm)) {
      fault=tr::kFaultSensor; stop();
    } else {
      if(std::fabs(error)<=1.0f) { pwm=0; steering.reset_integral(); }
      motor(MOTOR1_IN_A,MOTOR1_IN_B,pwm);
      motor(MOTOR2_IN_A,MOTOR2_IN_B,permit.drive?robot::drive_pwm(command.drive_mps,error):0);
    }
  }
  feedback(now);
  report(now,fresh,clear);
}
