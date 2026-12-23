#include <Arduino.h>
#include <USBHost_t36.h>
#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>
#include <tr/link_safety.hpp>
#include <robot_config.hpp>
#include <bench_telemetry.hpp>
#include <bench_simulation.hpp>
#include <feedback_diagnostics.hpp>

USBHost usb;
USBHub hub1(usb);
USBHIDParser hid1(usb);
JoystickController joystick(usb);

namespace {
HardwareSerial* const ports[3] = {&Serial5, &Serial3, &Serial4}; // rear, front-right, front-left; unchanged physical UART/ID mapping
tr::SwerveKinematics3 kin(robot::kGeometry);
tr::DriveArming arming;
tr::StreamParser parsers[3];
tr::SequenceGate feedback_gates[3];
uint8_t faults[3] = {tr::kFaultUnknown,tr::kFaultUnknown,tr::kFaultUnknown};
float angles[3]{};
uint32_t session=0, sequence=0, last_report=0, last_send=0, buttons=0;
bool seen_report=false, rearm_edge=false;
int speed_level=1;
float vx=0, vy=0, yaw=0;
robot::BasicBenchTelemetry<2048> telemetry;
robot::BenchSimulation simulation;
uint32_t accepted_feedback[3]{}, received_bytes[3]{}, decoded_feedback[3]{};
robot::FeedbackDiagnostics diagnostics[3];
uint32_t joy_valid=0, joy_invalid=0;
int raw_x=0, raw_y=0, raw_w=0;

void receive(uint32_t now) {
  for (uint8_t i=0;i<3;++i) {
    for(unsigned count=0; count<128 && ports[i]->available();++count) {
      tr::Packet p;
      ++received_bytes[i];
      const uint8_t byte=static_cast<uint8_t>(ports[i]->read());
      if (!parsers[i].feed(byte,p)) {
        if (byte==tr::kCobsDelimiter) ++diagnostics[i].decode_failures;
        continue;
      }
      ++decoded_feedback[i];
      if (std::fabs(p.steer_rad)>tr::kPi+1e-5f ||
          !feedback_gates[i].accept(p,now,tr::MsgType::kModuleFeedback,i+1)) {
        diagnostics[i].reject(p,now,session,i+1);
        continue;
      }
      diagnostics[i].accepted(p);
      ++accepted_feedback[i];
      angles[i]=p.steer_rad; faults[i]=p.flags;
    }
  }
}
void send(uint32_t now, uint8_t flags, const tr::ModuleTarget (&targets)[3]) {
  ++sequence;
  for(uint8_t i=0;i<3;++i) {
    tr::Packet p;
    p.type=tr::MsgType::kModuleCommand; p.module_id=i+1; p.session=session;
    p.seq=sequence; p.time_ms=now; p.flags=flags;
    p.steer_rad=targets[i].steer_rad; p.drive_mps=targets[i].speed_mps;
    tr::EncodedFrame frame;
    if(tr::encode_packet(p,frame)) ports[i]->write(frame.bytes,frame.size);
  }
}
void report(uint32_t now) {
  if (robot::kCommissioned) return;
  const bool fresh=seen_report && now-last_report<=robot::kJoystickTimeoutMs;
  const auto& a=simulation.module(0);
  const auto& b=simulation.module(1);
  const auto& c=simulation.module(2);
  const auto& d1=diagnostics[0];
  const auto& d2=diagnostics[1];
  const auto& d3=diagnostics[2];
  telemetry.report(Serial, now,
    "[MASTER] mode=BENCH motion=BLOCKED commissioned=NO joystick=%s "
    "session=%lu vx_permille=%ld vy_permille=%ld yaw_permille=%ld "
    "M1=%s/%s/%lu/%lu/%lu M2=%s/%s/%lu/%lu/%lu M3=%s/%s/%lu/%lu/%lu\n"
    "[JOY] valid=%lu invalid=%lu raw_x=%d raw_y=%d raw_yaw=%d last_valid_age_ms=%ld\n"
    "[UART] module=1 port=Serial5 rejected=%lu decode_fail=%lu last_reject=%s rx_id=%u rx_session=%lu rx_type=%u rx_seq=%lu last_accept_seq=%lu reject_age_ms=%ld\n"
    "[UART] module=2 port=Serial3 rejected=%lu decode_fail=%lu last_reject=%s rx_id=%u rx_session=%lu rx_type=%u rx_seq=%lu last_accept_seq=%lu reject_age_ms=%ld\n"
    "[UART] module=3 port=Serial4 rejected=%lu decode_fail=%lu last_reject=%s rx_id=%u rx_session=%lu rx_type=%u rx_seq=%lu last_accept_seq=%lu reject_age_ms=%ld\n"
    "[SIM] virtual=%s physical=BLOCKED M1=%ld/%ld/%ld/%ld/%ld M2=%ld/%ld/%ld/%ld/%ld M3=%ld/%ld/%ld/%ld/%ld\n",
    fresh ? "FRESH" : joystick ? "WAIT_REPORT" : "DISCONNECTED",
    static_cast<unsigned long>(session), robot::milli(vx), robot::milli(vy), robot::milli(yaw),
    robot::link_state(feedback_gates[0].fresh(now),accepted_feedback[0]),robot::fault_name(faults[0]),
    static_cast<unsigned long>(received_bytes[0]),static_cast<unsigned long>(decoded_feedback[0]),static_cast<unsigned long>(accepted_feedback[0]),
    robot::link_state(feedback_gates[1].fresh(now),accepted_feedback[1]),robot::fault_name(faults[1]),
    static_cast<unsigned long>(received_bytes[1]),static_cast<unsigned long>(decoded_feedback[1]),static_cast<unsigned long>(accepted_feedback[1]),
    robot::link_state(feedback_gates[2].fresh(now),accepted_feedback[2]),robot::fault_name(faults[2]),
    static_cast<unsigned long>(received_bytes[2]),static_cast<unsigned long>(decoded_feedback[2]),static_cast<unsigned long>(accepted_feedback[2]),
    static_cast<unsigned long>(joy_valid),static_cast<unsigned long>(joy_invalid),raw_x,raw_y,raw_w,
    joy_valid ? static_cast<long>(now-last_report) : -1L,
    static_cast<unsigned long>(d1.rejected),static_cast<unsigned long>(d1.decode_failures),d1.reason,
    static_cast<unsigned>(d1.last_rejected.module_id),static_cast<unsigned long>(d1.last_rejected.session),
    static_cast<unsigned>(d1.last_rejected.type),static_cast<unsigned long>(d1.last_rejected.seq),
    static_cast<unsigned long>(d1.last_accepted_seq),d1.seen_rejected ? static_cast<long>(now-d1.rejected_at) : -1L,
    static_cast<unsigned long>(d2.rejected),static_cast<unsigned long>(d2.decode_failures),d2.reason,
    static_cast<unsigned>(d2.last_rejected.module_id),static_cast<unsigned long>(d2.last_rejected.session),
    static_cast<unsigned>(d2.last_rejected.type),static_cast<unsigned long>(d2.last_rejected.seq),
    static_cast<unsigned long>(d2.last_accepted_seq),d2.seen_rejected ? static_cast<long>(now-d2.rejected_at) : -1L,
    static_cast<unsigned long>(d3.rejected),static_cast<unsigned long>(d3.decode_failures),d3.reason,
    static_cast<unsigned>(d3.last_rejected.module_id),static_cast<unsigned long>(d3.last_rejected.session),
    static_cast<unsigned>(d3.last_rejected.type),static_cast<unsigned long>(d3.last_rejected.seq),
    static_cast<unsigned long>(d3.last_accepted_seq),d3.seen_rejected ? static_cast<long>(now-d3.rejected_at) : -1L,
    simulation.state_name(),
    robot::milli(robot::to_deg(a.target_rad)),robot::milli(robot::to_deg(a.angle_rad)),robot::milli(a.speed_mps),static_cast<long>(a.steering_pwm),static_cast<long>(a.drive_pwm),
    robot::milli(robot::to_deg(b.target_rad)),robot::milli(robot::to_deg(b.angle_rad)),robot::milli(b.speed_mps),static_cast<long>(b.steering_pwm),static_cast<long>(b.drive_pwm),
    robot::milli(robot::to_deg(c.target_rad)),robot::milli(robot::to_deg(c.angle_rad)),robot::milli(c.speed_mps),static_cast<long>(c.steering_pwm),static_cast<long>(c.drive_pwm));
}
} // namespace

void setup() {
  Serial.begin(115200);
  for (auto* p:ports) p->begin(115200);
  usb.begin();
}
void loop() {
  usb.Task();
  const uint32_t now=millis();
  if (joystick.available()) {
    const int x=joystick.getAxis(1), y=joystick.getAxis(0), w=joystick.getAxis(2);
    raw_x=x; raw_y=y; raw_w=w;
    const uint32_t next=joystick.getButtons();
    const bool valid=x>=0 && x<=255 && y>=0 && y<=255 && w>=0 && w<=255;
    if(valid) {
      ++joy_valid;
      const bool reconnect=!seen_report || now-last_report>robot::kJoystickTimeoutMs;
      rearm_edge |= !reconnect && (next & robot::kArmButton) && !(buttons & robot::kArmButton);
      if(!reconnect && (next & robot::kSpeedButton) && !(buttons & robot::kSpeedButton))
        speed_level=speed_level%3+1;
      buttons=next; vx=robot::axis(x); vy=robot::axis(y);
      yaw=-robot::axis(w); // preserve old joystick yaw polarity with REP-103 geometry
      last_report=now; seen_report=true;
      if(!session) {
        // Boot-scoped identifier, not cryptographic; module locks until reset.
        session=micros() ^ 0x53574552u; if(!session) session=1;
        for(auto& gate:feedback_gates) gate.bind(session);
      }
    } else {
      ++joy_invalid;
      seen_report=false; rearm_edge=false;
    }
    joystick.joystickDataClear();
  }
  if(!joystick) { seen_report=false; rearm_edge=false; }
  if (!robot::kCommissioned)
    simulation.update(now,seen_report && now-last_report<=robot::kJoystickTimeoutMs,
                      (buttons&robot::kArmButton)!=0,vx,vy,yaw,speed_level);
  if(!session) { report(now); return; }
  receive(now);
  const bool fresh=seen_report && now-last_report<=robot::kJoystickTimeoutMs;
  const bool neutral=vx==0 && vy==0 && yaw==0;
  bool all_fresh=true, all_good=true, any_unhomed=false, home_ok=true;
  for(uint8_t i=0;i<3;++i) {
    all_fresh &= feedback_gates[i].fresh(now);
    all_good &= faults[i]==tr::kFaultNone;
    any_unhomed |= faults[i]==tr::kFaultUnhomed;
    home_ok &= faults[i]==tr::kFaultUnhomed || faults[i]==tr::kFaultNone;
  }
  const bool home_request=robot::kCommissioned && fresh && neutral && all_fresh &&
                          any_unhomed && home_ok && (buttons&robot::kArmButton);
  const bool edge=rearm_edge && fresh && !any_unhomed && all_fresh;
  rearm_edge=false;
  arming.update(now,{!fresh || home_request,all_fresh&&all_good,neutral,edge,robot::kCommissioned});
  if(!arming.motion_allowed()) kin.reset_optimization();
  if(now-last_send<robot::kPeriodMs) { report(now); return; }
  last_send=now;
  tr::ModuleTarget targets[3]{};
  for(uint8_t i=0;i<3;++i) targets[i].steer_rad=angles[i];
  uint8_t flags=tr::kCmdNone;
  if(home_request) flags=robot::kHome;
  else if(arming.send_clear_fault()) flags=tr::kCmdClearFault;
  else if(arming.motion_allowed()) {
    flags=tr::kCmdEnable;
    const float scale=robot::kBenchMaxSpeed*float(speed_level)/3.0f;
    kin.inverse({vx*scale,vy*scale,yaw*scale},angles,targets,robot::kBenchMaxSpeed);
  }
  send(now,flags,targets);
  report(now);
}
