#include <Arduino.h>
#include <USBHost_t36.h>
#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>
#include <tr/link_safety.hpp>
#include <robot_config.hpp>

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

void receive(uint32_t now) {
  for (uint8_t i=0;i<3;++i) {
    for(unsigned count=0; count<128 && ports[i]->available();++count) {
      tr::Packet p;
      if (!parsers[i].feed(static_cast<uint8_t>(ports[i]->read()),p)) continue;
      if (std::fabs(p.steer_rad)>tr::kPi+1e-5f) continue;
      if (!feedback_gates[i].accept(p,now,tr::MsgType::kModuleFeedback,i+1)) continue;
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
    const uint32_t next=joystick.getButtons();
    const bool valid=x>=0 && x<=255 && y>=0 && y<=255 && w>=0 && w<=255;
    if(valid) {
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
      seen_report=false; rearm_edge=false;
    }
    joystick.joystickDataClear();
  }
  if(!joystick) { seen_report=false; rearm_edge=false; }
  if(!session) return;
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
  if(now-last_send<robot::kPeriodMs) return;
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
}
