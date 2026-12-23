#include <cassert>
#include <cmath>
#include <limits>
#include <iostream>
#include <robot_config.hpp>
#include <bench_telemetry.hpp>
#include <bench_simulation.hpp>
#include <feedback_diagnostics.hpp>
#include <string>
#include <tr/output_safety.hpp>
#include <tr/quadrature.hpp>
#include <steering_encoder.hpp>
#include <tr/pid.hpp>

struct FakeUsb {
  bool connected=true;
  int capacity=0;
  std::string output;
  explicit operator bool() const { return connected; }
  int availableForWrite() { return capacity; }
  size_t write(const uint8_t* p, size_t n) {
    assert(n<=static_cast<size_t>(capacity) && n<=32);
    output.append(reinterpret_cast<const char*>(p),n);
    return n;
  }
};

int main() {
  robot::BenchTelemetry log;
  FakeUsb usb;
  log.report(usb, 500, "id=%d\n", 3);
  assert(usb.output.empty()); // no TX space: do not write or wait
  usb.capacity=3;
  log.report(usb, 501, "id=%d\n", 9);
  assert(usb.output=="id=");
  log.report(usb, 502, "id=%d\n", 9);
  assert(usb.output=="id=3\n"); // pending snapshot does not change
  log.report(usb, 999, "id=%d\n", 9);
  assert(usb.output=="id=3\n"); // rate limit
  usb.connected=false;
  log.report(usb, 1000, "id=%d\n", 8);
  assert(usb.output=="id=3\n");
  assert(std::string(robot::link_state(false,0))=="WAIT");
  assert(std::string(robot::link_state(false,1))=="STALE");
  assert(std::string(robot::link_state(true,1))=="FRESH");
  robot::BenchSimulation sim;
  using SimState = robot::BenchSimulation::State;
  sim.update(0,false,true,0,0,0,1);
  sim.update(20,true,true,0,0,0,1);
  assert(sim.state()==SimState::Wait); // held button after reconnect cannot start
  sim.update(40,true,false,0,0,0,1);
  sim.update(60,true,true,0,0,0,1);
  assert(sim.state()==SimState::Homing);
  sim.update(1060,true,true,0,0,0,1);
  assert(sim.state()==SimState::Release);
  sim.update(1080,true,false,0,0,0,1);
  assert(sim.state()==SimState::Ready);
  sim.update(1100,true,true,0,0,0,1);
  assert(sim.state()==SimState::Armed);
  sim.update(1120,true,false,1,0,0,3);
  for(unsigned i=0;i<3;++i) {
    assert(std::fabs(sim.module(i).speed_mps+robot::kBenchMaxSpeed)<1e-5f);
    assert(sim.module(i).drive_pwm<0);
  }
  sim.update(1140,true,false,0,1,0,3);
  assert(std::fabs(sim.module(0).steering_pwm)>0);
  assert(std::fabs(sim.module(0).angle_rad)>0);
  assert(sim.module(0).drive_pwm==0); // virtual alignment gating
  sim.update(1160,false,false,0,1,0,3);
  assert(sim.state()==SimState::Wait);
  for(unsigned i=0;i<3;++i) {
    assert(sim.module(i).speed_mps==0);
    assert(sim.module(i).steering_pwm==0);
    assert(sim.module(i).drive_pwm==0);
  }
  sim.update(1180,true,false,0,0,0,1);
  sim.update(1200,true,true,0,0,0,1);
  sim.update(1220,true,false,0,0,0,1);
  assert(sim.state()==SimState::Wait); // abort incomplete virtual homing
  // Observe actual gate results without changing the sequence/freshness rules.
  robot::FeedbackDiagnostics diag;
  tr::SequenceGate diagnostic_gate;
  diagnostic_gate.bind(123);
  tr::Packet feedback_packet;
  feedback_packet.type=tr::MsgType::kModuleFeedback;
  feedback_packet.module_id=1; feedback_packet.session=45; feedback_packet.seq=10;
  assert(!diagnostic_gate.accept(feedback_packet,10,tr::MsgType::kModuleFeedback,1));
  diag.reject(feedback_packet,10,123,1);
  assert(std::string(diag.reason)=="SESSION_MISMATCH" && diag.rejected==1);
  assert(diag.last_rejected.session==45 && !diagnostic_gate.fresh(10));
  feedback_packet.session=123; feedback_packet.module_id=2;
  assert(!diagnostic_gate.accept(feedback_packet,20,tr::MsgType::kModuleFeedback,1));
  diag.reject(feedback_packet,20,123,1);
  assert(std::string(diag.reason)=="ID_MISMATCH");
  feedback_packet.module_id=1; feedback_packet.type=tr::MsgType::kModuleCommand;
  assert(!diagnostic_gate.accept(feedback_packet,30,tr::MsgType::kModuleFeedback,1));
  diag.reject(feedback_packet,30,123,1);
  assert(std::string(diag.reason)=="TYPE_MISMATCH");
  feedback_packet.type=tr::MsgType::kModuleFeedback;
  feedback_packet.steer_rad=tr::kPi+0.1f;
  diag.reject(feedback_packet,40,123,1); // master's angle check, before the gate
  assert(std::string(diag.reason)=="ANGLE_RANGE" && !diagnostic_gate.fresh(40));
  feedback_packet.steer_rad=0;
  assert(diagnostic_gate.accept(feedback_packet,50,tr::MsgType::kModuleFeedback,1));
  diag.accepted(feedback_packet);
  assert(!diagnostic_gate.accept(feedback_packet,60,tr::MsgType::kModuleFeedback,1));
  diag.reject(feedback_packet,60,123,1);
  assert(std::string(diag.reason)=="SEQ_DUPLICATE");
  feedback_packet.seq=9;
  assert(!diagnostic_gate.accept(feedback_packet,70,tr::MsgType::kModuleFeedback,1));
  diag.reject(feedback_packet,70,123,1);
  assert(std::string(diag.reason)=="SEQ_OLD" && diag.rejected==6);
  assert(diag.last_accepted_seq==10 && !diagnostic_gate.fresh(171));
  assert(!robot::kCommissioned);
  assert(robot::axis(128)==0 && robot::axis(255)==1 && robot::axis(0)==-1);
  tr::SwerveKinematics3 k(robot::kGeometry); float measured[3]{}; tr::ModuleTarget t[3]{};
  k.inverse({.5f,0,0},measured,t,robot::kBenchMaxSpeed);
  // IDs retain physical serial wiring after a 180-degree chassis-frame rotation.
  assert(robot::kGeometry[0].x<0 && robot::kGeometry[0].y==0);
  assert(robot::kGeometry[1].x>0 && robot::kGeometry[1].y<0);
  assert(robot::kGeometry[2].x>0 && robot::kGeometry[2].y>0);
  for(auto m:t) assert(std::fabs(m.speed_mps+.5f)<1e-5f && std::fabs(m.steer_rad)<1e-5f);
  const tr::Twist2D cases[]={{.5f,0,0},{-.5f,0,0},{0,.5f,0},{0,-.5f,0},{0,0,1},{0,0,-1},{.2f,-.1f,.4f}};
  for(const auto& cmd:cases) {
    k.inverse(cmd,measured,t,robot::kBenchMaxSpeed);
    for(int i=0;i<3;++i) {
      const auto& g=robot::kGeometry[i];
      const float a=tr::wrap_angle(t[i].steer_rad+g.zero_rad);
      assert(std::fabs(t[i].speed_mps*std::cos(a)-(cmd.vx-cmd.wz*g.y))<1e-5f);
      assert(std::fabs(t[i].speed_mps*std::sin(a)-(cmd.vy+cmd.wz*g.x))<1e-5f);
    }
    tr::Twist2D recovered{};
    assert(k.forward(t,recovered));
    assert(std::fabs(recovered.vx-cmd.vx)<1e-5f &&
           std::fabs(recovered.vy-cmd.vy)<1e-5f &&
           std::fabs(recovered.wz-cmd.wz)<1e-5f);
  }
  k.inverse({0,0,0},measured,t,robot::kBenchMaxSpeed);
  for(auto m:t) assert(m.speed_mps==0);
  tr::Packet p; p.module_id=1;p.session=42;p.seq=1;p.flags=tr::kCmdNone;
  assert(robot::handshake(p,1) && !robot::handshake(p,2));
  p.flags=tr::kCmdEnable; assert(!robot::handshake(p,1));
  p.flags=robot::kHome; p.drive_mps=.2f; assert(!robot::command_valid(p,1));
  p.flags=tr::kCmdEnable; p.drive_mps=.5f; assert(robot::command_valid(p,1));
  tr::EncodedFrame f; assert(tr::encode_packet(p,f)); tr::StreamParser parser; tr::Packet decoded;
  bool ok=false; for(size_t i=0;i<f.size;++i) ok|=parser.feed(f.bytes[i],decoded);
  assert(ok && decoded.module_id==1 && decoded.drive_mps==.5f);
  tr::SequenceGate gate; gate.bind(42); assert(gate.accept(decoded,100,tr::MsgType::kModuleCommand,1));
  assert(!gate.accept(decoded,200,tr::MsgType::kModuleCommand,1));
  assert(!gate.fresh(221));
  auto invalid=p; invalid.drive_mps=std::numeric_limits<float>::quiet_NaN();
  assert(!robot::command_valid(invalid,1)); invalid=p;invalid.flags=3;assert(!robot::command_valid(invalid,1));
  tr::OutputSafetyInput in; assert(!tr::output_permission(in).steering);
  in.estop_clear=in.configuration_qualified=in.link_fresh=in.sensor_healthy=true;
  in.homing_requested=in.homing_rotating=true;in.fault=tr::kFaultUnhomed;in.cmd_flags=robot::kHome;
  auto perm=tr::output_permission(in);assert(perm.steering&&!perm.drive);
  in.link_fresh=false;assert(!tr::output_permission(in).steering);
  in.link_fresh=true;in.homing_requested=false;in.homed=true;in.fault=tr::kFaultNone;in.cmd_flags=tr::kCmdEnable;
  assert(tr::output_permission(in).drive);
  in.estop_clear=false;assert(!tr::output_permission(in).drive);
  tr::DriveArming arm; arm.update(0,{false,true,true,true,true});
  arm.update(50,{false,true,true,false,true});assert(arm.motion_allowed());
  arm.update(51,{false,false,true,false,true});assert(!arm.motion_allowed());
  arm.update(52,{false,true,true,false,true});assert(!arm.motion_allowed());
  tr::ReedHoming h(100); h.update(0,false);h.update(10,true);
  assert(h.update(13,true)==tr::ReedHoming::State::kDone);
  tr::ReedHoming h2(100);h2.update(0,true);h2.abort();
  assert(!h2.rotating());
  tr::QuadratureCounter enc;enc.reset(0);enc.update(1);enc.update(3);enc.update(2);enc.update(0);
  assert(enc.ticks()==4);enc.update(3);assert(enc.invalid()==1);
  // Legacy A-rising decoding: same direction as the 4x counter, but 1 tick/cycle.
  robot::SteeringEncoder legacy;
  legacy.reset(0);
  legacy.update(1); assert(legacy.ticks()==0);
  legacy.update(3); assert(legacy.ticks()==1);
  legacy.update(3); legacy.update(2); legacy.update(0);
  assert(legacy.ticks()==1 && legacy.invalid()==0);
  legacy.update(2); assert(legacy.ticks()==0);
  legacy.update(3); legacy.update(1); legacy.update(0);
  assert(legacy.ticks()==0 && legacy.invalid()==0);
  legacy.reset(0);
  for(int i=0;i<320;++i) {
    legacy.update(1); legacy.update(3); legacy.update(2); legacy.update(0);
  }
  assert(legacy.ticks()==320 && legacy.invalid()==0);
  assert(robot::kSteeringCounts==320.0f);
  assert(tr::ticks_to_deg(legacy.ticks(),robot::kSteeringCounts,1)==360.0f);
  for(int i=0;i<640;++i) {
    legacy.update(2); legacy.update(3); legacy.update(1); legacy.update(0);
  }
  assert(legacy.ticks()==-320 && legacy.invalid()==0);
  legacy.update(3); assert(legacy.ticks()==-320 && legacy.invalid()==1);
  // Starting with A high must not create a phantom rising edge.
  legacy.reset(3); legacy.update(3); legacy.update(2); legacy.update(0);
  assert(legacy.ticks()==0 && legacy.invalid()==0);
  tr::Pid pid({5,0,0,-255,255,.02f,.1f});float u=0;
  assert(pid.update(10,0,.01f,u)&&u==50);assert(!pid.update(10,0,0,u)&&u==0);
  assert(robot::drive_pwm(.5f,9)==0 && robot::drive_pwm(.5f,0)>0);
  assert(robot::drive_pwm(3,0)==0 && robot::drive_pwm(-.65f,0)>=-80);
  std::cout<<"All migration assertions passed\n";
}
