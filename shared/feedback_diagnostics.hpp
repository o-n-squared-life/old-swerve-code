#pragma once
#include <cmath>
#include <tr/kinematics.hpp>
#include <tr/protocol.hpp>

namespace robot {
// Observes packets AFTER the real gate has decided. Does not authorize any packet.
struct FeedbackDiagnostics {
  uint32_t rejected = 0, decode_failures = 0, last_accepted_seq = 0, rejected_at = 0;
  bool seen_accepted = false, seen_rejected = false;
  tr::Packet last_rejected{};
  const char* reason = "NONE";

  void accepted(const tr::Packet& packet) {
    last_accepted_seq = packet.seq;
    seen_accepted = true;
  }

  void reject(const tr::Packet& packet, uint32_t now, uint32_t expected_session, uint8_t expected_id) {
    ++rejected;
    seen_rejected = true;
    rejected_at = now;
    last_rejected = packet;
    // Same precedence as the master angle check and SequenceGate validation.
    if (std::fabs(packet.steer_rad) > tr::kPi + 1e-5f) reason = "ANGLE_RANGE";
    else if (!expected_session) reason = "SESSION_UNBOUND";
    else if (packet.session != expected_session) reason = "SESSION_MISMATCH";
    else if (packet.type != tr::MsgType::kModuleFeedback) reason = "TYPE_MISMATCH";
    else if (packet.module_id != expected_id) reason = "ID_MISMATCH";
    else if (!std::isfinite(packet.steer_rad) || !std::isfinite(packet.drive_mps)) reason = "NONFINITE";
    else if (seen_accepted && packet.seq == last_accepted_seq) reason = "SEQ_DUPLICATE";
    else if (seen_accepted && packet.seq - last_accepted_seq >= 0x80000000u) reason = "SEQ_OLD";
    else reason = "GATE_REJECTED";
  }
};
} // namespace robot
