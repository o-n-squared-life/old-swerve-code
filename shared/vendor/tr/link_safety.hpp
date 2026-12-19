#pragma once

#include <cstdint>

#include <tr/protocol.hpp>

namespace tr {

// --- Sisi modul (STM32) ---

// Fault setelah menerima kCmdClearFault
inline uint8_t fault_after_clear(bool homed) {
  return homed ? kFaultNone : kFaultUnhomed;
}

// Link basi me-latch watchdog fault; fault lain (sensor/unhomed) dipertahankan
inline uint8_t fault_after_watchdog(uint8_t fault, bool link_stale, bool homed) {
  return (link_stale && homed && fault == kFaultNone) ? static_cast<uint8_t>(kFaultWatchdog) : fault;
}

// Satu gerbang untuk output steering DAN drive
inline bool module_outputs_enabled(bool link_stale, bool homed, uint8_t fault,
                                   uint8_t cmd_flags) {
  return !link_stale && homed && fault == kFaultNone &&
         (cmd_flags & kCmdEnable) != 0 && (cmd_flags & kCmdClearFault) == 0;
}

// --- Sisi master (Teensy) ---

// Izin gerak chassis. Terpisah dari latch E-Stop gripper agar gangguan link
// tidak ikut mematikan jepitan.
class DriveArming {
 public:
  enum class State : uint8_t { kDisarmed, kArming, kArmed };

  static constexpr uint32_t kMinClearMs = 50;    // ClearFault dikirim minimal selama ini
  static constexpr uint32_t kArmTimeoutMs = 500;  // menyerah jika modul tak pulih

  struct Input {
    bool estop_active;
    bool modules_ok;     // semua feedback segar, homed, tanpa fault
    bool stick_neutral;
    bool rearm_pressed;  // edge, bukan level
    bool configuration_qualified = true; // legacy callers; explicitly supply real qualification
  };

  void update(uint32_t now_ms, const Input& in) {
    if (in.estop_active || !in.configuration_qualified) {
      state_ = State::kDisarmed;
      return;
    }
    // Re-arm diterima dari state mana pun selama stick netral
    if (in.rearm_pressed && in.stick_neutral) {
      state_ = State::kArming;
      arming_start_ms_ = now_ms;
      return;
    }
    if (state_ == State::kArming) {
      const uint32_t elapsed = now_ms - arming_start_ms_;
      if (!in.stick_neutral) {
        state_ = State::kDisarmed;
      } else if (elapsed >= kArmTimeoutMs) {
        state_ = State::kDisarmed;
      } else if (in.modules_ok && elapsed >= kMinClearMs) {
        state_ = State::kArmed;
      }
    } else if (state_ == State::kArmed && !in.modules_ok) {
      state_ = State::kDisarmed;  // wajib re-arm sengaja
    }
  }

  State state() const { return state_; }
  bool motion_allowed() const { return state_ == State::kArmed; }
  bool send_clear_fault() const { return state_ == State::kArming; }

 private:
  State state_ = State::kDisarmed;
  uint32_t arming_start_ms_ = 0;
};

}  // namespace tr
