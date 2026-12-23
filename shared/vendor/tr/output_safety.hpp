#pragma once
#include <tr/link_safety.hpp>
namespace tr {
// Physical interlocks must be sampled independently every control tick.
// Defaults fail closed. Homing is explicit, steering only, never drive.
struct OutputSafetyInput {
  bool estop_clear = false;
  bool configuration_qualified = false;
  bool link_fresh = false;
  bool sensor_healthy = false;
  bool homed = false;
  bool homing_requested = false;
  bool homing_rotating = false;
  uint8_t fault = kFaultUnknown;
  uint8_t cmd_flags = kCmdNone;
};
struct OutputPermission { bool steering = false; bool drive = false; };
inline OutputPermission output_permission(const OutputSafetyInput& in) {
  if (!in.estop_clear || !in.configuration_qualified || !in.link_fresh || !in.sensor_healthy) return {};
  if (in.homing_requested) {
    return { !in.homed && in.homing_rotating &&
             (in.fault == kFaultUnhomed || in.fault == kFaultNone) &&
             (in.cmd_flags & (kCmdEnable | kCmdClearFault)) == 0, false };
  }
  const bool enabled = module_outputs_enabled(false, in.homed, in.fault, in.cmd_flags);
  return {enabled, enabled};
}
// Clear only with healthy sensor and explicit permission; hardware must remain off until rearm.
inline uint8_t checked_fault_after_clear(uint8_t fault, bool homed,
                                        bool sensor_healthy, bool clear_allowed) {
  if (!clear_allowed || !sensor_healthy) return fault;
  return fault_after_clear(homed);
}
} // namespace tr
