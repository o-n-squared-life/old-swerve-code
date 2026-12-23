#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cmath>
#include <tr/protocol.hpp>

namespace robot {
// Diagnostic-only USB output. Never write to the module UART.
inline const char* yes_no(bool value) { return value ? "YES" : "NO"; }
inline const char* link_state(bool fresh, uint32_t accepted) {
  return fresh ? "FRESH" : accepted ? "STALE" : "WAIT";
}
inline const char* fault_name(uint8_t fault) {
  switch (fault) {
    case tr::kFaultNone: return "NONE";
    case tr::kFaultWatchdog: return "WATCHDOG";
    case tr::kFaultSensor: return "SENSOR";
    case tr::kFaultUnhomed: return "UNHOMED";
    default: return "UNKNOWN";
  }
}
inline long milli(float value) {
  // All diagnostic angles/axes are bounded in normal use.
  return std::isfinite(value) && std::fabs(value) <= 1000 ? static_cast<long>(value * 1000) : 0;
}
template<size_t Capacity>
class BasicBenchTelemetry {
 public:
  template<class Port, class... Args>
  void report(Port& usb, uint32_t now, const char* format, Args... args) {
    if (!usb) { offset_ = length_ = 0; return; }
    if (offset_ == length_ && now - last_report_ >= 500) {
      last_report_ = now;
      const int n = std::snprintf(buffer_, sizeof(buffer_), format, args...);
      offset_ = 0;
      length_ = n > 0 && static_cast<size_t>(n) < sizeof(buffer_) ? static_cast<size_t>(n) : 0;
    }
    if (offset_ == length_) return;
    const int space = usb.availableForWrite();
    if (space <= 0) return;
    size_t count = length_ - offset_;
    if (count > static_cast<size_t>(space)) count = static_cast<size_t>(space);
    if (count > 32) count = 32;
    const size_t written = usb.write(reinterpret_cast<const uint8_t*>(buffer_ + offset_), count);
    offset_ += written <= count ? written : count;
  }
 private:
  char buffer_[Capacity]{};
  size_t offset_ = 0, length_ = 0;
  uint32_t last_report_ = 0;
};
using BenchTelemetry = BasicBenchTelemetry<384>;
} // namespace robot
