#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace tr {

constexpr uint8_t kProtocolVersion = 1;
constexpr uint8_t kCobsDelimiter = 0x00;
constexpr uint32_t kWatchdogTimeoutMs = 120;  // rentang aman 100-150 ms
constexpr size_t kRawPacketSize = 30;         // 28 byte payload + 2 byte CRC-16
constexpr size_t kMaxEncodedFrameSize = kRawPacketSize + 2;  // COBS + 0x00

enum class MsgType : uint8_t {
  kModuleCommand = 1,
  kModuleFeedback = 2,
};

enum CommandFlags : uint8_t {
  kCmdNone = 0,
  kCmdEnable = 1 << 0,
  kCmdClearFault = 1 << 1,
};

enum FaultCode : uint8_t {
  kFaultNone = 0,
  kFaultWatchdog = 1,
  kFaultSensor = 2,
  kFaultUnhomed = 3,
  kFaultUnknown = 255,
};

// Format wire seragam (30 byte mentah sebelum COBS, semua multi-byte little-endian):
// [0]      version (1)
// [1]      type (MsgType)
// [2]      module_id (1..3)
// [3]      flags (CommandFlags untuk command, status/fault untuk feedback)
// [4..7]   session (uint32, wajib != 0)
// [8..11]  seq (uint32)
// [12..15] time_ms (uint32)
// [16..19] steer_rad (float IEEE-754)
// [20..23] drive_mps (float IEEE-754)
// [24..27] drive_ticks (int32, 0 untuk command)
// [28..29] crc16 CCITT-FALSE (uint16 LE atas byte [0..27])
struct Packet {
  MsgType type = MsgType::kModuleCommand;
  uint8_t module_id = 0;
  uint8_t flags = 0;
  uint32_t session = 0;
  uint32_t seq = 0;
  uint32_t time_ms = 0;
  float steer_rad = 0.0f;
  float drive_mps = 0.0f;
  int32_t drive_ticks = 0;
};

struct EncodedFrame {
  uint8_t bytes[kMaxEncodedFrameSize]{};
  size_t size = 0;
};

namespace detail {

inline void put_u32_le(uint8_t* p, uint32_t v) {
  p[0] = static_cast<uint8_t>(v & 0xFF);
  p[1] = static_cast<uint8_t>((v >> 8) & 0xFF);
  p[2] = static_cast<uint8_t>((v >> 16) & 0xFF);
  p[3] = static_cast<uint8_t>((v >> 24) & 0xFF);
}

inline uint32_t get_u32_le(const uint8_t* p) {
  return static_cast<uint32_t>(p[0]) |
         (static_cast<uint32_t>(p[1]) << 8) |
         (static_cast<uint32_t>(p[2]) << 16) |
         (static_cast<uint32_t>(p[3]) << 24);
}

inline void put_f32_le(uint8_t* p, float f) {
  static_assert(sizeof(float) == 4, "wire format requires 32-bit float");
  uint32_t bits = 0;
  std::memcpy(&bits, &f, sizeof(bits));
  put_u32_le(p, bits);
}

inline float get_f32_le(const uint8_t* p) {
  const uint32_t bits = get_u32_le(p);
  float f = 0.0f;
  std::memcpy(&f, &bits, sizeof(f));
  return f;
}

}  // namespace detail

inline uint16_t crc16_ccitt(const uint8_t* data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint16_t>(data[i]) << 8;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                           : static_cast<uint16_t>(crc << 1);
    }
  }
  return crc;
}

// Encode Packet menjadi frame COBS siap kirim (diakhiri byte 0x00).
// Return false jika field tidak valid (NaN/Inf, module_id di luar 1..3, session == 0).
inline bool encode_packet(const Packet& p, EncodedFrame& out) {
  out.size = 0;
  if (p.type != MsgType::kModuleCommand && p.type != MsgType::kModuleFeedback) return false;
  if (p.module_id < 1 || p.module_id > 3 || p.session == 0) return false;
  if (!std::isfinite(p.steer_rad) || !std::isfinite(p.drive_mps)) return false;

  uint8_t raw[kRawPacketSize]{};
  raw[0] = kProtocolVersion;
  raw[1] = static_cast<uint8_t>(p.type);
  raw[2] = p.module_id;
  raw[3] = p.flags;
  detail::put_u32_le(raw + 4, p.session);
  detail::put_u32_le(raw + 8, p.seq);
  detail::put_u32_le(raw + 12, p.time_ms);
  detail::put_f32_le(raw + 16, p.steer_rad);
  detail::put_f32_le(raw + 20, p.drive_mps);
  detail::put_u32_le(raw + 24, static_cast<uint32_t>(p.drive_ticks));

  const uint16_t crc = crc16_ccitt(raw, 28);
  raw[28] = static_cast<uint8_t>(crc & 0xFF);
  raw[29] = static_cast<uint8_t>(crc >> 8);

  // COBS encode
  size_t read_idx = 0;
  size_t write_idx = 1;
  size_t code_idx = 0;
  uint8_t code = 1;

  while (read_idx < kRawPacketSize) {
    if (raw[read_idx] == 0) {
      out.bytes[code_idx] = code;
      code = 1;
      code_idx = write_idx++;
      read_idx++;
    } else {
      out.bytes[write_idx++] = raw[read_idx++];
      code++;
    }
  }
  out.bytes[code_idx] = code;
  out.bytes[write_idx++] = kCobsDelimiter;
  out.size = write_idx;
  return true;
}

// Decode payload COBS (tanpa byte delimiter 0x00) menjadi Packet tervalidasi.
inline bool decode_cobs_payload(const uint8_t* encoded, size_t encoded_len,
                                Packet& out) {
  if (!encoded || encoded_len != kRawPacketSize + 1) return false;

  uint8_t raw[kRawPacketSize]{};
  size_t pos = 0;
  size_t out_idx = 0;

  while (pos < encoded_len) {
    const uint8_t code = encoded[pos++];
    if (code == 0 || static_cast<size_t>(code - 1) > (encoded_len - pos)) {
      return false;
    }
    for (uint8_t j = 1; j < code; ++j) {
      if (encoded[pos] == 0 || out_idx >= kRawPacketSize) return false;
      raw[out_idx++] = encoded[pos++];
    }
    if (pos < encoded_len) {
      if (out_idx >= kRawPacketSize) return false;
      raw[out_idx++] = 0;
    }
  }

  if (out_idx != kRawPacketSize) return false;
  if (raw[0] != kProtocolVersion) return false;
  if (raw[1] != static_cast<uint8_t>(MsgType::kModuleCommand) &&
      raw[1] != static_cast<uint8_t>(MsgType::kModuleFeedback)) {
    return false;
  }
  if (raw[2] < 1 || raw[2] > 3) return false;

  const uint32_t session = detail::get_u32_le(raw + 4);
  if (session == 0) return false;

  const uint16_t calc_crc = crc16_ccitt(raw, 28);
  const uint16_t rx_crc =
      static_cast<uint16_t>(raw[28]) | (static_cast<uint16_t>(raw[29]) << 8);
  if (calc_crc != rx_crc) return false;

  const float steer_rad = detail::get_f32_le(raw + 16);
  const float drive_mps = detail::get_f32_le(raw + 20);
  if (!std::isfinite(steer_rad) || !std::isfinite(drive_mps)) return false;

  out.type = static_cast<MsgType>(raw[1]);
  out.module_id = raw[2];
  out.flags = raw[3];
  out.session = session;
  out.seq = detail::get_u32_le(raw + 8);
  out.time_ms = detail::get_u32_le(raw + 12);
  out.steer_rad = steer_rad;
  out.drive_mps = drive_mps;
  out.drive_ticks = static_cast<int32_t>(detail::get_u32_le(raw + 24));
  return true;
}

// Parser byte-by-byte non-blocking berbasis delimiter 0x00 (COBS).
// Otomatis resync saat ada noise, frame terpotong, atau frame oversize.
// Bind session explicitly after a trusted handshake. Reject duplicates and old
// sequence numbers (half-range rule). Only accepted packets refresh freshness.
class SequenceGate {
 public:
  void bind(uint32_t session) { session_ = session; seen_ = false; }
  bool accept(const Packet& p, uint32_t now_ms, MsgType type, uint8_t id) {
    if (!session_ || p.session != session_ || p.type != type || p.module_id != id ||
        id < 1 || id > 3 || !std::isfinite(p.steer_rad) || !std::isfinite(p.drive_mps)) return false;
    const uint32_t delta = p.seq - last_seq_;
    if (seen_ && (delta == 0 || delta >= 0x80000000u)) return false;
    last_seq_ = p.seq; last_ms_ = now_ms; seen_ = true; return true;
  }
  bool fresh(uint32_t now_ms, uint32_t timeout_ms = kWatchdogTimeoutMs) const {
    return seen_ && (now_ms - last_ms_) <= timeout_ms;
  }
 private:
  uint32_t session_ = 0, last_seq_ = 0, last_ms_ = 0;
  bool seen_ = false;
};

class StreamParser {
 public:
  bool feed(uint8_t byte, Packet& out_packet) {
    if (byte == kCobsDelimiter) {
      const bool ok = !overflow_ && decode_cobs_payload(buf_, idx_, out_packet);
      reset();
      return ok;
    }

    if (idx_ < sizeof(buf_)) {
      buf_[idx_++] = byte;
    } else {
      overflow_ = true;  // buang sisa sampai delimiter 0x00 berikutnya
    }
    return false;
  }

  void reset() {
    idx_ = 0;
    overflow_ = false;
  }

 private:
  uint8_t buf_[kRawPacketSize + 1]{};
  size_t idx_ = 0;
  bool overflow_ = false;
};

}  // namespace tr