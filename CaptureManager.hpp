#pragma once
#include <cstdint>
#include <cstddef>
#include <atomic>

namespace SysId {
inline uint32_t Crc32(const void* bytes, size_t n, uint32_t previous = 0) {
  auto p = static_cast<const uint8_t*>(bytes);
  uint32_t c = ~previous;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; ++i) c = (c >> 1) ^ (0xedb88320u & (0u - (c & 1u)));
  }
  return ~c;
}

// Little endian. Timestamps are low 32 bits of the microsecond clock. Sources
// are validated at full precision before encoding. No fields in the AXI header.
struct Frame {
  uint32_t index, time, motor_us, yaw_us, gyro_us, euler_us, remote_us, flags;
  float raw, circle, continuous, yaw, gx, gy, gz, roll, pitch, yaw_imu;
  float pit_rate, yaw_rate, pit_integral, yaw_integral;
  float feedback_nm, temp, omega, control, excitation, feedforward, limited;
  int32_t pit_code, yaw_code;
  uint32_t segment;
};
static_assert(sizeof(Frame) == 128 && offsetof(Frame, pit_code) == 116);

struct CaptureId {
  uint32_t boot, session, segment, attempt, number;
  bool operator==(const CaptureId& b) const {
    return boot == b.boot && session == b.session && segment == b.segment &&
           attempt == b.attempt && number == b.number;
  }
};

class CaptureManager {
 public:
  static constexpr uint32_t Bytes = 256*1024, Capacity = Bytes/sizeof(Frame);
  enum State : uint32_t { Free, Recording, Finalizing, Frozen };
  using Clean = void(*)(void*, uint32_t);
  CaptureManager(Frame* frames, Clean clean) : frames_(frames), clean_(clean) {}
  static bool Fits(uint32_t samples) { return samples >= 2 && samples <= Capacity; }
  bool Begin(CaptureId id, uint32_t samples) {
    if (state != Free || !frames_ || !clean_ || (reinterpret_cast<uintptr_t>(frames_) & 31) ||
        !Fits(samples) || !id.number || !id.session || !id.boot) return false;
    key = id;
    count = crc = first = last = 0;
    planned = samples;
    state = Recording;
    return true;
  }
  bool Append(Frame f) {
    if (state != Recording || count >= planned) return false;
    f.index = count;
    if (count == 0) first = f.time;
    last = f.time;
    frames_[count] = f;
    crc = Crc32(&frames_[count], sizeof(Frame), crc);
    // Unique complete cache lines. Spread writeback over the recording.
    clean_(frames_ + count, sizeof(Frame));
    ++count;
    return true;
  }
  bool Freeze(bool cancelled = false) {
    if (state != Recording || (!cancelled && count != planned)) return false;
    state = Finalizing;
    std::atomic_thread_fence(std::memory_order_seq_cst);
    state = Frozen;
    return true;
  }
  bool Release(CaptureId id) {
    if (state != Frozen || !(key == id)) return false;
    state = Free;
    return true;
  }
  void ResetFree() {
    if (state != Free) return;
    key = {};
    planned = count = crc = first = last = 0;
  }
  State state = Free;
  CaptureId key{};
  uint32_t count = 0, crc = 0, first = 0, last = 0, planned = 0;
 private:
  Frame* frames_;
  Clean clean_;
};
} // namespace SysId
