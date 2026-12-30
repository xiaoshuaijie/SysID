#pragma once
#include "CaptureManager.hpp"
#include <cstring>
#include <type_traits>

namespace SysId {
constexpr uint32_t Magic = 0x305A4953u, Version = 2;
enum Phase : uint32_t { Idle, WaitConfirm, Acquiring, HoldReady, Running,
                        HoldRead, Returning, WaitManualStop, Stopping, Closed, FaultLatched };
enum Fault : uint32_t { Ok, RemoteLost, Intervention, Heartbeat, Timeout, Feedback,
                        TxFailed, Cancelled, Conflict, FrozenGyro, Drift, Period, Overflow };
enum Op : uint32_t { Prepare = 1, Start, Release, Retry, ClearSession };
enum Reply : uint32_t { Accepted, BadPacket, Stale, Denied, Changed };
struct Identity {
  uint32_t magic, version, size, build, boot, uid[3], capabilities;
  uint32_t address, capacity, frame_size, period_us, status_offset, board, reserved;
};
struct Command {
  uint32_t version, length, boot, session, axis, segment, attempt, op, number, frames;
  uint32_t crc, seq;
  uint32_t Check() const { return Crc32(&seq, 4, Crc32(this, offsetof(Command, crc))); }
};
struct Status {
  uint32_t generation, boot, session, phase, owner, lease, serial, fault;
  uint32_t stopped, segment, attempt, retries, ack, result, accepted, capture;
  uint32_t number, count, bytes, first, last, dropped, crc, max_heartbeat;
  uint32_t rc_seq, rc_age, grants, returns, auto_pit, auto_yaw, sys_pit, nonzero;
  uint32_t pit_code, yaw_code, heap_min, largest_before, auto_stack, sys_stack;
  uint32_t auto_period, sys_period, auto_cost, sys_cost, auto_missed, sys_missed;
  uint32_t ack_session, ack_op, ack_segment, ack_attempt, ack_number, ack_crc;
  uint32_t planned, released, pit_stamp, yaw_stamp, returned_pitch_bits, mirror;
};
struct Mailbox {
  Identity id;
  Command cmd;
  uint32_t heartbeat_session, beat, stop, reserved;
  Status status;
};
static_assert(sizeof(Command) == 48 && offsetof(Command, seq) == 44);
static_assert(sizeof(Status) == 224 && offsetof(Status, mirror) == 220);
static_assert(sizeof(Identity) == 64 && offsetof(Mailbox, cmd) == 64 &&
              offsetof(Mailbox, heartbeat_session) == 112 &&
              offsetof(Mailbox, beat) == 116 && offsetof(Mailbox, stop) == 120 &&
              offsetof(Mailbox, status) == 128 && sizeof(Mailbox) == 352);
static_assert(std::is_trivially_copyable<Mailbox>::value);

inline bool ReadCommand(const volatile Mailbox& m, Command& cmd) {
  const auto seq = m.cmd.seq;
  if (!seq) return false;
  std::atomic_thread_fence(std::memory_order_acquire);
  auto src = reinterpret_cast<const volatile uint8_t*>(&m.cmd);
  auto dst = reinterpret_cast<uint8_t*>(&cmd);
  for (size_t i = 0; i < sizeof(cmd); ++i) dst[i] = src[i];
  std::atomic_thread_fence(std::memory_order_seq_cst);
  return cmd.seq == seq && m.cmd.seq == seq;
}

inline void Publish(volatile Mailbox& m, Status& s) {
  s.generation += 2;
  if (!s.generation) s.generation = 2;
  s.mirror = s.generation;
  m.status.generation = s.generation - 1;
  std::atomic_thread_fence(std::memory_order_release);
  auto dst = reinterpret_cast<volatile uint8_t*>(&m.status);
  auto src = reinterpret_cast<const uint8_t*>(&s);
  for (size_t i = 4; i < sizeof(s); ++i) dst[i] = src[i];
  std::atomic_thread_fence(std::memory_order_release);
  m.status.generation = s.generation;
}
} // namespace SysId
