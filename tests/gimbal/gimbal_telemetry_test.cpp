#include <cassert>
#include <cstdio>

#include "GimbalTuneParam.hpp"

static void* cleaned;
static size_t bytes;
static unsigned calls;

static void Clean(void* addr, size_t len)
{
  cleaned = addr;
  bytes = len;
  ++calls;
}

int main()
{
  using F = GimbalSampleV1;
  using M = GimbalTuneMailboxV1;
  using State = GimbalCaptureRecorder::State;
  static_assert(sizeof(F) == 64 && M::VERSION == 2 && sizeof(M) == 440);
  static_assert(offsetof(M, ident_flags) == 260 && offsetof(M, active_param) == 276);
  static_assert((F::DRY_RUN | F::IDENT) == 0x600);
  static_assert(offsetof(F, flags) == 10 && offsetof(F, pit_ref) == 12 &&
                offsetof(F, u_pit_eff) == 36 && offsetof(F, pit_fb_torque_q) == 48 &&
                offsetof(F, pit_enc_raw) == 52 && offsetof(F, pit_omega_motor_q) == 56 &&
                offsetof(F, fault) == 63);
  assert(GimbalCrc32("123456789", 9) == 0xCBF43926);
  assert(GimbalCrc32(nullptr, 0) == 0);

  GimbalSampleInput s{};
  s.flags = F::ACTIVE | F::MOTOR_OK | F::HEARTBEAT_OK;
  s.imu_age_us = UINT64_MAX;
  s.sample_dt_us = 1000;
  s.pit_ref = 1.25f;
  s.u_pit_req = -1.2345f;
  s.u_yaw_req = 100.0f;
  s.pit_fb_torque = 0.5f;
  s.yaw_fb_torque = 0.25f;
  s.pit_abs_angle = std::numbers::pi_v<float>;
  s.yaw_abs_angle = 1.5f * std::numbers::pi_v<float>;
  s.pit_omega_motor = -3.125f;
  s.yaw_omega_motor = -100.0f;
  auto f = PackSample(s);
  assert(f.flags == 0x111 && f.imu_age_us == UINT16_MAX && f.sample_dt_us == 1000);
  assert(f.pit_ref == 1.25f && f.u_pit_req_q / F::REQUEST_SCALE == s.u_pit_req);
  assert(f.u_yaw_req_q == INT16_MAX && f.yaw_omega_motor_q == INT16_MIN);
  assert(f.pit_fb_torque_q / F::FEEDBACK_SCALE == -0.5f && f.yaw_fb_torque_q == 2000);
  assert(f.pit_enc_raw == 4096 && f.yaw_enc_raw == 6144);
  assert(f.pit_omega_motor_q / F::OMEGA_SCALE == s.pit_omega_motor);
  s.sample_dt_us = 100000;
  s.u_pit_req = NAN;
  assert(PackSample(s).sample_dt_us == UINT16_MAX && PackSample(s).u_pit_req_q == 0);

  F frames[3]{};
  GimbalCaptureRecorder r(frames, 3, Clean);
  assert(!GimbalCaptureRecorder(nullptr, 0).Start(1, 1));
  assert(r.GetInfo().state == State::IDLE && !r.StopAndFreeze());
  assert(r.Start(100, 2) && !r.Start(1, 1));
  for (unsigned tick = 0; tick < 6; ++tick)
  {
    f.seq = tick;
    r.RecordTick(f);
  }
  const auto& info = r.GetInfo();
  assert(info.state == State::FROZEN && info.capture_id == 1 && info.decim == 2);
  assert(info.frame_count == 3 && info.dropped_count == 0 && frames[2].seq == 4);
  assert(calls == 1 && cleaned == frames && bytes == sizeof(frames));
  assert(info.crc32 == GimbalCrc32(frames, bytes));
  r.Clear();
  assert(info.frame_count == 0 && info.crc32 == 0 && info.state == State::IDLE);
  assert(r.Start(3, 0) && info.decim == 1 && info.capture_id == 2);
  r.RecordTick(f);
  f.seq += 2;
  r.RecordTick(f);
  assert(r.StopAndFreeze() && !r.StopAndFreeze());
  assert(info.dropped_count == 1 && calls == 2 && bytes == 128);
  assert(info.crc32 == GimbalCrc32(frames, bytes));
  assert(r.Start(0, 1));
  r.RecordTick(f);
  assert(info.state == State::FROZEN && info.frame_count == 1);

  // 验证满缓冲区及序号回绕。 / Full board-sized capture across sequence wrap.
  alignas(32) static F full[4096];
  GimbalCaptureRecorder large(full, 4096, Clean);
  assert(large.Start(4096, 1));
  for (uint32_t i = 0; i < 4096; ++i)
  {
    f.seq = UINT32_MAX - 1000 + i;
    f.control_us = i * 1000;
    large.RecordTick(f);
  }
  assert(large.GetInfo().state == State::FROZEN && !large.GetInfo().dropped_count);
  assert(cleaned == full && bytes == 262144 && calls == 4);
  assert(large.GetInfo().crc32 == GimbalCrc32(full, sizeof(full)));
  std::printf("sample=%zu param=%zu mailbox=%zu cmd=%zu ack=%zu active=%zu\n", sizeof(F),
              sizeof(GimbalTuneParamV1), sizeof(M), offsetof(M, cmd_seq),
              offsetof(M, ack_seq), offsetof(M, active_param));
}
