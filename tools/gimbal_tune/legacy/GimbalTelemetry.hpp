#pragma once

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <type_traits>

/// @brief 反射式 IEEE CRC32，可分块累加。 / Reflected IEEE CRC32, incremental form.
inline uint32_t GimbalCrc32Update(uint32_t crc, const void* data, size_t len)
{
  const auto* bytes = static_cast<const uint8_t*>(data);
  for (size_t i = 0; i < len; ++i)
  {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit)
    {
      crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320U : 0U);
    }
  }
  return crc;
}

inline uint32_t GimbalCrc32(const void* data, size_t len)
{
  return ~GimbalCrc32Update(UINT32_MAX, data, len);
}

/// @brief 一拍的线格式，角度用弧度。 / Little-endian control tick, angles in radians.
struct GimbalSampleV1
{
  enum Flag : uint16_t
  {
    ACTIVE = 1U << 0,
    PIT_SAT = 1U << 1,
    YAW_SAT = 1U << 2,
    PIT_LIMIT = 1U << 3,
    MOTOR_OK = 1U << 4,
    FAULT = 1U << 5,
    MBC_PIT = 1U << 6,
    MBC_YAW = 1U << 7,
    HEARTBEAT_OK = 1U << 8,
    IDENT = 1U << 9,
    DRY_RUN = 1U << 10
  };

  static constexpr float REQUEST_SCALE = 4000.0f;
  static constexpr float FEEDBACK_SCALE = 8000.0f;
  static constexpr float OMEGA_SCALE = 1000.0f;
  static constexpr uint32_t ENCODER_COUNTS = 8192;

  uint32_t seq, control_us;
  uint16_t imu_age_us, flags;
  float pit_ref, yaw_ref, pit, yaw, gyro_y, gyro_z;
  float u_pit_eff, u_yaw_eff;
  int16_t u_pit_req_q, u_yaw_req_q;
  int16_t pit_fb_torque_q, yaw_fb_torque_q;
  uint16_t pit_enc_raw, yaw_enc_raw;
  int16_t pit_omega_motor_q, yaw_omega_motor_q;
  uint16_t sample_dt_us;
  uint8_t mode, fault;
};

static_assert(std::endian::native == std::endian::little);
static_assert(std::numeric_limits<float>::is_iec559 && sizeof(float) == 4);
static_assert(sizeof(GimbalSampleV1) == 64 &&
              std::is_trivially_copyable_v<GimbalSampleV1>);
static_assert(offsetof(GimbalSampleV1, u_pit_req_q) == 44);
static_assert(offsetof(GimbalSampleV1, sample_dt_us) == 60);

/// @brief 量化前的物理量。 / Quantization inputs in SI units and microseconds.
struct GimbalSampleInput
{
  uint32_t seq, control_us;
  uint64_t imu_age_us;
  uint16_t flags;
  float pit_ref, yaw_ref, pit, yaw, gyro_y, gyro_z;
  float u_pit_eff, u_yaw_eff, u_pit_req, u_yaw_req;
  float pit_fb_torque, yaw_fb_torque, pit_abs_angle, yaw_abs_angle;
  float pit_omega_motor, yaw_omega_motor;
  uint64_t sample_dt_us;
  uint8_t mode, fault;
};

/// @brief 按欧拉角方向记录力矩。 / Record torque in Euler coordinates.
inline GimbalSampleV1 PackSample(const GimbalSampleInput& s, float pit_fb_sign = -1.0f,
                                 float yaw_fb_sign = 1.0f)
{
  using F = GimbalSampleV1;
  const auto quantize = [](float x, float scale) -> int16_t
  {
    if (!std::isfinite(x)) return 0;
    return static_cast<int16_t>(std::lround(std::clamp(x * scale, -32768.0f, 32767.0f)));
  };
  const auto encoder = [](float x) -> uint16_t
  {
    constexpr float turn = 2.0f * std::numbers::pi_v<float>;
    if (!std::isfinite(x)) return 0;
    return std::lround(std::fmod(x, turn) * (F::ENCODER_COUNTS / turn)) &
           (F::ENCODER_COUNTS - 1U);
  };
  const auto us = [](uint64_t x)
  { return static_cast<uint16_t>(std::min<uint64_t>(x, UINT16_MAX)); };
  return {s.seq,
          s.control_us,
          us(s.imu_age_us),
          s.flags,
          s.pit_ref,
          s.yaw_ref,
          s.pit,
          s.yaw,
          s.gyro_y,
          s.gyro_z,
          s.u_pit_eff,
          s.u_yaw_eff,
          quantize(s.u_pit_req, F::REQUEST_SCALE),
          quantize(s.u_yaw_req, F::REQUEST_SCALE),
          quantize(s.pit_fb_torque * pit_fb_sign, F::FEEDBACK_SCALE),
          quantize(s.yaw_fb_torque * yaw_fb_sign, F::FEEDBACK_SCALE),
          encoder(s.pit_abs_angle),
          encoder(s.yaw_abs_angle),
          quantize(s.pit_omega_motor, F::OMEGA_SCALE),
          quantize(s.yaw_omega_motor, F::OMEGA_SCALE),
          us(s.sample_dt_us),
          s.mode,
          s.fault};
}

/// @brief 控制线程独占外部缓冲区。 / Single-writer capture in caller-owned memory.
class GimbalCaptureRecorder
{
 public:
  enum class State : uint8_t
  {
    IDLE,
    RECORDING,
    FROZEN
  };
  using CleanCache = void (*)(void*, size_t);

  struct Info
  {
    State state = State::IDLE;
    uint32_t capture_id = 0;
    uint32_t frame_count = 0;
    uint32_t decim = 1;
    uint32_t dropped_count = 0;
    uint32_t crc32 = 0;
  };

  GimbalCaptureRecorder(GimbalSampleV1* storage, uint32_t capacity,
                        CleanCache clean = nullptr)
      : storage_(storage), capacity_(capacity), clean_(clean)
  {
  }

  const Info& GetInfo() const { return info_; }

  bool Start(uint32_t max_frames, uint32_t decim)
  {
    if (!storage_ || !capacity_ || info_.state == State::RECORDING) return false;
    target_ = std::clamp<uint32_t>(max_frames, 1, capacity_);
    skip_ = 0;
    crc_ = UINT32_MAX;
    info_ = {State::RECORDING, info_.capture_id + 1U, 0, std::max<uint32_t>(1, decim)};
    return true;
  }

  void RecordTick(const GimbalSampleV1& sample)
  {
    if (info_.state != State::RECORDING) return;
    if (skip_)
    {
      --skip_;
      return;
    }
    // 抽取不算丢帧。 / Intentional decimation is not a drop.
    if (info_.frame_count &&
        sample.seq - storage_[info_.frame_count - 1].seq != info_.decim)
    {
      ++info_.dropped_count;
    }
    auto& frame = storage_[info_.frame_count++];
    frame = sample;
    // 分摊 CRC，避免冻结时扫描 256 KiB。 / Spread CRC work over the control ticks.
    crc_ = GimbalCrc32Update(crc_, &frame, sizeof(frame));
    skip_ = info_.decim - 1;
    if (info_.frame_count >= target_) StopAndFreeze();
  }

  bool StopAndFreeze()
  {
    if (info_.state != State::RECORDING) return false;
    info_.crc32 = ~crc_;  // GimbalCrc32(storage_, frame_count * sizeof(*storage_))
    if (clean_) clean_(storage_, info_.frame_count * sizeof(*storage_));
    info_.state = State::FROZEN;
    return true;
  }

  void Clear() { info_ = {State::IDLE, info_.capture_id}; }

 private:
  GimbalSampleV1* storage_;
  uint32_t capacity_;
  CleanCache clean_;
  Info info_{};
  uint32_t target_ = 0, skip_ = 0, crc_ = UINT32_MAX;
};
