#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <type_traits>

struct GimbalTrajConfigV1
{
  static constexpr uint8_t FLAG_DRY_RUN = 1, FLAG_CAPTURE_ENABLE = 2;
  uint8_t kind = 0, cycles = 1, flags = FLAG_DRY_RUN | FLAG_CAPTURE_ENABLE,
          capture_decim = 1;
  float pit_center = 0, pit_amp = 0.05f, yaw_amp = 0.3f;
  float speed = 0.5f, accel = 5, freq_hz = 1;
  float settle_s = 0.3f, hold_s = 0.3f, max_duration_s = 30;
  float pit_margin_rad = 0.05f, max_pit_err_rad = 0.2f, max_yaw_err_rad = 0.4f;
};
static_assert(sizeof(GimbalTrajConfigV1) == 52 &&
              std::is_standard_layout_v<GimbalTrajConfigV1> &&
              std::is_trivially_copyable_v<GimbalTrajConfigV1>);

class GimbalTrajectory
{
 public:
  enum class Kind : uint8_t
  {
    NONE = 0,
    PITCH_SWEEP = 1,
    PITCH_SINE = 2,
    YAW_TRAP = 3,
    PITCH_STEP = 4,
    YAW_STEP = 5,
    YAW_SINE = 6
  };

  struct Sample
  {
    float pit_ref, pit_dot, pit_ddot, yaw_ref_unwrapped, yaw_dot, yaw_ddot;
    bool has_analytic_accel, active, finished;
  };

  static constexpr float T_DELAY = 0.015f, STOP_MARGIN = 0.01f;
  static constexpr float TURN = 2 * std::numbers::pi_v<float>;

  static bool Validate(const GimbalTrajConfigV1& c, float lo, float hi)
  {
    for (float x : {lo, hi, c.pit_center, c.pit_amp, c.yaw_amp, c.speed, c.accel,
                    c.freq_hz, c.settle_s, c.hold_s, c.max_duration_s, c.pit_margin_rad,
                    c.max_pit_err_rad, c.max_yaw_err_rad})
      if (!std::isfinite(x)) return false;

    const auto k = Kind(c.kind);
    const bool pitch = IsPitch(k);
    const float range = pitch ? c.pit_amp : 0;
    if (k == Kind::NONE || k > Kind::YAW_SINE || c.cycles < 1 || c.cycles > 20 ||
        (c.flags & ~3U) || !c.capture_decim || c.pit_margin_rad < 0.05f || hi <= lo ||
        c.pit_center - range <= lo || c.pit_center + range >= hi || c.pit_amp < 0 ||
        c.pit_amp > 0.5f || c.yaw_amp < 0 || c.yaw_amp > 2 ||
        (pitch ? c.pit_amp : c.yaw_amp) < 0.001f || c.speed < 0 || c.speed > 6 ||
        c.accel < 0 || c.accel > 40 || c.freq_hz < 0 || c.freq_hz > 6 || c.settle_s < 0 ||
        c.settle_s > 5 || c.hold_s < 0 || c.hold_s > 5 || c.max_duration_s <= 0 ||
        c.max_duration_s > 30 || c.max_pit_err_rad <= 0 || c.max_pit_err_rad > 0.5f ||
        c.max_yaw_err_rad <= 0 || c.max_yaw_err_rad > 1)
      return false;
    if (IsSine(k))
    {
      const float w = TURN * c.freq_hz;
      const float peak = w * (pitch ? c.pit_amp : c.yaw_amp);
      return c.freq_hz >= 0.05f && peak <= 6 && peak * w <= 40;
    }
    if (IsStep(k)) return c.hold_s >= 0.02f;
    return c.speed >= 0.01f && c.accel >= 0.1f && (pitch || c.yaw_amp >= 2 * STOP_MARGIN);
  }

  bool Start(const GimbalTrajConfigV1& c, float lo, float hi, float yaw_origin)
  {
    *this = {};
    if (!Validate(c, lo, hi) || !std::isfinite(yaw_origin)) return false;
    cfg_ = c;
    kind_ = Kind(c.kind);
    origin_ = yaw_origin;
    amp_ = IsPitch(kind_) ? c.pit_amp : c.yaw_amp;
    if (IsSine(kind_))
    {
      duration_ = c.cycles / c.freq_hz;
      brake_at_ = duration_ - 0.25f / c.freq_hz;
    }
    else if (IsStep(kind_))
    {
      duration_ = 3 * c.cycles * c.hold_s;
      brake_at_ = duration_ - c.hold_s;
    }
    else
    {
      if (kind_ == Kind::YAW_TRAP)
      {
        // Plan the switch point analytically. At peak v, remaining distance to
        // the physical bound is v^2/(2a) + |v|*T_DELAY + STOP_MARGIN.
        // Reserve delay at the largest reachable speed even on triangular legs.
        const float delay_v = c.accel * T_DELAY;
        const float v = std::min(
            c.speed,
            std::sqrt(delay_v * delay_v + 2 * c.accel * (amp_ - STOP_MARGIN)) - delay_v);
        amp_ -= v * T_DELAY + STOP_MARGIN;
        if (amp_ <= 0) return false;
      }
      half_ = Plan(amp_);
      full_ = Plan(2 * amp_);
      duration_ = 2 * half_.time + (2 * c.cycles - 1) * full_.time;
      brake_at_ = duration_ - half_.ramp;
    }
    return true;
  }

  float Duration() const { return duration_; }
  bool Braking() const { return time_ >= brake_at_; }

  Sample Step(float dt)
  {
    if (kind_ == Kind::NONE) return {};
    if (std::isfinite(dt) && dt > 0) time_ = std::min(time_ + dt, duration_);
    return At(time_);
  }

  Sample At(float t) const
  {
    if (kind_ == Kind::NONE) return {};
    const bool done = t >= duration_;
    t = std::clamp(t, 0.0f, duration_);
    Sample s{cfg_.pit_center, 0, 0, origin_, 0, 0, !IsStep(kind_), !done, done};
    float q = 0, v = 0, a = 0;
    if (IsSine(kind_))
    {
      // Approach the cosine extremum during MOVE_TO_START. Both ends are at rest.
      const float w = TURN * cfg_.freq_hz;
      q = done ? amp_ : amp_ * std::cos(w * t);
      if (!done)
      {
        v = -amp_ * w * std::sin(w * t);
        a = -w * w * q;
      }
    }
    else if (IsStep(kind_))
    {
      const int segment = int(t / cfg_.hold_s) % 3;
      if (!done && segment != 2) q = segment ? -amp_ : amp_;
    }
    else if (!done)
    {
      // Center -> positive end, alternating full traversals, negative end -> center.
      const int legs = 2 * cfg_.cycles - 1;
      const bool first = t < half_.time;
      const float between = t - half_.time;
      const int i = first ? -1 : std::min(int(between / full_.time), legs);
      const auto& leg = first || i == legs ? half_ : full_;
      const float local =
          first ? t : std::clamp(between - i * full_.time, 0.0f, leg.time);
      const float dir = (i % 2 == 0) ? -1.0f : 1.0f;
      const float start = first ? 0 : -dir * amp_;
      const float end = i == legs ? 0 : dir * amp_;
      const float remaining = leg.time - local;
      if (local < leg.ramp)
      {
        a = dir * cfg_.accel;
        v = a * local;
        q = start + 0.5f * v * local;
      }
      else if (remaining <= leg.ramp)
      {
        a = -dir * cfg_.accel;
        v = -a * remaining;
        q = end - 0.5f * v * remaining;
      }
      else
      {
        v = dir * leg.speed;
        q = start + v * (local - 0.5f * leg.ramp);
      }
    }
    if (IsPitch(kind_))
    {
      s.pit_ref += q;
      s.pit_dot = v;
      s.pit_ddot = a;
    }
    else
    {
      s.yaw_ref_unwrapped += q;
      s.yaw_dot = v;
      s.yaw_ddot = a;
    }
    return s;
  }

 private:
  static bool IsPitch(Kind k)
  {
    return k == Kind::PITCH_SWEEP || k == Kind::PITCH_SINE || k == Kind::PITCH_STEP;
  }
  static bool IsStep(Kind k) { return k == Kind::PITCH_STEP || k == Kind::YAW_STEP; }
  static bool IsSine(Kind k) { return k == Kind::PITCH_SINE || k == Kind::YAW_SINE; }

  struct Leg
  {
    float speed, ramp, time;
  };
  Leg Plan(float distance) const
  {
    const float v = std::min(cfg_.speed, std::sqrt(cfg_.accel * distance));
    const float ramp = v / cfg_.accel;
    return {v, ramp, distance / v + ramp};
  }

  GimbalTrajConfigV1 cfg_{};
  Kind kind_ = Kind::NONE;
  float origin_ = 0, amp_ = 0, time_ = 0, duration_ = 0, brake_at_ = 0;
  Leg half_{}, full_{};
};
