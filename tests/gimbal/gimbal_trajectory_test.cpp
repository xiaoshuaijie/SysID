#include <array>
#include <bit>
#include <cassert>
#include <cstddef>
#include <cstdio>

#include "GimbalTrajectory.hpp"

using T = GimbalTrajectory;
using K = T::Kind;
using C = GimbalTrajConfigV1;

static void ValidatePlan()
{
  static_assert(sizeof(C) == 52 && offsetof(C, pit_center) == 4);
  C c;
  for (auto k : {K::PITCH_SWEEP, K::PITCH_SINE, K::PITCH_STEP})
  {
    c.kind = uint8_t(k);
    c.pit_amp = 0.125f;
    assert(T::Validate(c, -0.126f, 0.126f));
    assert(!T::Validate(c, -0.125f, 0.2f));
    assert(!T::Validate(c, -0.2f, 0.125f));
    assert(!T::Validate(c, -0.2f, 0.12f));
    c.pit_margin_rad = 0.049f;
    assert(!T::Validate(c, -1, 1));
    c.pit_margin_rad = 0.05f;
  }
  for (auto k : {K::YAW_TRAP, K::YAW_STEP, K::YAW_SINE})
  {
    c.kind = uint8_t(k);
    assert(T::Validate(c, -0.01f, 0.01f));
    assert(!T::Validate(c, 0, 1));
    assert(!T::Validate(c, -1, 0));
  }
  for (int i = 1; i <= 12; ++i)
  {
    auto words = std::bit_cast<std::array<uint32_t, 13>>(c);
    words[i] = 0x7fc00000;
    assert(!T::Validate(std::bit_cast<C>(words), -1, 1));
  }
  assert(!T::Validate(c, 1, -1) && !T::Validate(c, -1, INFINITY));
  auto invalid = [](C x) { assert(!T::Validate(x, -1, 1)); };
  for (auto field : {&C::speed, &C::accel, &C::freq_hz, &C::max_duration_s, &C::yaw_amp})
  {
    C bad = c;
    bad.*field = 41;
    invalid(bad);
  }
  c.freq_hz = 6;  // Combined acceleration cap.
  invalid(c);
  c.freq_hz = 1;
  c.cycles = 21;
  invalid(c);
  c.cycles = 0;
  invalid(c);
  invalid(C{});
}

static void Profile(K kind)
{
  C c;
  c.kind = uint8_t(kind);
  c.cycles = 2;
  const bool pitch =
      kind == K::PITCH_SWEEP || kind == K::PITCH_SINE || kind == K::PITCH_STEP;
  const bool step = kind == K::PITCH_STEP || kind == K::YAW_STEP;
  const float origin = 3.1f;
  T traj;
  assert(traj.Start(c, -0.2f, 0.2f, origin));
  float high = 0, low = 0;
  constexpr float dt = 0.001f;
  int checked = 0;
  auto s = traj.At(0);
  for (int i = 0; !s.finished; ++i)
  {
    assert(i < 30000 && s.active && s.has_analytic_accel == !step);
    const float q = pitch ? s.pit_ref : s.yaw_ref_unwrapped - origin;
    const float v = pitch ? s.pit_dot : s.yaw_dot;
    const float a = pitch ? s.pit_ddot : s.yaw_ddot;
    assert(std::abs(q) <= (pitch ? c.pit_amp : c.yaw_amp) + 1e-6f);
    assert(pitch ? s.yaw_ref_unwrapped == origin : s.pit_ref == c.pit_center);
    high = std::max(high, q);
    low = std::min(low, q);
    auto next = traj.Step(dt);
    if (step)
    {
      assert(v == 0 && a == 0);
      const float amp = pitch ? c.pit_amp : c.yaw_amp;
      assert(std::abs(q) < 1e-6f || std::abs(std::abs(q) - amp) < 1e-6f);
    }
    else
    {
      const float vn = pitch ? next.pit_dot : next.yaw_dot;
      const float an = pitch ? next.pit_ddot : next.yaw_ddot;
      const float qn = pitch ? next.pit_ref : next.yaw_ref_unwrapped - origin;
      assert(std::abs(vn - v) <= 40.1f * dt);
      if (!next.finished && std::abs(a - an) < 0.2f)
      {
        assert(std::abs((qn - q) / dt - 0.5f * (v + vn)) < 0.003f);
        assert(std::abs((vn - v) / dt - 0.5f * (a + an)) < 0.03f);
        ++checked;
      }
    }
    s = next;
  }
  assert(step || checked > 100);
  assert(high > 0.04f && low < -0.04f);
  assert(!s.active && s.pit_dot == 0 && s.yaw_dot == 0);
  if (kind == K::YAW_TRAP)
  {
    assert(high + origin > std::numbers::pi_v<float>);
    assert(high <= c.yaw_amp - T::STOP_MARGIN - c.speed * T::T_DELAY + 1e-6f);
    assert(s.yaw_ref_unwrapped == origin);
  }
}

int main()
{
  ValidatePlan();
  for (unsigned k = 1; k <= 6; ++k) Profile(K(k));
  for (float amp : {0.02f, 0.05f, 0.4f, 1.8f})
    for (float accel : {0.5f, 10.0f, 40.0f})
    {
      C c{.kind = uint8_t(K::YAW_TRAP), .yaw_amp = amp, .speed = 6, .accel = accel};
      T t;
      assert(t.Start(c, -1, 1, -3.14f));
      auto s = t.At(0);
      for (int i = 0; !s.finished; ++i)
      {
        assert(i < 30000);
        s = t.Step(i % 2 ? 0.0013f : 0.0037f);
        assert(std::abs(s.yaw_ref_unwrapped + 3.14f) <= amp - T::STOP_MARGIN + 1e-6f);
      }
      assert(s.yaw_dot == 0 && s.yaw_ref_unwrapped == -3.14f);
    }
  std::puts("gimbal_trajectory_test passed");
}
