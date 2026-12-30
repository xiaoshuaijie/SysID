#ifdef TEST_AUTO_GIMBAL
#include "Modules/xiaoshuaijie/AutoGimbal/AutoGimbalGuard.hpp"
#include "Modules/xiaoshuaijie/AutoGimbal/AutoGimbalKinematics.hpp"
using Guard = AutoGimbalGuard;
using K = AutoGimbalKinematics;
#else
#include "Modules/FHU-RoboMaster/Gimbal/GimbalGuard.hpp"
#include "Modules/FHU-RoboMaster/Gimbal/GimbalKinematics.hpp"
using Guard = GimbalGuard;
using K = GimbalKinematics;
#endif

#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>

static bool HasImuStarted(const Guard& guard)
{
#ifdef TEST_AUTO_GIMBAL
  return guard.GetImuState() != Guard::ImuState::WAITING;
#else
  return guard.HasImuStarted();
#endif
}

static void CheckStartup()
{
  Guard guard;
  assert(!HasImuStarted(guard));
  // Early enable, no data, one topic only, then a stale counterpart.
  for (int n = 0; n < 41000; ++n)
    assert(!guard.Allow(true, UINT64_MAX, UINT64_MAX, 1000, true, 0, 0));
  assert(!guard.Allow(true, UINT64_MAX, 1000, 1000, true, 0, 0));
  assert(!guard.Allow(true, 1000, UINT64_MAX, 1000, true, 0, 0));
  assert(!guard.Allow(true, 50001, 1000, 1000, true, 0, 0));
  assert(!HasImuStarted(guard));
  assert(guard.Allow(true, 800, 900, 1000, true, 0, 0));
  assert(HasImuStarted(guard));

  // Restored availability cannot clear an active fault, even after a long wait.
  assert(!guard.Allow(true, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(HasImuStarted(guard));
  for (int n = 0; n < 41000; ++n) assert(!guard.Allow(true, 800, 900, 1000, true, 0, 0));
  assert(!guard.Allow(false, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(HasImuStarted(guard));
  assert(!guard.Allow(true, 0, UINT64_MAX, 1000, true, 0, 0));
  assert(!guard.Allow(true, 0, 0, 1000, true, 0, 0));
  assert(!guard.Allow(false, 0, 0, 1000, true, 0, 0));
  assert(guard.Allow(true, 0, 0, 1000, true, 0, 0));

  // Valid samples received while relaxed also end the one-time exception.
  Guard relaxed;
  assert(!relaxed.Allow(false, 0, 0, 1000, true, 0, 0));
  assert(HasImuStarted(relaxed));
  assert(!relaxed.Allow(true, 50001, 0, 1000, true, 0, 0));
  assert(!relaxed.Allow(true, 0, 0, 1000, true, 0, 0));

  Guard invalid;
  assert(!invalid.Allow(true, 0, 0, 1000, true, 0, 0, false));
  assert(!HasImuStarted(invalid));
  assert(!invalid.Allow(true, 0, 0, 1000, true, 0, 0));
  assert(!invalid.Allow(false, 0, 0, 1000, true, 0, 0));
  assert(invalid.Allow(true, 0, 0, 1000, true, 0, 0));
}

static void CheckGuard()
{
  Guard guard;
  auto rearm = [&]()
  {
    assert(!guard.Allow(true, 0, 0, 1000, true, 0.1f, 0));
    assert(!guard.Allow(false, 0, 0, 1000, true, 0, 0));
    assert(guard.Allow(true, 0, 0, 1000, true, 0, 0));
  };
  assert(guard.Allow(true, 1000, 1000, 1000, true, 0, 0));
  assert(!guard.Allow(true, UINT64_MAX, 1000, 1000, true, 0, 0));
  rearm();
  assert(guard.Allow(true, 50000, 50000, 1000, true, 0, 0));
  assert(!guard.Allow(true, 50001, 0, 1000, true, 0, 0));
  rearm();
  assert(!guard.Allow(true, 0, 50001, 1000, true, 0, 0));
  rearm();
  assert(!guard.Allow(true, 0, 0, 1000, false, 0, 0));
  rearm();
  assert(!guard.Allow(true, 0, 0, 0, true, 0, 0));
  rearm();
  assert(!guard.Allow(true, 0, 0, 50001, true, 0, 0));
  rearm();
  constexpr float nan = std::numeric_limits<float>::quiet_NaN();
  assert(!guard.Allow(true, 0, 0, 1000, true, nan, 0));
  rearm();
  assert(!guard.Allow(true, 0, 0, 1000, true, 0, nan));
  rearm();
  assert(!guard.CheckOutput(0, nan));
  rearm();
  assert(!guard.CheckOutput(nan, 0));
  rearm();
  for (int n = 0; n < 500; ++n) assert(guard.Allow(true, 0, 0, 1000, true, 0, 0));
  for (int n = 0; n < 49; ++n) assert(guard.Allow(true, 0, 0, 1000, true, 0, -0.6f));
  assert(!guard.Allow(true, 0, 0, 1000, true, 0, -0.6f));
  rearm();
  for (int n = 0; n < 500; ++n)
    assert(guard.Allow(true, 0, 0, 1000, true, (n % 2) * 0.001f, 1.0f));
}

static void CheckIntegral()
{
  LibXR::PID<float> pid(
      LibXR::PID<float>::Param{1.0f, 0.32f, 0.22f, 0.0f, 0.60f, 2.4f, false});
  for (float sign : {-1.0f, 1.0f})
  {
    pid.Reset();
    for (int n = 0; n < 2000; ++n)
      K::CalculateYawRate(pid, sign, sign, 0.5f * sign, 0.001f);
    assert(pid.GetIntegralError() == sign * 0.60f);
    // A saturated reversal must not restore the old integral.
#ifdef TEST_AUTO_GIMBAL
    K::CalculateYawRate(pid, -sign, sign, 0, 0.001f, -3.0f * sign);
#else
    assert(K::CalculateYawRate(pid, -10 * sign, sign, 0, 0.001f) == -2.4f * sign);
#endif
    assert(pid.GetIntegralError() == 0);
    pid.SetIntegralError(0.60f * sign);
    // Direct reversal. Old I must no longer oppose the first new command.
    float out = K::CalculateYawRate(pid, -0.5f * sign, sign, 0, 0.001f);
    assert(std::abs(out + sign * 0.16011f) < 1e-6f);
    assert(std::abs(pid.GetIntegralError() + sign * 0.0005f) < 1e-6f);
    pid.SetIntegralError(0.60f * sign);
    for (int n = 0; n < 500; ++n)
    {
      out = K::CalculateYawRate(pid, 0, n == 0 ? sign : 0, 0.5f * sign, 0.001f);
      assert(std::abs(out + sign * 0.16011f) < 1e-6f && pid.GetIntegralError() == 0);
      assert(pid.LastFeedback() == 0.5f * sign);
    }
    assert(K::CalculateYawRate(pid, 0, 0, 0, 0.001f) == 0);
    out = K::CalculateYawRate(pid, -0.5f * sign, 0, 0, 0.001f);
    assert(std::abs(out + sign * 0.16011f) < 1e-6f);
    K::CalculateYawRate(pid, sign * 0.005f, -0.5f * sign, 0, 0.001f);
    assert(pid.GetIntegralError() == 0);
  }
}

int main()
{
  CheckStartup();
  CheckGuard();
  CheckIntegral();
  std::puts("Gimbal guard and yaw integral checks passed.");
}
