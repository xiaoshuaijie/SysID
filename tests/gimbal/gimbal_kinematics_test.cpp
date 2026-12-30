#ifdef TEST_AUTO_GIMBAL
#include "Modules/xiaoshuaijie/AutoGimbal/AutoGimbalKinematics.hpp"
using K = AutoGimbalKinematics;
template <typename Mode>
using ModeSync = AutoGimbalModeSync<Mode>;
#else
#include "Modules/FHU-RoboMaster/Gimbal/GimbalKinematics.hpp"
using K = GimbalKinematics;
template <typename Mode>
using ModeSync = GimbalModeSync<Mode>;
#endif

#include <barrier>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>
#include <thread>

constexpr float NAN_VALUE = std::numeric_limits<float>::quiet_NaN();
constexpr float INF = std::numeric_limits<float>::infinity();

static void CheckEulerRates()
{
  constexpr float PI = std::numbers::pi_v<float>;
  const auto level = K::ComputeEulerRates(0, 0, 1, -2);
  assert(level.pitch == 1 && level.yaw == -2);
  for (float sign : {-1.0f, 1.0f})
  {
    const auto tilted = K::ComputeEulerRates(0, sign * PI / 3, 3, 1);
    assert(tilted.pitch == 3 && std::abs(tilted.yaw - 2) < 1e-6f);
    const auto limit = K::ComputeEulerRates(0, sign * PI / 2, 3, -1);
    assert(limit.pitch == 3 && limit.yaw == -5);
    assert(K::ComputeEulerRates(0, sign * PI, 0, 1).yaw == 5);

    // Reconstruct body rates for simultaneous pitch and yaw with either roll sign.
    const float roll = sign * 0.4f;
    const float pitch = -0.3f;
    const float gyro_y = 2 * std::cos(roll) - 3 * std::sin(roll) * std::cos(pitch);
    const float gyro_z = -2 * std::sin(roll) - 3 * std::cos(roll) * std::cos(pitch);
    const auto rates = K::ComputeEulerRates(roll, pitch, gyro_y, gyro_z);
    assert(std::abs(rates.pitch - 2) < 1e-6f);
    assert(std::abs(rates.yaw + 3) < 1e-6f);
  }
}

#ifdef TEST_AUTO_GIMBAL
static void CheckEffectiveTorque()
{
  constexpr float LIMIT = K::LEGACY_GM6020_TORQUE_LIMIT;
  for (float sign : {-1.0f, 1.0f})
  {
    assert(K::ComputeEffectiveTorque(sign, 1, 75) == sign);
    assert(K::ComputeEffectiveTorque(sign * LIMIT, 1, 25) == sign * LIMIT);
    assert(K::ComputeEffectiveTorque(sign * 5, 1, 25) == sign * LIMIT);
    assert(K::ComputeEffectiveTorque(sign, 1, 75.01f) == 0);
    assert(K::ComputeEffectiveTorque(sign, 0, 25) == 0);
    assert(K::ComputeEffectiveTorque(sign, 2, 25) == 0);
  }
  for (float bad : {NAN_VALUE, INF, -INF})
  {
    assert(K::ComputeEffectiveTorque(bad, 1, 25) == 0);
    assert(K::ComputeEffectiveTorque(1, 1, bad) == 0);
  }
}
#endif

static void CheckFeedforward()
{
  const auto ff = K::ComputeInertiaFeedforward;
  // A changing rate must contribute nothing in the analytic branch, even at zero.
  for (float accel : {-3.0f, -0.0001f, 0.0f, 0.0001f, 3.0f})
  {
    assert(K::ComputeInertiaFeedforward(10, -10, accel, true, 0.001f, 0.5f) ==
           0.5f * accel);
  }
  for (float sign : {-1.0f, 1.0f})
  {
    assert(ff(0, 0, sign * 400, true, 0.001f, 0.5f, 50) == sign * 25);
    assert(ff(sign * 3, sign * 2, 99, false, 0.125f, 0.5f, 200) == sign * 4);
    assert(K::ComputeInertiaFeedforward(sign * 10, 0, 0, false, 0.001f, 0.5f) ==
           sign * 100);
  }
  for (bool analytic : {false, true})
  {
    for (float bad : {0.0f, -1.0f, NAN_VALUE, INF, -INF})
    {
      assert(ff(1, 0, 2, analytic, bad, 1, 200) == 0);
      assert(ff(1, 0, 2, analytic, 0.001f, bad, 200) == 0);
      assert(ff(1, 0, 2, analytic, 0.001f, 1, bad) == 0);
    }
    for (float bad : {NAN_VALUE, INF, -INF})
    {
      assert(ff(bad, 0, 2, analytic, 0.001f, 1, 200) == 0);
      assert(ff(1, bad, 2, analytic, 0.001f, 1, 200) == 0);
      assert(ff(1, 0, bad, analytic, 0.001f, 1, 200) == 0);
    }
  }
}

static void CheckAntiWindup()
{
#ifdef TEST_AUTO_GIMBAL
  static_assert(K::LEGACY_GM6020_TORQUE_LIMIT == 2.223f);
  LibXR::PID<float> pid(LibXR::PID<float>::Param{.i = 2.0f, .i_limit = 5.0f});
  for (float sign : {-1.0f, 1.0f})
  {
    const float prev = sign * 0.25f;
    pid.SetIntegralError(prev);
    // The PID alone is within bounds. Feedforward saturates the driver.
    const float total = pid.Calculate(sign, 0, 0.125f) + sign * 2;
    assert(total == sign * 2.75f);
    assert(K::ApplyDriverAntiWindup(pid, prev, total) == sign * 2.5f);
    assert(pid.GetIntegralError() == prev);

    const float unwind = pid.Calculate(-sign, 0, 0.125f) + sign * 3;
    assert(K::ApplyDriverAntiWindup(pid, prev, unwind) == unwind);
    assert(pid.GetIntegralError() == sign * 0.125f);

    pid.SetIntegralError(prev);
    const float normal = pid.Calculate(sign, 0, 0.125f);
    assert(K::ApplyDriverAntiWindup(pid, prev, normal) == normal);
    assert(K::ApplyDriverAntiWindup(pid, prev, normal, 0.75f) == normal);
    assert(pid.GetIntegralError() == sign * 0.375f);
    assert(K::ApplyDriverAntiWindup(pid, prev, normal, 0.6f) == sign * 0.5f);
    assert(pid.GetIntegralError() == prev);
  }
  pid.SetI(0);
  pid.SetIntegralError(1);
  assert(K::ApplyDriverAntiWindup(pid, 0, 3) == 3 && pid.GetIntegralError() == 1);
#else
  // The same request exceeds the smaller PID limit but fits under the larger one.
  for (float sign : {-1.0f, 1.0f})
  {
    for (float limit : {1.0f, 3.0f})
    {
      LibXR::PID<float> pid(
          LibXR::PID<float>::Param{.i = 2.0f, .i_limit = 5.0f, .out_limit = limit});
      pid.SetIntegralError(sign * 1.25f);
      const float out = K::CalculateYawRate(pid, sign, sign, 0, 0.125f);
      assert(out == sign * (limit == 1.0f ? 1.0f : 2.75f));
      assert(pid.GetIntegralError() == sign * (limit == 1.0f ? 1.25f : 1.375f));

      // A steady target with opposite rate error can unwind while saturated.
      const float previous = pid.GetIntegralError();
      K::CalculateYawRate(pid, sign, sign, 2 * sign, 0.125f);
      assert(pid.GetIntegralError() == previous - sign * 0.125f);
    }
  }
#endif
}

enum class Mode : uint8_t
{
  RELAX,
  COMMON,
  LOW
};

static void CheckModeSync()
{
  ModeSync<Mode> sync;
  Mode mode{};
  bool forced = true;
  assert(!sync.HasPendingRelax());
  sync.ConsumeOnControlThread(mode, forced);
  assert(mode == Mode::RELAX && !forced);
  sync.RequestMode(Mode::LOW, false);
  sync.RequestMode(Mode::COMMON, false);
  sync.ConsumeOnControlThread(mode, forced);
  assert(mode == Mode::COMMON && !forced);

  // Loss of control between solving and sending. A restart cannot erase the stop.
  for (int i = 0; i < 4; ++i)
  {
    sync.RequestMode(Mode::RELAX, true);
    assert(sync.HasPendingRelax());
    sync.RequestMode(Mode::COMMON, false);
    assert(sync.HasPendingRelax());
    sync.ConsumeOnControlThread(mode, forced);
    assert(forced && mode == Mode::COMMON);
    assert(!sync.HasPendingRelax());
    // After the forced stopped tick, resume the retained mode without another event.
    sync.ConsumeOnControlThread(mode, forced);
    assert(!forced && mode == Mode::COMMON);
  }
  sync.RequestMode(Mode::RELAX, true);
  sync.RequestMode(Mode::RELAX, true);
  sync.ConsumeOnControlThread(mode, forced);
  assert(forced && mode == Mode::RELAX);
  sync.ConsumeOnControlThread(mode, forced);
  assert(mode == Mode::RELAX && !forced);
}

static void CheckConcurrentPublishers()
{
  ModeSync<Mode> sync;
  constexpr int ROUNDS = 1000;
  std::barrier phase(3);
  auto publish = [&](Mode mode)
  {
    for (int i = 0; i < ROUNDS; ++i)
    {
      phase.arrive_and_wait();
      sync.RequestMode(mode, mode == Mode::RELAX);
      phase.arrive_and_wait();
    }
  };
  std::thread lost(publish, Mode::RELAX);
  std::thread start(publish, Mode::COMMON);
  for (int i = 0; i < ROUNDS; ++i)
  {
    Mode mode{};
    bool first, second;
    phase.arrive_and_wait();
    sync.ConsumeOnControlThread(mode, first);
    phase.arrive_and_wait();
    assert(sync.HasPendingRelax() == !first);
    sync.ConsumeOnControlThread(mode, second);
    assert(first != second);
    assert(!sync.HasPendingRelax());
  }
  lost.join();
  start.join();
}

int main()
{
  CheckEulerRates();
#ifdef TEST_AUTO_GIMBAL
  CheckEffectiveTorque();
#endif
  CheckFeedforward();
  CheckAntiWindup();
  CheckModeSync();
  CheckConcurrentPublishers();
  std::puts("Gimbal kinematics and mode sync checks passed.");
}
