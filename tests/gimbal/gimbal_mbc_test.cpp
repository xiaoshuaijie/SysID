// Standalone host test. AutoGimbalMbc needs only the C++ standard library.
#include <cassert>
#include <cmath>
#include <limits>
#include <type_traits>

#include "Modules/xiaoshuaijie/AutoGimbal/AutoGimbalMbc.hpp"

static AutoGimbalMbc::Param Model(bool pitch, bool yaw)
{
  // Synthetic coefficients. A disabled axis deliberately has no inertia or gains.
  AutoGimbalMbc::Param p{};
  p.enable_pit = pitch;
  p.enable_yaw = yaw;
  p.fric_eps = 0.15f;
  if (pitch)
  {
    p.j_pit = 0.02f;
    p.pit_kp = 100;
    p.pit_kd = 10;
    p.pit_wo = 20;
    p.pit_wmax = 4;
    p.pit_torque_max = 1;
  }
  if (yaw)
  {
    p.j_yaw0 = 0.03f;
    p.j_yaw_c2 = 0.01f;
    p.yaw_kp = 80;
    p.yaw_kd = 10;
    p.yaw_wo = 20;
    p.yaw_wmax = 5;
    p.yaw_torque_max = 1.5f;
  }
  return p;
}

static void CheckAxes(bool pitch, bool yaw)
{
  auto p = Model(pitch, yaw);
  assert(AutoGimbalMbc::Valid(p));
  AutoGimbalMbc m(p);
  m.Reset(0, 0);
  float pit_cmd = -0.7f, yaw_cmd = 0.6f;
  auto step = [&]()
  {
    m.Step(0.001f, 0.1f, -0.1f, 0, 0, 0, 0, 0, {}, 0.25f, pit_cmd, yaw_cmd);
    m.Applied(pit_cmd, yaw_cmd);
  };
  step();
  assert(std::abs(pit_cmd - (pitch ? 0.45f : -0.7f)) < 1e-6f);
  assert(std::abs(yaw_cmd - (yaw ? -0.32f : 0.6f)) < 1e-6f);
  for (int i = 0; i < 100; ++i)
  {
    step();
    assert(pitch ? std::abs(pit_cmd) <= p.pit_torque_max : pit_cmd == -0.7f);
    assert(yaw ? std::abs(yaw_cmd) <= p.yaw_torque_max : yaw_cmd == 0.6f);
  }
  m.Reset(0, 0);
  step();
  assert(m.GetTerms().eso_pit == 0 && m.GetTerms().eso_yaw == 0);
}

static void CheckBandwidth()
{
  for (bool pitch : {false, true})
  {
    auto p = Model(pitch, !pitch);
    auto& wo = pitch ? p.pit_wo : p.yaw_wo;
    for (float valid : {0.0f, 119.0f, std::nextafter(120.0f, 0.0f)})
    {
      wo = valid;
      assert(AutoGimbalMbc::Valid(p));
    }
    for (float invalid : {-1.0f, 120.0f, 300.0f, std::numeric_limits<float>::infinity(),
                          std::numeric_limits<float>::quiet_NaN()})
    {
      wo = invalid;
      assert(!AutoGimbalMbc::Valid(p));
    }
  }
}

static void CheckDisturbanceLimit(float wo, float dt)
{
  auto p = Model(true, true);
  // Stall both axes against sustained friction compensation above available torque.
  p.pit_wo = p.yaw_wo = wo;
  p.pit_b = p.yaw_b = 1.0f;
  assert(AutoGimbalMbc::Valid(p));
  for (float sign : {-1.0f, 1.0f})
  {
    for (float pitch : {0.0f, 0.8f})
    {
      AutoGimbalMbc m(p);
      m.Reset(0, 0);
      float pit_cmd = 0, yaw_cmd = 0;
      const AutoGimbalMbc::Reference ref{sign * 10, 0, -sign * 10, 0};
      for (int i = 0; i < 2000; ++i)
      {
        m.Step(dt, 0, 0, pitch, 0, 0, 0, 0, ref, 0, pit_cmd, yaw_cmd);
        m.Applied(pit_cmd, yaw_cmd);
        assert(pit_cmd == sign * p.pit_torque_max);
        assert(yaw_cmd == -sign * p.yaw_torque_max);
        // Terms expose -J*z2. The yaw inertia changes with pitch.
        assert(std::abs(m.GetTerms().eso_pit) <= 2 * p.pit_torque_max + 1e-6f);
        assert(std::abs(m.GetTerms().eso_yaw) <= 2 * p.yaw_torque_max + 1e-6f);
      }
      assert(std::abs(m.GetTerms().eso_pit + sign * 2 * p.pit_torque_max) < 1e-6f);
      assert(std::abs(m.GetTerms().eso_yaw - sign * 2 * p.yaw_torque_max) < 1e-6f);
    }
  }
}

static void CheckUnsaturatedEuler()
{
  auto p = Model(true, false);
  p.pit_wo = 119;
  AutoGimbalMbc m(p);
  m.Reset(0, 0);
  float pit_cmd = 0, yaw_cmd = 0;
  constexpr float DT = AutoGimbalMbc::MAX_DT;
  m.Step(DT, 0, 0, 0, 0.1f, 0, 0, 0, {}, 0, pit_cmd, yaw_cmd);
  const float z2 = DT * p.pit_wo * p.pit_wo * 0.1f;
  assert(m.GetTerms().eso_pit == -p.j_pit * z2);
}

static void CheckFixedConfiguration()
{
  static_assert(!std::is_copy_assignable_v<AutoGimbalMbc>);
  auto p = Model(true, true);
  AutoGimbalMbc m(p);
  m.Reset(0, 0);
  auto step = [&]()
  {
    float pit_cmd = 0, yaw_cmd = 0;
    m.Step(0.001f, 0, 0, 0.5f, 1, -2, 0, 0, {}, 0, pit_cmd, yaw_cmd);
    m.Applied(pit_cmd, yaw_cmd);
  };
  step();
  assert(m.GetTerms().eso_pit != 0 && m.GetTerms().eso_yaw != 0);
  p.yaw_wo = 120;
  p.enable_pit = false;
  assert(!AutoGimbalMbc::Valid(p));
  assert(m.GetParam().enable_pit && m.GetParam().yaw_wo == 20);
  m.Reset(1, -2);
  step();
  assert(m.GetTerms().eso_pit == 0 && m.GetTerms().eso_yaw == 0);
  // Nonzero pitch changes inertia, but the supplied yaw rate is already an Euler rate.
  const float jy = p.j_yaw0 + p.j_yaw_c2 * std::cos(1.0f);
  assert(std::abs(m.GetTerms().fb_yaw - jy * p.yaw_kd * 2) < 1e-6f);
}

int main()
{
  CheckBandwidth();
  CheckDisturbanceLimit(20, 0.001f);
  CheckDisturbanceLimit(119, AutoGimbalMbc::MAX_DT);
  CheckUnsaturatedEuler();
  CheckFixedConfiguration();

  for (bool pitch : {false, true})
    for (bool yaw : {false, true}) CheckAxes(pitch, yaw);

  auto p = Model(true, false);
  p.j_pit = 0;
  assert(!AutoGimbalMbc::Valid(p));
  p = Model(false, true);
  p.j_yaw_s2 = p.j_yaw0;
  assert(!AutoGimbalMbc::Valid(p));

  // A Pitch cross term must use the selected Yaw PID request.
  p = Model(true, false);
  p.pit_yaw_acc = 0.01f;
  assert(!AutoGimbalMbc::Valid(p));
  p.j_yaw0 = 0.04f;
  assert(AutoGimbalMbc::Valid(p));
  AutoGimbalMbc m(p);
  float pit_cmd = 0, yaw_cmd = 0.4f;
  m.Step(0.001f, 0, 0, 0, 0, 0, 0, 0, {}, 0, pit_cmd, yaw_cmd);
  assert(std::abs(pit_cmd - 0.1f) < 1e-6f && yaw_cmd == 0.4f);
}
