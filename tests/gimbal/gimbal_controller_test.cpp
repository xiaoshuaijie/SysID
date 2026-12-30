// -fno-access-control lets the host drive a single tick without a running RTOS.
#include <cassert>
#include <cmath>
#include <cstdio>
#include <limits>
#include <numbers>

#ifdef TEST_AUTO_GIMBAL
#include "AutoGimbal.hpp"
using Controller = AutoGimbal;
using Mode = AutoGimbalEvent;
#else
#include "Gimbal.hpp"
using Controller = Gimbal;
using Mode = GimbalEvent;
#endif

using Param = Controller::Param;

static Param Helm()
{
  Param p{};
  p.pid_yaw_angle = {1, 5, 0, 0, 0, 5, true};
  p.pid_yaw_omega = {1, 0.32f, 0.22f, 0, 0.60f, 2.4f, false};
  p.pid_pit_angle = {1, 8, 0, 0, 0, 10, false};
  p.pid_pit_omega = {1, 0.35f, 0.5f, 0, 0.357f, 2.5f, false};
  p.pit_min_angle = 1.658233f;
  p.pit_max_angle = 2.2580197f;
  p.pit_zero = 1.9558252f;
  p.reverse_flag = true;
  return p;
}

static void CheckControl(Param p)
{
  CMD cmd;
  TestMotor pit, yaw;
  pit.fb.abs_angle = p.pit_zero;
#ifdef TEST_AUTO_GIMBAL
  Controller c(cmd, pit, yaw, p);
  const bool valid = AutoGimbalMbc::Valid(p.mbc);
  const bool pitch_mbc = p.mbc.enable_pit && valid;
  const bool yaw_mbc = p.mbc.enable_yaw && valid;
  assert(c.mbc_.GetParam().enable_pit == pitch_mbc);
  assert(c.mbc_.GetParam().enable_yaw == yaw_mbc);
#else
  Controller c(cmd, pit, yaw, nullptr, p);
  constexpr bool pitch_mbc = false, yaw_mbc = false;
#endif
  auto mode = [&](Mode m) { c.GetEvent().Active(static_cast<uint32_t>(m)); };
  c.last_online_time_ = LibXR::Timebase::GetMicroseconds();
  auto tick = [&](bool fresh = true)
  {
    LibXR::Timebase::now += 1000;
    if (fresh) c.gyro_timestamp_us_ = c.euler_timestamp_us_ = LibXR::Timebase::now;
    c.Update();
#ifdef ORIGINAL_GIMBAL
    c.Control();
#else
    if (c.PrepareControl())
    {
      c.ParseCMD();
      c.Control();
    }
#endif
  };

  mode(Mode::SET_MODE_COMMON);
  c.cmd_data_.pit = 1;
  tick(false);
  assert(!pit.commands && c.target_pit_cmd_ == 0);
  c.euler_.Pitch() = 0.1f;
  c.euler_.Yaw() = 0.4f;
  c.cmd_data_.yaw = -1;
  tick();
  const float initial = c.target_pit_cmd_;
  const float integral = c.pid_pit_omega_.GetIntegralError();
  assert(std::abs(initial - 0.1f - 0.004f * M_PI) < 1e-6f);
  assert(pit.torque > 0 && yaw.torque < 0);
  mode(Mode::SET_MODE_LOW_SENSITIVITY);
  tick();
  assert(std::abs(c.target_pit_cmd_ - initial - 0.0004f * M_PI) < 1e-6f);
  if (!pitch_mbc) assert(c.pid_pit_omega_.GetIntegralError() > integral);
  mode(Mode::SET_MODE_COMMON);
  tick();

  // An external absolute reference must replace both targets on every tick.
  cmd.mode = CMD::Mode::AI;
  cmd.ai = true;
  c.cmd_data_ = {.yaw = 0.25f,
                 .pit = 0.15f,
                 .rol = 0,
                 .yaw_dot = -0.3f,
                 .yaw_ddot = -2,
                 .pit_dot = 0.2f,
                 .pit_ddot = 3,
                 .rol_dot = 0,
                 .rol_ddot = 0};
  for (int i = 0; i < 20; ++i)
  {
    c.cmd_data_.pit += 0.0002f;
    c.cmd_data_.yaw -= 0.0003f;
    tick();
    assert(c.target_pit_cmd_ == c.cmd_data_.pit);
    assert(std::abs(c.target_yaw_cmd_ - c.cmd_data_.yaw) < 1e-6f);
    assert(c.target_pit_dot_ == 0.2f && c.target_pit_ddot_ == 3);
    assert(c.target_yaw_dot_ == -0.3f && c.target_yaw_ddot_ == -2);
    assert(pit.torque > 0 && yaw.torque < 0);
    std::printf("%d %.8g %.8g %.8g %.8g\n", int(c.current_mode_), c.target_pit_cmd_,
                float(c.target_yaw_cmd_), pit.torque, yaw.torque);
  }
  assert((c.pid_pit_omega_.GetIntegralError() == 0) == pitch_mbc);
  assert((c.pid_yaw_omega_.GetIntegralError() == 0) == yaw_mbc);
#ifdef TEST_AUTO_GIMBAL
  assert(c.mbc_ready_ == (pitch_mbc || yaw_mbc));
  assert((c.mbc_.GetTerms().eso_pit != 0) == pitch_mbc);
  assert((c.mbc_.GetTerms().eso_yaw != 0) == yaw_mbc);
#endif
  for (float sign : {-1.0f, 1.0f})
  {
    c.cmd_data_.pit = sign * 10;
    c.cmd_data_.yaw_dot = -sign * 100;
    c.cmd_data_.pit_dot = sign * 100;
    tick();
    const float limit = sign > 0 ? p.pit_max_angle : p.pit_min_angle;
    assert(std::abs(c.target_pit_cmd_ - (0.1f + limit - p.pit_zero)) < 1e-6f);
#if defined(TEST_AUTO_GIMBAL) || defined(ORIGINAL_GIMBAL)
    assert(pit.requested_torque == pit.torque && yaw.requested_torque == yaw.torque);
#else
    // The ordinary controller passes both PID outputs through to the motor driver.
    assert(pit.requested_torque == sign * p.pid_pit_omega.out_limit);
    assert(yaw.requested_torque == -sign * p.pid_yaw_omega.out_limit);
#endif
    assert(std::abs(pit.torque - sign * (pitch_mbc ? 2.2f : 2.223f)) < 1e-5f);
    assert(std::abs(yaw.torque + sign * (yaw_mbc ? 2.2f : 2.223f)) < 1e-5f);
    std::printf("limit %.8g %.8g %.8g\n", c.target_pit_cmd_, pit.torque, yaw.torque);
  }
  pit.fb.temp = yaw.fb.temp = 76.0f;
  tick();
#if defined(TEST_AUTO_GIMBAL) || defined(ORIGINAL_GIMBAL)
  assert(pit.requested_torque == 0 && yaw.requested_torque == 0);
#else
  assert(pit.requested_torque > 0 && yaw.requested_torque < 0);
#endif
  assert(pit.torque == 0 && yaw.torque == 0);
  pit.fb.temp = yaw.fb.temp = 25.0f;
  LibXR::Timebase::now += 51000;
  tick(false);
  const int count = pit.commands;
  tick();
  assert(pit.commands == count && pit.torque == 0 && yaw.torque == 0);
  cmd.GetEvent().Active(CMD::CMD_EVENT_LOST_CTRL);
  mode(Mode::SET_MODE_COMMON);
  tick();
  assert(pit.commands == count);
  tick();
  assert(pit.commands == count + 1);
#ifndef ORIGINAL_GIMBAL
  const int before = yaw.commands;
  pit.on_control = [&]() { mode(Mode::SET_MODE_RELAX); };
  tick();
  assert(yaw.commands == before && pit.torque == 0 && yaw.torque == 0);
#endif
}

#ifndef ORIGINAL_GIMBAL
static void CheckEulerFeedback(const Param& p)
{
  CMD cmd;
  TestMotor pit, yaw;
#ifdef TEST_AUTO_GIMBAL
  Controller c(cmd, pit, yaw, p);
#else
  Controller c(cmd, pit, yaw, nullptr, p);
#endif
  c.last_online_time_ = LibXR::Timebase::GetMicroseconds();
  LibXR::Timebase::now += 1000;
  c.gyro_timestamp_us_ = c.euler_timestamp_us_ = LibXR::Timebase::now;
  c.Update();

  // Roll 45°, pitch 60° and Euler rates (+1, -1) rad/s.
  c.euler_.Roll() = std::numbers::pi_v<float> / 4;
  c.euler_.Pitch() = std::numbers::pi_v<float> / 3;
  c.gyro_data_.y() = std::numbers::sqrt2_v<float> / 4;
  c.gyro_data_.z() = -3 * std::numbers::sqrt2_v<float> / 4;
  assert(c.FeedbackReady(true));
  c.target_pit_dot_ = 1;
  c.target_yaw_dot_ = -1;
  float pit_out = 0, yaw_out = 0;
  c.Solve(pit_out, yaw_out, c.euler_.Pitch(), 0.0f, 0.001f);
  assert(std::abs(pit_out) < 1e-6f && std::abs(yaw_out) < 1e-6f);
#ifdef TEST_AUTO_GIMBAL
  assert(c.mbc_.GetTerms().eso_pit == 0 && c.mbc_.GetTerms().eso_yaw == 0);
#endif
  c.euler_.Roll() = std::numeric_limits<float>::quiet_NaN();
  assert(!c.FeedbackReady(true));
}
#endif

#if !defined(TEST_AUTO_GIMBAL) && !defined(ORIGINAL_GIMBAL)
static void CheckAxisLimits()
{
  for (float sign : {-1.0f, 1.0f})
  {
    auto p = Helm();
    p.pid_pit_omega = {1, 1.5f, 1, 0, 1, 1, false};
    p.pid_yaw_omega = {1, 1.5f, 1, 0, 1, 3, false};
    p.j_pit = p.j_yaw = 0.25f;
    p.pit_lc = 0.25f;
    p.pit_theta = -sign * static_cast<float>(M_PI / 2);
    p.yaw_k = 0.125f;
    CMD cmd;
    TestMotor pit, yaw;
    Controller c(cmd, pit, yaw, nullptr, p);
    c.motor_yaw_feedback_.omega = sign * 2;
    c.has_analytic_accel_ = true;
    c.target_pit_dot_ = c.target_yaw_dot_ = sign;
    c.target_pit_ddot_ = c.target_yaw_ddot_ = sign * 8;

    // Only the pitch PID saturates. Both axes then add 2.0 inertia and 0.25 compensation.
    float pit_out, yaw_out;
    c.Solve(pit_out, yaw_out, 0, 0.0f, 0.001f);
    assert(c.pid_pit_omega_.LastOutput() == sign);
    assert(c.pid_pit_omega_.GetIntegralError() == 0);
    assert(std::abs(c.pid_yaw_omega_.LastOutput() - sign * 1.501f) < 1e-6f);
    assert(c.pid_yaw_omega_.GetIntegralError() == sign * 0.001f);
    assert(c.pid_pit_omega_.GetFeedForward() == sign * 2.25f);
    assert(c.pid_yaw_omega_.GetFeedForward() == sign * 2.25f);
    assert(std::abs(pit_out - sign * 3.25f) < 1e-6f);
    assert(std::abs(yaw_out - sign * 3.751f) < 1e-6f);

    // Drop inertia on the following tick. The previous compensation must not
    // enter Calculate(), saturate yaw or suppress its next integral update.
    c.target_pit_ddot_ = c.target_yaw_ddot_ = 0;
    c.Solve(pit_out, yaw_out, 0, 0.0f, 0.001f);
    assert(std::abs(pit_out - sign * 1.25f) < 1e-6f);
    assert(std::abs(yaw_out - sign * 1.752f) < 1e-6f);
    assert(c.pid_yaw_omega_.GetIntegralError() == sign * 0.002f);
    c.ResetControllers();
    assert(c.pid_pit_omega_.GetFeedForward() == 0);
    assert(c.pid_yaw_omega_.GetFeedForward() == 0);
  }
}
#endif

int main()
{
#if !defined(TEST_AUTO_GIMBAL) && !defined(ORIGINAL_GIMBAL)
  CheckAxisLimits();
#endif
  auto p = Helm();
#ifdef TEST_AUTO_GIMBAL
  for (bool pitch : {false, true})
    for (bool yaw : {false, true})
    {
      auto& m = p.mbc;
      m.enable_pit = pitch;
      m.enable_yaw = yaw;
      m.j_pit = 0.02f;
      m.j_yaw0 = 0.03f;
      m.pit_kp = m.yaw_kp = 324;
      m.pit_kd = m.yaw_kd = 28.8f;
      m.pit_wo = m.yaw_wo = 30;
      m.pit_wmax = 6;
      m.yaw_wmax = 8;
      m.fric_eps = 0.15f;
      m.pit_torque_max = m.yaw_torque_max = 2.2f;
      CheckEulerFeedback(p);
      CheckControl(p);
    }
  p.mbc.j_pit = p.mbc.j_yaw0 = 0;
#endif
#ifndef ORIGINAL_GIMBAL
  CheckEulerFeedback(p);
#endif
  CheckControl(p);
}
