#pragma once

#include "GimbalTrajectory.hpp"

// Single owner: control thread. Terminal and ISR requests are marshalled by Gimbal.
class GimbalIdent
{
 public:
  enum class State : uint8_t
  {
    DISARMED = 0,
    PRECHECK = 1,
    MOVE_TO_START = 2,
    SETTLING = 3,
    RUNNING = 4,
    BRAKING = 5,
    HOLD = 6,
    CAPTURE_READY = 7,
    FAULT_LATCHED = 8
  };
  enum class AbortReason : uint8_t
  {
    NONE = 0,
    INVALID_CONFIG = 1,
    RC_OFFLINE = 2,
    SWITCH_UNSAFE = 3,
    STICK_INTERVENTION = 4,
    HEARTBEAT_TIMEOUT = 5,
    SENSOR_GUARD = 6,
    SOFT_LIMIT = 7,
    TRACKING_ERROR = 8,
    SUSTAINED_SAT = 9,
    HARD_TIMEOUT = 10,
    HOST_ABORT = 11,
    SWITCH_CHANGED = 12
  };
  enum class RcSwitch : uint8_t
  {
    UNKNOWN = 0,
    TOP = 1,
    MID = 2,
    BOT = 3
  };
  struct Input
  {
    bool rc_online, ctrl_op_mode;
    RcSwitch sw_l, sw_r;
    float right_stick_yaw, right_stick_pit, left_stick_x, left_stick_y, wheel_z;
    bool heartbeat_alive, sensor_ready;
    uint8_t guard_fault;
    float euler_pit, euler_yaw, gyro_y, gyro_z, safe_pit_lo, safe_pit_hi;
    float last_pit_eff, last_yaw_eff, dt;
  };
  struct Output
  {
    GimbalTrajectory::Sample ref{};
    bool override_motors = false, force_relax = false;
    bool start_capture = false, freeze_capture = false, rollback_candidate = false;
  };

  State GetState() const { return state_; }
  AbortReason Reason() const { return reason_; }
  bool Active() const { return state_ >= State::PRECHECK && state_ <= State::HOLD; }
  bool DryRun() const { return cfg_.flags & GimbalTrajConfigV1::FLAG_DRY_RUN; }
  bool TakeoverActive() const { return Active() && !DryRun(); }
  const GimbalTrajConfigV1& Config() const { return cfg_; }
  const Output& GetOutput() const { return out_; }

  static bool SticksCentered(const Input& in)
  {
    for (float x : {in.right_stick_yaw, in.right_stick_pit, in.left_stick_x,
                    in.left_stick_y, in.wheel_z})
      if (!std::isfinite(x) || std::abs(x) > 0.05f) return false;
    return true;
  }

  // The caller must run Step with live feedback before issuing any motor command.
  bool RequestStart(const GimbalTrajConfigV1& cfg, RcSwitch left, RcSwitch right)
  {
    if (state_ != State::DISARMED && state_ != State::CAPTURE_READY) return false;
    *this = {};
    cfg_ = cfg;
    armed_sw_l_ = left;
    armed_sw_r_ = right;
    Enter(State::PRECHECK);
    out_.force_relax = true;
    return true;
  }

  bool ClearFault()
  {
    if (state_ != State::FAULT_LATCHED && state_ != State::CAPTURE_READY) return false;
    *this = {};
    return true;
  }

  void RequestHostAbort() { Abort(AbortReason::HOST_ABORT); }

  void Abort(AbortReason reason)
  {
    if (!Active() || reason == AbortReason::NONE) return;
    reason_ = reason;
    Enter(State::FAULT_LATCHED);
    out_ = {};
    out_.force_relax = out_.freeze_capture = true;
    out_.rollback_candidate =
        reason == AbortReason::SOFT_LIMIT || reason == AbortReason::TRACKING_ERROR ||
        reason == AbortReason::SUSTAINED_SAT || reason == AbortReason::SENSOR_GUARD;
  }

  // Also called immediately before motor dispatch to catch a mid-tick switch edge.
  AbortReason CheckRc(const Input& in) const
  {
    if (!in.rc_online || !in.ctrl_op_mode) return AbortReason::RC_OFFLINE;
    if ((in.sw_l != RcSwitch::TOP && in.sw_l != RcSwitch::MID) ||
        in.sw_r == RcSwitch::UNKNOWN || in.sw_r > RcSwitch::BOT)
      return AbortReason::SWITCH_UNSAFE;
    if (in.sw_l != armed_sw_l_ || in.sw_r != armed_sw_r_)
      return AbortReason::SWITCH_CHANGED;
    if (in.sw_l == RcSwitch::TOP && in.sw_r != RcSwitch::TOP)
      return AbortReason::SWITCH_UNSAFE;
    if (!SticksCentered(in)) return AbortReason::STICK_INTERVENTION;
    return AbortReason::NONE;
  }

  const Output& Step(const Input& in)
  {
    if (!Active()) return out_;
    out_.start_capture = false;
    const auto fault = Check(in);
    if (fault != AbortReason::NONE)
    {
      Abort(fault);
      return out_;
    }
    total_ += in.dt;
    phase_ += in.dt;
    if (total_ >= cfg_.max_duration_s || (state_ == State::MOVE_TO_START && phase_ > 8))
    {
      Abort(AbortReason::HARD_TIMEOUT);
      return out_;
    }

    switch (state_)
    {
      case State::PRECHECK:
      {
        const auto first = trajectory_.At(0);
        pit0_ = in.euler_pit;
        yaw0_ = in.euler_yaw;
        // Steps launch from center, so the first positive edge is captured.
        dp_ = (first.has_analytic_accel ? first.pit_ref : cfg_.pit_center) - pit0_;
        dy_ = first.has_analytic_accel ? first.yaw_ref_unwrapped - yaw0_ : 0;
        // Cubic smoothstep peaks at 1.5 times average speed.
        move_s_ = std::max(0.1f, 3 * std::max(std::abs(dp_), std::abs(dy_)));
        out_.ref = {pit0_, 0, 0, yaw0_, 0, 0, true, false, false};
        Enter(State::MOVE_TO_START);
        break;
      }
      case State::MOVE_TO_START:
      {
        const float t = std::min(1.0f, float(phase_) / move_s_);
        const float q = t * t * (3 - 2 * t);
        const float v = 6 * t * (1 - t) / move_s_;
        const float a = t == 1 ? 0 : (6 - 12 * t) / (move_s_ * move_s_);
        out_.ref = {
            pit0_ + dp_ * q, dp_ * v, dp_ * a, yaw0_ + dy_ * q, dy_ * v, dy_ * a, true,
            false,           false};
        if (t == 1) Enter(State::SETTLING);
        break;
      }
      case State::SETTLING:
        if (phase_ >= cfg_.settle_s)
        {
          Enter(State::RUNNING);
          out_.start_capture = cfg_.flags & GimbalTrajConfigV1::FLAG_CAPTURE_ENABLE;
          out_.ref = trajectory_.At(0);
        }
        break;
      case State::RUNNING:
      case State::BRAKING:
        out_.ref = trajectory_.Step(in.dt);
        // Final deceleration is part of the analytic trajectory, never a rate cut.
        if (state_ == State::RUNNING && trajectory_.Braking())
          Enter(State::BRAKING);
        else if (out_.ref.finished)
          Enter(State::HOLD);
        break;
      case State::HOLD:
        break;
      default:
        break;
    }
    if (!DryRun() && state_ >= State::SETTLING && Active())
    {
      const float yaw_err = std::remainder(out_.ref.yaw_ref_unwrapped - in.euler_yaw,
                                           GimbalTrajectory::TURN);
      if (std::abs(out_.ref.pit_ref - in.euler_pit) > cfg_.max_pit_err_rad ||
          std::abs(yaw_err) > cfg_.max_yaw_err_rad)
        Abort(AbortReason::TRACKING_ERROR);
    }
    if (state_ == State::HOLD && phase_ > 0 && phase_ >= cfg_.hold_s)
    {
      Enter(State::CAPTURE_READY);
      out_.freeze_capture = true;
    }
    out_.override_motors = TakeoverActive();
    out_.force_relax = !out_.override_motors;
    return out_;
  }

 private:
  void Enter(State s)
  {
    state_ = s;
    phase_ = 0;
  }

  AbortReason Check(const Input& in)
  {
    const auto rc = CheckRc(in);
    if (rc != AbortReason::NONE) return rc;
    if (!in.heartbeat_alive) return AbortReason::HEARTBEAT_TIMEOUT;
    if (!in.sensor_ready || in.guard_fault || !std::isfinite(in.euler_pit) ||
        !std::isfinite(in.euler_yaw) || !std::isfinite(in.gyro_y) ||
        !std::isfinite(in.gyro_z) || !std::isfinite(in.dt) || in.dt <= 0 ||
        !std::isfinite(in.last_pit_eff) || !std::isfinite(in.last_yaw_eff))
      return AbortReason::SENSOR_GUARD;
    if (state_ == State::PRECHECK &&
        !trajectory_.Start(cfg_, in.safe_pit_lo, in.safe_pit_hi, in.euler_yaw))
      return AbortReason::INVALID_CONFIG;
    if (!DryRun())
    {
      if (!std::isfinite(in.safe_pit_lo) || !std::isfinite(in.safe_pit_hi) ||
          in.safe_pit_hi <= in.safe_pit_lo || in.euler_pit < in.safe_pit_lo - 0.02f ||
          in.euler_pit > in.safe_pit_hi + 0.02f)
        return AbortReason::SOFT_LIMIT;
      if (std::abs(in.last_pit_eff) >= 2.20f || std::abs(in.last_yaw_eff) >= 2.20f)
      {
        sat_ += in.dt;
        if (sat_ >= 0.3 - 1e-7) return AbortReason::SUSTAINED_SAT;
      }
      else
        sat_ = 0;
    }
    return AbortReason::NONE;
  }

  State state_ = State::DISARMED;
  AbortReason reason_ = AbortReason::NONE;
  RcSwitch armed_sw_l_ = RcSwitch::UNKNOWN, armed_sw_r_ = RcSwitch::UNKNOWN;
  GimbalTrajConfigV1 cfg_{.flags = 0};
  GimbalTrajectory trajectory_{};
  Output out_{};
  float pit0_ = 0, yaw0_ = 0, dp_ = 0, dy_ = 0, move_s_ = 0;
  double total_ = 0, phase_ = 0, sat_ = 0;
};
