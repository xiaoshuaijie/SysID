#include <cassert>
#include <cstdio>

#include "GimbalTuneParam.hpp"

using I = GimbalIdent;
using R = I::AbortReason;
using S = I::State;
using W = I::RcSwitch;
using C = GimbalTrajConfigV1;
using Op = GimbalTuneOpcode;
using Ack = GimbalTuneAck;
using M = GimbalTuneMailboxV1;

static I::Input Ready()
{
  I::Input in{};
  in.rc_online = in.ctrl_op_mode = in.sensor_ready = in.heartbeat_alive = true;
  in.sw_l = in.sw_r = W::TOP;
  in.safe_pit_lo = -0.25f;
  in.safe_pit_hi = 0.25f;
  in.euler_yaw = 3.13f;
  in.dt = 0.001f;
  return in;
}

static C Config(bool dry = false)
{
  return {.kind = uint8_t(GimbalTrajectory::Kind::PITCH_SINE),
          .flags = uint8_t(C::FLAG_CAPTURE_ENABLE | (dry ? C::FLAG_DRY_RUN : 0))};
}

static void Lifecycle(bool dry, W left, W right)
{
  auto in = Ready();
  in.sw_l = left;
  in.sw_r = right;
  in.wheel_z = 0.05f;
  I i;
  auto cfg = Config(dry);
  cfg.kind = uint8_t(GimbalTrajectory::Kind::YAW_SINE);
  assert(i.RequestStart(cfg, left, right));
  int starts = 0, states = 0;
  for (int tick = 0; i.Active(); ++tick)
  {
    assert(tick < 4000);
    states |= 1 << int(i.GetState());
    auto out = i.Step(in);
    assert(out.override_motors == (!dry && i.Active()));
    assert(out.force_relax == !out.override_motors);
    if (out.start_capture)
    {
      assert(i.GetState() == S::RUNNING);
      ++starts;
    }
    if (i.GetState() == S::MOVE_TO_START) assert(std::abs(out.ref.yaw_dot) <= 0.501f);
    if (!dry)
      in.euler_yaw = std::remainder(out.ref.yaw_ref_unwrapped, GimbalTrajectory::TURN);
    else
    {
      in.euler_pit = 1;
      in.last_pit_eff = 2.21f;
    }
  }
  assert(states == 0x7e && starts == 1 && i.GetState() == S::CAPTURE_READY);
  assert(i.GetOutput().force_relax && i.GetOutput().freeze_capture);
  assert(i.ClearFault() && i.GetState() == S::DISARMED);
}

template <class Inject>
static void Fault(R reason, Inject inject, bool rollback = false, bool dry = false)
{
  auto in = Ready();
  I i;
  assert(i.RequestStart(Config(dry), in.sw_l, in.sw_r));
  for (int n = 0; i.GetState() != S::RUNNING; ++n)
  {
    assert(n < 1000);
    i.Step(in);
  }
  inject(i, in);
  auto out = i.Step(in);
  assert(i.GetState() == S::FAULT_LATCHED && i.Reason() == reason);
  assert(out.force_relax && !out.override_motors && out.freeze_capture);
  assert(out.rollback_candidate == rollback);
  assert(!i.RequestStart(Config(), W::TOP, W::TOP));
  assert(i.Step(Ready()).force_relax && i.Reason() == reason);
  assert(i.ClearFault() && i.GetState() == S::DISARMED && i.Reason() == R::NONE);
}

static void Interlocks()
{
  for (auto right : {W::MID, W::BOT, W::UNKNOWN})
  {
    auto in = Ready();
    I i;
    in.sw_r = right;
    assert(i.RequestStart(Config(), in.sw_l, in.sw_r));
    assert(i.Step(in).force_relax && i.Reason() == R::SWITCH_UNSAFE);
  }
  I i;
  auto c = Config();
  c.pit_amp = 0.25f;
  assert(i.RequestStart(c, W::TOP, W::TOP));
  assert(i.Step(Ready()).force_relax && i.Reason() == R::INVALID_CONFIG);
  Fault(R::RC_OFFLINE, [](I&, auto& x) { x.rc_online = false; });
  Fault(R::RC_OFFLINE, [](I&, auto& x) { x.ctrl_op_mode = false; });
  Fault(R::SWITCH_UNSAFE, [](I&, auto& x) { x.sw_l = W::BOT; });
  Fault(R::SWITCH_UNSAFE, [](I&, auto& x) { x.sw_r = W::UNKNOWN; });
  Fault(R::SWITCH_CHANGED, [](I&, auto& x) { x.sw_l = W::MID; });
  Fault(R::SWITCH_CHANGED, [](I&, auto& x) { x.sw_r = W::BOT; }, false, true);
  for (auto field :
       {&I::Input::right_stick_yaw, &I::Input::right_stick_pit, &I::Input::left_stick_x,
        &I::Input::left_stick_y, &I::Input::wheel_z})
    Fault(R::STICK_INTERVENTION, [field](I&, auto& x) { x.*field = -0.051f; });
  Fault(R::HEARTBEAT_TIMEOUT, [](I&, auto& x) { x.heartbeat_alive = false; });
  Fault(R::SENSOR_GUARD, [](I&, auto& x) { x.guard_fault = 2; }, true, true);
  Fault(R::SENSOR_GUARD, [](I&, auto& x) { x.sensor_ready = false; }, true);
  Fault(R::SOFT_LIMIT, [](I&, auto& x) { x.euler_pit = 0.271f; }, true);
  Fault(R::TRACKING_ERROR, [](I&, auto& x) { x.euler_pit = -0.2f; }, true);
  Fault(R::TRACKING_ERROR, [](I&, auto& x) { x.euler_yaw -= 0.41f; }, true);
  Fault(
      R::SUSTAINED_SAT,
      [](I& id, auto& x)
      {
        x.last_pit_eff = -2.20f;
        for (int j = 0; j < 299; ++j) assert(id.Step(x).override_motors);
      },
      true);
  Fault(R::HARD_TIMEOUT, [](I&, auto& x) { x.dt = 30; });
  assert(i.ClearFault());
  c = Config(true);
  c.max_duration_s = 0.01f;
  assert(i.RequestStart(c, W::TOP, W::TOP));
  for (int n = 0; n < 10; ++n) assert(i.Step(Ready()).force_relax);
  assert(i.Reason() == R::HARD_TIMEOUT);
  Fault(R::HOST_ABORT, [](I& id, auto&) { id.RequestHostAbort(); });
}

static void Protocol(R reason)
{
  M m{};
  GimbalSampleV1 samples[1024]{};
  GimbalCaptureRecorder capture(samples, 1024);
  GimbalParamSlots slots;
  GimbalTuneParamV1 factory{};
  factory.pit_ang_out_limit = factory.yaw_ang_out_limit = 5;
  factory.pit_omg_out_limit = factory.yaw_omg_out_limit = 2;
  assert(slots.InitFactory(factory));
  I id;
  GimbalMailboxProcessor proc(&m, slots, capture, id);
  auto in = Ready();
  float applied = 0;
  auto apply = [&](const auto& p) { applied = p.pit_ang_p; };
  uint32_t us = 0, seq = 0, beat = 0;
  bool online = true;
  auto tick = [&]()
  {
    us += 1000;
    if (online) m.host_heartbeat_seq = ++beat;
    proc.Begin(us, id.TakeoverActive(), in, apply);
    const auto out = id.Step(in);
    proc.Finish(us, out.override_motors, 0, in, apply,
                [&](bool)
                {
                  GimbalSampleV1 frame{};
                  frame.seq = us / 1000;
                  frame.pit_ref = out.ref.pit_ref;
                  return frame;
                });
    assert(m.ident_state == uint8_t(id.GetState()) && m.rc_sw_l == 1 && m.rc_sw_r == 1);
    assert(m.safe_pit_lo == -0.25f && (m.ident_flags & 3) == 3);
  };
  auto send = [&](Op op, Ack ack = Ack::OK)
  {
    m.cmd_opcode = uint16_t(op);
    m.cmd_crc32 = GimbalCommandCrc(m);
    m.cmd_seq = ++seq;
    tick();
    assert(m.ack_seq == seq && m.ack_status == uint16_t(ack));
  };
  m.cmd_param = factory;
  m.cmd_param.pit_ang_p = 7;
  send(Op::APPLY_CANDIDATE);
  assert(applied == 7);
  auto cfg = Config(reason == R::HEARTBEAT_TIMEOUT || reason == R::NONE);
  std::memcpy(&m.cmd_param, &cfg, sizeof(cfg));
  send(Op::TRAJ_START);
  assert((m.ident_flags & 12) == (id.DryRun() ? M::DRY_RUN : M::TAKEOVER_ACTIVE));
  for (int j = 0; id.GetState() != S::RUNNING; ++j)
  {
    assert(j < 1000);
    tick();
  }
  send(Op::RESTORE_FACTORY, Ack::ERR_INVALID_STATE);
  assert(m.capture_frames == 2);
  if (reason == R::NONE)
  {
    for (int j = 0; id.GetState() != S::HOLD; ++j)
    {
      assert(j < 1500);
      tick();
    }
    send(Op::RESTORE_FACTORY);
    assert(applied == 0);
    for (int j = 0; j < 350; ++j) tick();
    assert(id.GetState() == S::CAPTURE_READY && m.capture_state == 2);
    send(Op::ROLLBACK_LAST_GOOD);
    return;
  }
  if (reason == R::HOST_ABORT) send(Op::TRAJ_ABORT);
  if (reason == R::TRACKING_ERROR) in.euler_yaw = 0;
  if (reason == R::SUSTAINED_SAT) in.last_yaw_eff = 2.21f;
  if (reason == R::HEARTBEAT_TIMEOUT) online = false;
  const int ticks = reason == R::HEARTBEAT_TIMEOUT ? 200
                    : reason == R::SUSTAINED_SAT   ? 300
                                                   : 1;
  for (int j = 1; j < ticks; ++j)
  {
    tick();
    assert(id.Active());
  }
  tick();
  assert(id.Reason() == reason && m.ident_abort_reason == uint8_t(reason));
  assert(m.capture_state == 2 && m.capture_frames && m.gimbal_mode == 0);
  const bool rollback = reason == R::TRACKING_ERROR || reason == R::SUSTAINED_SAT;
  assert(bool(m.ident_flags & M::AUTO_ROLLED_BACK) == rollback);
  assert(applied == (rollback ? 0 : 7));
  online = true;
  tick();
  assert(m.heartbeat_alive && id.GetState() == S::FAULT_LATCHED);
  send(Op::TRAJ_START, Ack::ERR_INVALID_STATE);
  send(Op::IDENT_CLEAR_FAULT);
  assert(id.GetState() == S::DISARMED && !m.ident_abort_reason);
}

int main()
{
  Lifecycle(false, W::TOP, W::TOP);
  Lifecycle(false, W::MID, W::BOT);
  Lifecycle(true, W::TOP, W::TOP);
  Interlocks();
  for (auto reason : {R::NONE, R::HEARTBEAT_TIMEOUT, R::TRACKING_ERROR, R::SUSTAINED_SAT,
                      R::HOST_ABORT})
    Protocol(reason);
  std::puts("gimbal_ident_test passed");
}
