#include <cassert>
#include <cstdio>

#include "GimbalTuneParam.hpp"

using Param = GimbalTuneParamV1;
using Slot = GimbalParamSlots::Slot;
using Op = GimbalTuneOpcode;
using Ack = GimbalTuneAck;
using Mailbox = GimbalTuneMailboxV1;

static Param Baseline()
{
  Param p{};
  p.pit_ang_p = 8;
  p.pit_ang_out_limit = p.yaw_ang_out_limit = 10;
  p.pit_omg_out_limit = p.yaw_omg_out_limit = 2.223f;
  p.mbc_pit_torque_max = p.mbc_yaw_torque_max = 2.2f;
  p.mbc_fric_eps = 0.15f;
  p.mbc_j_pit = p.mbc_j_yaw0 = 0.01f;
  p.mbc_pit_kd = p.mbc_yaw_kd = 28;
  p.mbc_pit_wmax = p.mbc_yaw_wmax = 6;
  return p;
}

static void CheckValidation()
{
  static_assert(AutoGimbalKinematics::LEGACY_GM6020_TORQUE_LIMIT == 2.223f);
  auto p = Baseline();
  assert(Validate(p));
  for (size_t i = 1; i <= 40; ++i)
  {
    auto words = std::bit_cast<std::array<uint32_t, 41>>(p);
    words[i] = 0x7FC00000U;
    assert(!Validate(std::bit_cast<Param>(words)));
    words[i] = 0xFF800000U;
    assert(!Validate(std::bit_cast<Param>(words)));
  }
  for (auto field :
       {&Param::pit_omg_out_limit, &Param::yaw_omg_out_limit, &Param::mbc_pit_torque_max,
        &Param::mbc_yaw_torque_max, &Param::pit_lc})
  {
    Param bad = p;
    bad.*field = 2.224f;
    assert(!Validate(bad));
  }
  for (auto field :
       {&Param::pit_ang_p, &Param::yaw_omg_p, &Param::pit_omg_i, &Param::yaw_omg_d,
        &Param::pit_omg_i_limit, &Param::yaw_ang_out_limit, &Param::j_pit, &Param::j_yaw,
        &Param::yaw_k})
  {
    Param bad = p;
    bad.*field = -0.01f;
    assert(!Validate(bad));
  }
  p.flags = 7;
  p.mbc_pit_wo = 119.99f;
  assert(Validate(p));
  Param copy = p;
  copy.SetMbc(p.ToMbc());
  assert(!std::memcmp(&copy, &p, sizeof(p)));
  p.mbc_pit_wo = 120;
  assert(!Validate(p));
  p.mbc_pit_wo = 30;
  p.mbc_yaw_wo = 200;
  assert(!Validate(p));
  p.flags = 0;
  p.pit_ang_out_limit = 20.1f;
  assert(!Validate(p));
}

static void CheckSlots()
{
  GimbalParamSlots slots;
  auto p = Baseline();
  p.pit_omg_out_limit = 2.5f;
  p.yaw_omg_out_limit = 2.4f;
  assert(slots.InitFactory(p) && slots.ActiveSlot() == Slot::FACTORY);
  assert(Validate(slots.Active()) && slots.Active().yaw_omg_out_limit == 2.223f);
  assert(!slots.PromoteCandidateToLastGood() && !slots.StageAndActivateCandidate(p));
  p = slots.Active();
  p.pit_ang_p = 9;
  assert(slots.StageAndActivateCandidate(p) && slots.Pending());
  slots.CommitPending([](const Param& v) { assert(v.pit_ang_p == 9); });
  assert(!slots.Pending() && slots.PromoteCandidateToLastGood());
  p.pit_ang_p = 10;
  assert(slots.StageAndActivateCandidate(p));
  p.yaw_k = -1;
  assert(!slots.StageAndActivateCandidate(p) && slots.Active().pit_ang_p == 10);
  slots.RollbackToLastGood();
  assert(slots.Active().pit_ang_p == 9 && slots.ActiveSlot() == Slot::LAST_GOOD);
  slots.RestoreFactory();
  assert(slots.Active().pit_ang_p == 8 && slots.ActiveSlot() == Slot::FACTORY);
}

static void CheckMailbox()
{
  static_assert(offsetof(Mailbox, host_heartbeat_seq) == 20 &&
                offsetof(Mailbox, mcu_tick_count) == 216 &&
                offsetof(Mailbox, heartbeat_alive) == 232 &&
                offsetof(Mailbox, capture_id) == 236);
  static_assert(Mailbox::VERSION == 2 && sizeof(Mailbox) == 440 &&
                offsetof(Mailbox, ident_state) == 256 && offsetof(Mailbox, rc_sw_l) == 258 &&
                offsetof(Mailbox, safe_pit_lo) == 264 && offsetof(Mailbox, status_seq) == 272);
  Mailbox m{};
  m.cmd_opcode = 2;
  m.cmd_flags = 3;
  m.cmd_arg0 = 42;
  m.cmd_arg1 = 99;
  m.cmd_param = {5,  1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13,
                 14, 15, 16, 17, 18, 19, 20, 21, 22, 23, 24, 25, 26, 27,
                 28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39, 40};
  assert(GimbalCommandCrc(m) == 0xE1A9BB1CU);
  GimbalSampleV1 frames[3]{};
  GimbalCaptureRecorder capture(frames, 3);
  GimbalParamSlots slots;
  assert(slots.InitFactory(Baseline()));
  GimbalIdent ident;
  GimbalIdent::Input input{};
  GimbalMailboxProcessor processor(&m, slots, capture, ident);
  unsigned commits = 0;
  auto tick = [&](uint32_t now, uint8_t mode = 0)
  {
    auto apply = [&](const Param&) { ++commits; };
    processor.Begin(now, mode, input, apply);
    ident.Step(input);
    processor.Finish(
        now, mode, 0, input, apply,
        [&](bool live)
        {
          GimbalSampleV1 f{};
          f.seq = m.mcu_tick_count;
          f.flags = live ? GimbalSampleV1::HEARTBEAT_OK : 0;
          return f;
        });
  };
  uint32_t seq = 0;
  auto send = [&](Op op, Ack expected, uint8_t mode = 0, bool corrupt = false)
  {
    m.cmd_opcode = uint16_t(op);
    m.cmd_crc32 = GimbalCommandCrc(m) ^ uint32_t(corrupt);
    m.cmd_seq = ++seq;
    tick(seq * 1000, mode);
    assert(m.ack_seq == seq && m.ack_status == uint16_t(expected));
    assert(m.status_seq == m.mcu_tick_count * 2);
  };
  m.cmd_param = Baseline();
  send(Op::PING, Ack::ERR_BAD_CRC, 0, true);
  send(Op(19), Ack::ERR_UNKNOWN_OPCODE);
  for (Op op : {Op::APPLY_CANDIDATE, Op::ROLLBACK_LAST_GOOD, Op::RESTORE_FACTORY,
                Op::PROMOTE_LAST_GOOD})
    send(op, Ack::ERR_INVALID_STATE, 1);
  m.cmd_param.pit_omg_out_limit = 5;
  send(Op::APPLY_CANDIDATE, Ack::ERR_INVALID_PARAM);
  assert(commits == 0 && slots.ActiveSlot() == Slot::FACTORY);
  m.cmd_param = Baseline();
  m.cmd_param.pit_ang_p = 11;
  send(Op::APPLY_CANDIDATE, Ack::OK);
  tick(seq * 1000);
  assert(commits == 1 && m.active_slot == uint16_t(Slot::CANDIDATE));
  send(Op::PROMOTE_LAST_GOOD, Ack::OK);
  send(Op::RESTORE_FACTORY, Ack::OK);
  send(Op::ROLLBACK_LAST_GOOD, Ack::OK);
  m.cmd_param = {};
  send(Op::READ_ACTIVE_PARAM, Ack::OK);
  assert(commits == 3 && m.active_param.pit_ang_p == 11 && m.cmd_param.pit_ang_p == 0);
  m.cmd_arg0 = 3;
  m.cmd_arg1 = 1;
  send(Op::CAPTURE_START, Ack::OK, 1);
  send(Op::CAPTURE_START, Ack::ERR_BUSY);
  send(Op::CAPTURE_STOP, Ack::OK);
  assert(m.capture_frames == 2 && m.capture_crc32 == GimbalCrc32(frames, 128));
  send(Op::CAPTURE_CLEAR, Ack::OK);
  assert(!m.capture_frames && !m.heartbeat_alive && !m.heartbeat_timeout_count);
  m.host_heartbeat_seq = 1;
  constexpr uint32_t start = UINT32_MAX - 100000U;
  tick(start);
  tick(start + 199999U);
  assert(m.heartbeat_alive && m.heartbeat_age_ms == 199);
  tick(start + 200000U);
  tick(start + 350000U);
  assert(!m.heartbeat_alive && m.heartbeat_timeout_count == 1);
  m.host_heartbeat_seq = 2;
  tick(start + 351000U);
  assert(m.heartbeat_alive && !m.heartbeat_age_ms && m.heartbeat_timeout_count == 1);
}

int main()
{
  CheckValidation();
  CheckSlots();
  CheckMailbox();
  std::puts("gimbal_tune_param_test passed");
}
