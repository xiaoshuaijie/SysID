#pragma once

#include <array>
#include <atomic>
#include <bit>
#include <cstring>

#include "GimbalIdent.hpp"
#include "Modules/xiaoshuaijie/AutoGimbal/AutoGimbalKinematics.hpp"
#include "Modules/xiaoshuaijie/AutoGimbal/AutoGimbalMbc.hpp"
#include "GimbalTelemetry.hpp"

/// @brief 仅包含定宽字段，禁止序列化本机 bool。 / Fixed-width wire parameters.
struct GimbalTuneParamV1
{
  static constexpr uint32_t ENABLE_MBC_PIT = 1U;
  static constexpr uint32_t ENABLE_MBC_YAW = 2U;
  static constexpr uint32_t MBC_COUPLING = 4U;

  uint32_t flags;
  float pit_ang_p;
  float pit_ang_out_limit;
  float pit_omg_p;
  float pit_omg_i;
  float pit_omg_d;
  float pit_omg_i_limit;
  float pit_omg_out_limit;
  float yaw_ang_p;
  float yaw_ang_out_limit;
  float yaw_omg_p;
  float yaw_omg_i;
  float yaw_omg_d;
  float yaw_omg_i_limit;
  float yaw_omg_out_limit;
  float pit_lc;
  float pit_theta;
  float yaw_k;
  float j_pit;
  float j_yaw;
  float mbc_j_pit;
  float mbc_j_yaw0;
  float mbc_j_yaw_c2;
  float mbc_j_yaw_s2;
  float mbc_pit_kp;
  float mbc_pit_kd;
  float mbc_pit_wo;
  float mbc_pit_wmax;
  float mbc_yaw_kp;
  float mbc_yaw_kd;
  float mbc_yaw_wo;
  float mbc_yaw_wmax;
  float mbc_pit_b;
  float mbc_pit_tc;
  float mbc_yaw_b;
  float mbc_yaw_tc;
  float mbc_fric_eps;
  float mbc_pit_torque_max;
  float mbc_yaw_torque_max;
  float mbc_pit_yaw_acc;
  float mbc_base_tau;

  AutoGimbalMbc::Param ToMbc() const
  {
    return {.enable_pit = bool(flags & ENABLE_MBC_PIT),
            .enable_yaw = bool(flags & ENABLE_MBC_YAW),
            .j_pit = mbc_j_pit,
            .j_yaw0 = mbc_j_yaw0,
            .j_yaw_c2 = mbc_j_yaw_c2,
            .j_yaw_s2 = mbc_j_yaw_s2,
            .pit_kp = mbc_pit_kp,
            .pit_kd = mbc_pit_kd,
            .pit_wo = mbc_pit_wo,
            .pit_wmax = mbc_pit_wmax,
            .yaw_kp = mbc_yaw_kp,
            .yaw_kd = mbc_yaw_kd,
            .yaw_wo = mbc_yaw_wo,
            .yaw_wmax = mbc_yaw_wmax,
            .pit_b = mbc_pit_b,
            .pit_tc = mbc_pit_tc,
            .yaw_b = mbc_yaw_b,
            .yaw_tc = mbc_yaw_tc,
            .fric_eps = mbc_fric_eps,
            .pit_torque_max = mbc_pit_torque_max,
            .yaw_torque_max = mbc_yaw_torque_max,
            .pit_yaw_acc = mbc_pit_yaw_acc,
            .base_tau = mbc_base_tau,
            .coupling = bool(flags & MBC_COUPLING)};
  }

  void SetMbc(const AutoGimbalMbc::Param& m)
  {
    flags = (m.enable_pit ? ENABLE_MBC_PIT : 0U) | (m.enable_yaw ? ENABLE_MBC_YAW : 0U) |
            (m.coupling ? MBC_COUPLING : 0U);
    mbc_j_pit = m.j_pit;
    mbc_j_yaw0 = m.j_yaw0;
    mbc_j_yaw_c2 = m.j_yaw_c2;
    mbc_j_yaw_s2 = m.j_yaw_s2;
    mbc_pit_kp = m.pit_kp;
    mbc_pit_kd = m.pit_kd;
    mbc_pit_wo = m.pit_wo;
    mbc_pit_wmax = m.pit_wmax;
    mbc_yaw_kp = m.yaw_kp;
    mbc_yaw_kd = m.yaw_kd;
    mbc_yaw_wo = m.yaw_wo;
    mbc_yaw_wmax = m.yaw_wmax;
    mbc_pit_b = m.pit_b;
    mbc_pit_tc = m.pit_tc;
    mbc_yaw_b = m.yaw_b;
    mbc_yaw_tc = m.yaw_tc;
    mbc_fric_eps = m.fric_eps;
    mbc_pit_torque_max = m.pit_torque_max;
    mbc_yaw_torque_max = m.yaw_torque_max;
    mbc_pit_yaw_acc = m.pit_yaw_acc;
    mbc_base_tau = m.base_tau;
  }
};

static_assert(sizeof(GimbalTuneParamV1) == 164 &&
              std::is_trivially_copyable_v<GimbalTuneParamV1>);
static_assert(offsetof(GimbalTuneParamV1, mbc_j_pit) == 80);

/// @brief 校验闲置轴的浮点数及驱动上限。 / Check finite values and both driver limits.
inline bool Validate(const GimbalTuneParamV1& p)
{
  constexpr float limit = AutoGimbalKinematics::LEGACY_GM6020_TORQUE_LIMIT;
  if (p.flags & ~7U) return false;
  const auto words = std::bit_cast<std::array<uint32_t, 41>>(p);
  for (size_t i = 1; i < words.size(); ++i)
  {
    if ((words[i] & 0x7F800000U) == 0x7F800000U) return false;
  }
  const auto axis = [](float angle_p, float angle_limit, float kp, float ki, float kd,
                       float i_limit, float out_limit)
  {
    return angle_p >= 0 && angle_limit > 0 && angle_limit <= 20.0f && kp >= 0 &&
           ki >= 0 && kd >= 0 && i_limit >= 0 && out_limit > 0 && out_limit <= limit;
  };
  return axis(p.pit_ang_p, p.pit_ang_out_limit, p.pit_omg_p, p.pit_omg_i, p.pit_omg_d,
              p.pit_omg_i_limit, p.pit_omg_out_limit) &&
         axis(p.yaw_ang_p, p.yaw_ang_out_limit, p.yaw_omg_p, p.yaw_omg_i, p.yaw_omg_d,
              p.yaw_omg_i_limit, p.yaw_omg_out_limit) &&
         p.j_pit >= 0 && p.j_yaw >= 0 && p.yaw_k >= 0 && std::abs(p.pit_lc) <= limit &&
         p.mbc_pit_torque_max <= limit && p.mbc_yaw_torque_max <= limit &&
         (!(p.flags & 3U) || AutoGimbalMbc::Valid(p.ToMbc()));
}

/// @brief 控制线程持有三个易失参数槽。 / Three RAM slots owned by the control thread.
class GimbalParamSlots
{
 public:
  enum class Slot : uint16_t
  {
    FACTORY,
    LAST_GOOD,
    CANDIDATE
  };

  bool InitFactory(const GimbalTuneParamV1& factory)
  {
    auto baseline = factory;
    constexpr float limit = AutoGimbalKinematics::LEGACY_GM6020_TORQUE_LIMIT;
    baseline.pit_omg_out_limit = std::min(baseline.pit_omg_out_limit, limit);
    baseline.yaw_omg_out_limit = std::min(baseline.yaw_omg_out_limit, limit);
    if (!Validate(baseline)) return false;
    factory_ = last_good_ = baseline;
    active_ = Slot::FACTORY;
    pending_ = false;
    return true;
  }

  bool StageAndActivateCandidate(const GimbalTuneParamV1& p)
  {
    if (!Validate(p)) return false;
    candidate_ = p;
    active_ = Slot::CANDIDATE;
    pending_ = true;
    return true;
  }

  bool PromoteCandidateToLastGood()
  {
    if (active_ != Slot::CANDIDATE) return false;
    last_good_ = candidate_;
    active_ = Slot::LAST_GOOD;
    return true;
  }

  void RollbackToLastGood()
  {
    active_ = Slot::LAST_GOOD;
    pending_ = true;
  }

  void RestoreFactory()
  {
    active_ = Slot::FACTORY;
    pending_ = true;
  }

  Slot ActiveSlot() const { return active_; }
  const GimbalTuneParamV1& Active() const
  {
    if (active_ == Slot::FACTORY) return factory_;
    return active_ == Slot::LAST_GOOD ? last_good_ : candidate_;
  }

  bool Pending() const { return pending_; }
  template <class Apply>
  void CommitPending(Apply apply)
  {
    if (pending_) apply(Active());
    pending_ = false;
  }

 private:
  GimbalTuneParamV1 factory_{}, last_good_{}, candidate_{};
  Slot active_ = Slot::FACTORY;
  bool pending_ = false;
};

enum class GimbalTuneOpcode : uint16_t
{
  NOP = 0,
  PING = 1,
  APPLY_CANDIDATE = 2,
  PROMOTE_LAST_GOOD = 3,
  ROLLBACK_LAST_GOOD = 4,
  RESTORE_FACTORY = 5,
  CAPTURE_START = 6,
  CAPTURE_STOP = 7,
  CAPTURE_CLEAR = 8,
  READ_ACTIVE_PARAM = 9,
  TRAJ_START = 16,
  TRAJ_ABORT = 17,
  IDENT_CLEAR_FAULT = 18
};

enum class GimbalTuneAck : uint16_t
{
  OK = 0,
  ERR_BAD_CRC = 1,
  ERR_INVALID_PARAM = 2,
  ERR_INVALID_STATE = 3,
  ERR_UNKNOWN_OPCODE = 4,
  ERR_BUSY = 5
};

/// @brief 主机最后写 cmd_seq，固件最后写 ack_seq。 / Publish sequence words last.
struct GimbalTuneMailboxV1
{
  static constexpr uint32_t MAGIC = 0x544D4947U;
  static constexpr uint16_t VERSION = 2;
  enum IdentFlag : uint8_t
  {
    RC_ONLINE = 1,
    STICKS_CENTERED = 2,
    DRY_RUN = 4,
    TAKEOVER_ACTIVE = 8,
    AUTO_ROLLED_BACK = 16
  };

  uint32_t magic;
  uint16_t version, struct_size;
  uint32_t capture_buf_addr, capture_capacity_frames, sample_size;

  volatile uint32_t host_heartbeat_seq;
  volatile uint32_t cmd_seq;
  uint16_t cmd_opcode, cmd_flags;
  uint32_t cmd_arg0, cmd_arg1, cmd_crc32;
  GimbalTuneParamV1 cmd_param;

  uint32_t ack_seq;
  uint16_t ack_status, active_slot;
  uint32_t mcu_tick_count, mcu_time_us, heartbeat_age_ms, heartbeat_timeout_count;
  uint8_t heartbeat_alive, gimbal_mode, guard_fault, capture_state;
  uint32_t capture_id, capture_frames, capture_decim, capture_dropped, capture_crc32;
  uint8_t ident_state, ident_abort_reason, rc_sw_l, rc_sw_r;
  uint8_t ident_flags, reserved_u8[3];
  float safe_pit_lo, safe_pit_hi;
  uint32_t status_seq;
  // 单独的回读区，永不覆盖主机命令。 / READ_ACTIVE_PARAM response, MCU-owned.
  GimbalTuneParamV1 active_param;

  GimbalTrajConfigV1 Trajectory() const
  {
    GimbalTrajConfigV1 cfg;
    static_assert(sizeof(cfg) <= sizeof(cmd_param));
    std::memcpy(static_cast<void*>(&cfg), &cmd_param, sizeof(cfg));
    return cfg;
  }
};

static_assert(sizeof(GimbalTuneMailboxV1) == 440 && sizeof(GimbalTuneMailboxV1) <= 512);
static_assert(std::is_trivially_copyable_v<GimbalTuneMailboxV1>);
static_assert(offsetof(GimbalTuneMailboxV1, cmd_seq) == 24);
static_assert(offsetof(GimbalTuneMailboxV1, cmd_opcode) == 28);
static_assert(offsetof(GimbalTuneMailboxV1, cmd_crc32) == 40);
static_assert(offsetof(GimbalTuneMailboxV1, cmd_param) == 44);
static_assert(offsetof(GimbalTuneMailboxV1, ack_seq) == 208);
static_assert(offsetof(GimbalTuneMailboxV1, ident_state) == 256);
static_assert(offsetof(GimbalTuneMailboxV1, status_seq) == 272);
static_assert(offsetof(GimbalTuneMailboxV1, active_param) == 276);

inline uint32_t GimbalCommandCrc(const GimbalTuneMailboxV1& m)
{
  const auto* bytes = reinterpret_cast<const uint8_t*>(&m);
  const auto crc = GimbalCrc32Update(
      UINT32_MAX, bytes + offsetof(GimbalTuneMailboxV1, cmd_opcode), 12);
  return ~GimbalCrc32Update(crc, &m.cmd_param, sizeof(m.cmd_param));
}

/// @brief 单主机，单条在途事务。 / One host, one outstanding transaction.
class GimbalMailboxProcessor
{
 public:
  using Op = GimbalTuneOpcode;
  using Ack = GimbalTuneAck;
  static constexpr uint32_t HEARTBEAT_TIMEOUT_US = 200000;

  GimbalMailboxProcessor(GimbalTuneMailboxV1* mailbox, GimbalParamSlots& slots,
                         GimbalCaptureRecorder& capture, GimbalIdent& ident)
      : mailbox_(mailbox), slots_(slots), capture_(capture), ident_(ident)
  {
  }

  // Read commands before the guard and motor dispatch. Publish only after dispatch.
  template <class Apply>
  void Begin(uint32_t now_us, uint8_t mode, GimbalIdent::Input& in, Apply apply)
  {
    if (!mailbox_) return;
    auto& m = *mailbox_;
    UpdateHeartbeat(m.host_heartbeat_seq, now_us);
    in.heartbeat_alive = alive_;
    starting_ = false;
    const uint32_t seq = m.cmd_seq;
    if (seq != last_cmd_)
    {
      std::atomic_thread_fence(std::memory_order_acquire);
      // 只使用通过校验的快照。 / Execute only the verified payload snapshot.
      GimbalTuneMailboxV1 snapshot;
      constexpr auto start = offsetof(GimbalTuneMailboxV1, cmd_opcode);
      std::memcpy(reinterpret_cast<uint8_t*>(&snapshot) + start,
                  reinterpret_cast<const uint8_t*>(&m) + start,
                  offsetof(GimbalTuneMailboxV1, ack_seq) - start);
      std::atomic_thread_fence(std::memory_order_acquire);
      if (seq == m.cmd_seq)
      {
        ack_ = Execute(snapshot, mode == 0, in);
        if (ack_ == Ack::OK && mode == 0) slots_.CommitPending(apply);
        if (ack_ == Ack::OK && snapshot.cmd_opcode == uint16_t(Op::READ_ACTIVE_PARAM))
        {
          m.active_param = slots_.Active();
        }
        last_cmd_ = seq;
      }
    }
  }

  template <class Apply, class Sample>
  void Finish(uint32_t now_us, uint8_t mode, uint8_t fault, const GimbalIdent::Input& in,
              Apply apply, Sample sample, bool stop_requested = false)
  {
    if (!mailbox_) return;
    const auto& out = ident_.GetOutput();
    if (starting_ && ident_.GetState() == GimbalIdent::State::FAULT_LATCHED)
      ack_ = ident_.Reason() == GimbalIdent::AbortReason::INVALID_CONFIG
                 ? Ack::ERR_INVALID_PARAM
                 : Ack::ERR_INVALID_STATE;
    if (mode == 0 && out.rollback_candidate && !rolled_back_ &&
        slots_.ActiveSlot() == GimbalParamSlots::Slot::CANDIDATE)
    {
      slots_.RollbackToLastGood();
      slots_.CommitPending(apply);
      rolled_back_ = true;
    }
    if (out.start_capture) capture_.Start(UINT32_MAX, ident_.Config().capture_decim);
    if (stop_requested || (out.freeze_capture && !frozen_)) capture_.StopAndFreeze();
    frozen_ = out.freeze_capture;
    if (capture_.GetInfo().state == GimbalCaptureRecorder::State::RECORDING)
    {
      capture_.RecordTick(sample(alive_));
    }
    Publish(now_us, mode, fault, in);
  }

 private:
  void UpdateHeartbeat(uint32_t seq, uint32_t now_us)
  {
    if (seq != last_heartbeat_)
    {
      last_heartbeat_ = seq;
      last_seen_us_ = now_us;
      alive_ = true;
    }
    const uint32_t age = now_us - last_seen_us_;
    if (alive_ && age >= HEARTBEAT_TIMEOUT_US)
    {
      alive_ = false;
      ++timeouts_;
    }
    age_ms_ = age / 1000U;
  }

  Ack Execute(const GimbalTuneMailboxV1& cmd, bool relaxed, const GimbalIdent::Input& in)
  {
    if (GimbalCommandCrc(cmd) != cmd.cmd_crc32) return Ack::ERR_BAD_CRC;
    const auto op = static_cast<Op>(cmd.cmd_opcode);
    using State = GimbalIdent::State;
    const auto state = ident_.GetState();
    const bool can_commit =
        relaxed && (state == State::DISARMED || state == State::HOLD ||
                    state == State::CAPTURE_READY);
    if (!can_commit && op >= Op::APPLY_CANDIDATE && op <= Op::RESTORE_FACTORY)
    {
      return Ack::ERR_INVALID_STATE;
    }
    if (ident_.Active() && op >= Op::CAPTURE_START && op <= Op::CAPTURE_CLEAR)
      return Ack::ERR_BUSY;
    switch (op)
    {
      case Op::TRAJ_START:
        if (capture_.GetInfo().state == GimbalCaptureRecorder::State::RECORDING)
          return Ack::ERR_BUSY;
        if (!ident_.RequestStart(cmd.Trajectory(), in.sw_l, in.sw_r))
          return Ack::ERR_INVALID_STATE;
        rolled_back_ = frozen_ = false;
        starting_ = true;
        return Ack::OK;
      case Op::TRAJ_ABORT:
        if (!ident_.Active()) return Ack::ERR_INVALID_STATE;
        ident_.RequestHostAbort();
        return Ack::OK;
      case Op::IDENT_CLEAR_FAULT:
        if (!ident_.ClearFault()) return Ack::ERR_INVALID_STATE;
        rolled_back_ = false;
        return Ack::OK;
      case Op::NOP:
      case Op::PING:
      case Op::READ_ACTIVE_PARAM:
        return Ack::OK;
      case Op::APPLY_CANDIDATE:
        return slots_.StageAndActivateCandidate(cmd.cmd_param) ? Ack::OK
                                                               : Ack::ERR_INVALID_PARAM;
      case Op::PROMOTE_LAST_GOOD:
        return slots_.PromoteCandidateToLastGood() ? Ack::OK : Ack::ERR_INVALID_STATE;
      case Op::ROLLBACK_LAST_GOOD:
        slots_.RollbackToLastGood();
        return Ack::OK;
      case Op::RESTORE_FACTORY:
        slots_.RestoreFactory();
        return Ack::OK;
      case Op::CAPTURE_START:
        return capture_.Start(cmd.cmd_arg0, cmd.cmd_arg1) ? Ack::OK : Ack::ERR_BUSY;
      case Op::CAPTURE_STOP:
        return capture_.StopAndFreeze() ? Ack::OK : Ack::ERR_INVALID_STATE;
      case Op::CAPTURE_CLEAR:
        if (capture_.GetInfo().state == GimbalCaptureRecorder::State::RECORDING)
          return Ack::ERR_BUSY;
        capture_.Clear();
        return Ack::OK;
      default:
        return Ack::ERR_UNKNOWN_OPCODE;
    }
  }

  void Publish(uint32_t now_us, uint8_t mode, uint8_t fault, const GimbalIdent::Input& in)
  {
    volatile auto& m = *mailbox_;
    const auto& c = capture_.GetInfo();
    m.status_seq = status_seq_ + 1U;
    std::atomic_thread_fence(std::memory_order_release);
    m.ack_status = uint16_t(ack_);
    m.active_slot = uint16_t(slots_.ActiveSlot());
    m.mcu_tick_count = ++ticks_;
    m.mcu_time_us = now_us;
    m.heartbeat_age_ms = age_ms_;
    m.heartbeat_timeout_count = timeouts_;
    m.heartbeat_alive = alive_;
    m.gimbal_mode = mode;
    m.guard_fault = fault;
    m.capture_state = uint8_t(c.state);
    m.capture_id = c.capture_id;
    m.capture_frames = c.frame_count;
    m.capture_decim = c.decim;
    m.capture_dropped = c.dropped_count;
    m.capture_crc32 = c.crc32;
    using M = GimbalTuneMailboxV1;
    m.ident_state = uint8_t(ident_.GetState());
    m.ident_abort_reason = uint8_t(ident_.Reason());
    m.rc_sw_l = uint8_t(in.sw_l);
    m.rc_sw_r = uint8_t(in.sw_r);
    m.ident_flags = (in.rc_online ? M::RC_ONLINE : 0) |
                    (GimbalIdent::SticksCentered(in) ? M::STICKS_CENTERED : 0) |
                    (ident_.DryRun() ? M::DRY_RUN : 0) |
                    (ident_.TakeoverActive() ? M::TAKEOVER_ACTIVE : 0) |
                    (rolled_back_ ? M::AUTO_ROLLED_BACK : 0);
    m.safe_pit_lo = in.safe_pit_lo;
    m.safe_pit_hi = in.safe_pit_hi;
    status_seq_ += 2U;
    std::atomic_thread_fence(std::memory_order_release);
    m.status_seq = status_seq_;
    std::atomic_thread_fence(std::memory_order_release);
    m.ack_seq = last_cmd_;
  }

  GimbalTuneMailboxV1* mailbox_;
  GimbalParamSlots& slots_;
  GimbalCaptureRecorder& capture_;
  GimbalIdent& ident_;
  bool starting_ = false, rolled_back_ = false, frozen_ = false;
  uint32_t last_cmd_ = 0, last_heartbeat_ = 0, last_seen_us_ = 0;
  uint32_t age_ms_ = 0, timeouts_ = 0, ticks_ = 0, status_seq_ = 0;
  bool alive_ = false;
  Ack ack_ = Ack::OK;
};
