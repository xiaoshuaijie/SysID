#pragma once
#include "ExperimentGuard.hpp"

namespace SysId {
// M1 only. The IO contract exposes Read and Zero, never Enable, ClearError,
// SetPosition or arbitrary torque. The host serializes individual callbacks.
template<class Port, class IO> class GimbalSession {
 public:
  GimbalSession(Mailbox& box, Frame* data, CaptureManager::Clean clean, IO& io)
      : box_(box), io_(io), capture_(data, clean) {
    s.boot = box.id.boot;
    Publish(box_, s);
  }

  Status s{};
  Port port{};
  AxisGuard axis[2]{};
  Projection projection{};

  void RemoteFrame(Remote rc) {
    if (remote_.seq && (int32_t(rc.seq - remote_.seq) <= 0 || rc.us < remote_.us)) return;
    if (Live() || s.phase == Stopping) {
      if (!Fresh(rc.us,remote_.us,100000)) Abort(RemoteLost);
      else if (!rc.Centered()) Abort(Intervention);
      else if (s.phase == WaitConfirm) {
        if (rc.left == 3 && remote_.left == 1 && rc.seq != prepared_seq_ &&
            rc.us > prepared_at_ && rc.us-prepared_at_ <= 5000000) {
          ticket_ = {s.boot, s.session, 0, ++s.serial};
          if (!port.Request(ticket_)) Abort(Conflict);
          else Change(Acquiring, rc.us);
        } else if (rc.left != 1) Abort(Intervention);
      } else if (s.phase == Stopping) {
        if (rc.left != 1) Abort(Intervention);
      } else if (s.phase == WaitManualStop && rc.left == 1) {
        Change(Stopping, rc.us);
      } else if (rc.left != 3) Abort(Intervention);
    }
    remote_ = rc;
  }

  void Imu(Pose p) {
    imu_ok_ = projection.Update(p);
    if (!imu_ok_ && Live()) Abort(Feedback);
  }

  // AutoGimbal calls this every 1 ms, SysID every 2 ms. Ownership transitions
  // are consumed by AutoGimbal only, after its last access or before its first.
  void Tick(bool sys) {
    auto now = io_.Now();
    const auto last = tick_[sys];
    tick_[sys] = now;
    if (last) {
      const auto dt = uint32_t(now-last);
      auto& peak = sys ? s.sys_period : s.auto_period;
      auto& missed = sys ? s.sys_missed : s.auto_missed;
      peak = std::max(peak,dt);
      const unsigned period = sys ? 2000 : 1000;
      if (dt >= 2*period) missed += dt/period-1;
      if (Live() && dt > 20000) Abort(Period);
    }
    Watch(now);
    if (sys) Handle(now);
    if (!sys && s.phase == Returning && !port.Take(ticket_)) Abort(Conflict);
    for (unsigned i = 0; i < 2; ++i) {
      if (port.SysOwns(i) != sys) continue;
      if (s.phase == Stopping || s.phase == FaultLatched) {
        Stop(i);
        continue;
      }
      if (s.phase == Closed || (sys && s.phase == Returning)) continue;
      if (sys) ++s.sys_pit;
      else if (i) ++s.auto_yaw;
      else ++s.auto_pit;
      auto m = io_.Read(i);
      now = io_.Now();
      valid_[i] = axis[i].Update(m,now) && io_.InRange(i,axis[i].continuous);
      if (!Live()) continue;
      if (!valid_[i]) Abort(Feedback);
      if (!sys && i == 0 && s.phase == Returning && Live()) {
        axis[0].target = axis[0].continuous;
        std::memcpy(&s.returned_pitch_bits,&axis[0].target,4);
      }
      Watch(now);
      if (Live() && s.phase != WaitConfirm) {
        if (!Zero(i,false)) Abort(TxFailed);
      }
    }
    now = io_.Now();
    Watch(now);
    if (s.phase == Acquiring && !sys) {
      if (port.Grant(ticket_, Ready(now))) {
        ++s.grants;
        Change(HoldReady,now);
      } else Abort(Feedback);
    } else if (s.phase == Running && sys) {
      if (!capture_.Append(Sample(now))) Abort(Overflow);
      else if (capture_.count == capture_.planned) {
        capture_.Freeze();
        if (s.segment == 3) {
          if (port.Return(ticket_)) Change(Returning,now);
          else Abort(Conflict);
        } else Change(HoldRead,now);
      }
    } else if (s.phase == Returning && !sys) {
      if (!port.Confirm(ticket_)) Abort(Conflict);
      else { ++s.returns; Change(WaitManualStop,now); }
    }
    if (s.stopped == 3) {
      port.Stopped();
      if (s.phase == Stopping) Change(Closed,now);
    }
    Sync(now);
  }

 private:
  bool Live() const { return s.phase >= WaitConfirm && s.phase <= WaitManualStop; }
  void Change(Phase phase, uint64_t now) { s.phase = phase; entered_ = now; }
  void Abort(Fault reason) {
    if (s.fault || (s.phase != Stopping && !Live())) return;
    s.fault = reason;
    port.Revoke();
    if (capture_.state == CaptureManager::Recording) capture_.Freeze(true);
    s.phase = FaultLatched;
  }
  bool Ready(uint64_t now) const {
    return imu_ok_ && Fresh(now,projection.p.gyro_us,20000) &&
           Fresh(now,projection.p.euler_us) && valid_[0] && valid_[1] &&
           Fresh(now,axis[0].fb.us) && Fresh(now,axis[1].fb.us);
  }
  void Watch(uint64_t now) {
    if (!Live() && s.phase != Stopping) return;
    if (box_.stop == s.session) Abort(Cancelled);
    if (!Fresh(now,remote_.us,100000)) Abort(RemoteLost);
    if (!Ready(now)) Abort(Feedback);
    // Include the final gap, even if no later heartbeat ever arrives.
    s.max_heartbeat = std::max(s.max_heartbeat,uint32_t(now-last_beat_));
    if (now-last_beat_ > 200000) Abort(Heartbeat);
    const auto beat = box_.beat;
    if (box_.heartbeat_session == s.session && beat && int32_t(beat-beat_) > 0) {
      last_beat_ = now;
      beat_ = beat;
    }
    const uint64_t limit = s.phase == WaitConfirm ? 5000000 :
        (s.phase == Acquiring || s.phase == Returning ? 50000 : 15000000);
    if (now-entered_ > limit || now-prepared_at_ > 90000000) Abort(Timeout);
    for (int i=0; i<2 && Live(); ++i) {
      auto f = axis[i].Check(now, i ? projection.yaw_rate : projection.pit_rate);
      if (f != Ok) Abort(f);
    }
  }
  bool Zero(unsigned i, bool stop) {
    int32_t code = 0;
    const bool ok = io_.Zero(i,stop,code);
    axis[i].code = code;
    if (code) ++s.nonzero;
    return ok && !code;
  }
  void Stop(unsigned i) {
    if (s.stopped & (1u<<i)) return;
    if (Zero(i,true)) s.stopped |= 1u<<i;
    else Abort(TxFailed);
  }
  void Handle(uint64_t now) {
    Command c{};
    if (!ReadCommand(box_,c)) return;
    // During staging the previous commit word still names the old payload.
    if (c.crc != c.Check()) return;
    if (c.seq == previous_.seq) {
      s.result = std::memcmp(&c,&previous_,sizeof c) ? Changed : previous_result_;
      return;
    }
    if (c.seq != previous_.seq+1 || c.boot != s.boot || !s.boot) return;
    previous_ = c;
    s.ack_session = c.session; s.ack_op = c.op; s.ack_segment = c.segment;
    s.ack_attempt = c.attempt; s.ack_number = c.number; s.ack_crc = c.crc;
    previous_result_ = Execute(c,now);
    s.result = previous_result_;
    if (s.result == Accepted) ++s.accepted;
    s.ack = c.seq;
  }
  Reply Execute(const Command& c,uint64_t now) {
    if (c.version != Version || c.length != sizeof(c) || c.axis || !c.session)
      return BadPacket;
    if (c.op == Prepare) {
      if (s.phase != Idle || c.session <= s.session || c.segment || c.attempt ||
          c.number || c.frames || box_.heartbeat_session != c.session || !box_.beat ||
          box_.stop == c.session || !Ready(now) || !Fresh(now,remote_.us,100000) ||
          remote_.left != 1 || !remote_.Centered()) return Denied;
      s.session = c.session;
      for (auto& a : axis) a.target = a.continuous;
      prepared_seq_ = remote_.seq;
      prepared_at_ = last_beat_ = now;
      beat_ = box_.beat;
      Change(WaitConfirm,now);
      return Accepted;
    }
    if (c.session != s.session || s.phase == Idle) return Stale;
    const bool stopped = (s.phase == Closed || s.phase == FaultLatched) &&
                         s.stopped == 3 && !port.SysOwns(0) && !port.SysOwns(1);
    if (c.op == ClearSession) {
      // Acknowledge a terminal session only. No driver call, implicit discard,
      // new lease or authorization. Keep the session high-water mark per boot.
      if (!stopped || c.segment || c.attempt || c.number || c.frames || s.nonzero ||
          capture_.state != CaptureManager::Free || !Fresh(now,remote_.us,100000) ||
          remote_.left != 1 || !remote_.Centered() || !port.ResetStopped()) return Denied;
      s.stopped = s.fault = s.segment = s.attempt = s.retries = s.released = 0;
      s.grants = s.returns = s.sys_pit = s.auto_pit = s.auto_yaw = 0;
      s.returned_pitch_bits = s.max_heartbeat = 0;
      capture_.ResetFree();
      axis[0] = axis[1] = {};
      projection = {};
      valid_[0] = valid_[1] = imu_ok_ = false;
      Change(Idle,now);
      return Accepted;
    }
    if (c.op == Release) {
      if ((!stopped && s.phase != HoldRead && s.phase != WaitManualStop &&
           s.phase != Stopping) || c.frames ||
          !capture_.Release({s.boot,c.session,c.segment,c.attempt,c.number}))
        return Denied;
      s.released = c.number;
      return Accepted;
    }
    if (s.phase == FaultLatched) return Stale;
    const bool retry = c.op == Retry && io_.AllowRetry() && s.segment == 2 &&
                       c.segment == 2 && c.attempt == 2 && !s.retries;
    const bool next = c.op == Start && c.segment == s.segment+1 &&
                      c.segment <= 3 && c.attempt == 1;
    if ((!next && !retry) || (s.phase != HoldRead && s.phase != HoldReady) ||
        !Ready(now) || c.number || !capture_.Begin({s.boot,s.session,c.segment,
            c.attempt,s.number+1},c.frames)) return Denied;
    s.segment = c.segment;
    s.attempt = c.attempt;
    if (retry) ++s.retries;
    Change(Running,now);
    return Accepted;
  }
  Frame Sample(uint64_t now) const {
    const auto& p = projection.p;
    const auto& a = axis[0];
    const auto& b = axis[1];
    return {0,uint32_t(now),uint32_t(a.fb.us),uint32_t(b.fb.us),uint32_t(p.gyro_us),
            uint32_t(p.euler_us),uint32_t(remote_.us),3,a.fb.raw,a.fb.angle,
            a.continuous,b.continuous,p.x,p.y,p.z,p.roll,p.pitch,p.yaw,
            projection.pit_rate,projection.yaw_rate,projection.pit_area,projection.yaw_area,
            a.fb.feedback_nm,a.fb.temp,a.fb.omega,0,0,0,0,a.code,b.code,s.segment};
  }
  void Sync(uint64_t now) {
    s.owner = port.SysOwns(0);
    s.lease = port.Status();
    s.capture = capture_.state;
    s.number = capture_.key.number;
    s.planned = capture_.planned;
    s.count = capture_.count;
    s.bytes = s.count*sizeof(Frame);
    s.first = capture_.first;
    s.last = capture_.last;
    s.crc = capture_.crc;
    s.rc_seq = remote_.seq;
    s.rc_age = uint32_t(now-remote_.us);
    s.pit_code = axis[0].code;
    s.yaw_code = axis[1].code;
    s.pit_stamp = uint32_t(axis[0].fb.us);
    s.yaw_stamp = uint32_t(axis[1].fb.us);
    Publish(box_,s);
  }
  volatile Mailbox& box_;
  IO& io_;
  CaptureManager capture_;
  typename Port::Ticket ticket_{};
  Command previous_{};
  Reply previous_result_ = Accepted;
  Remote remote_{};
  uint64_t last_beat_=0, entered_=0, prepared_at_=0, tick_[2]{};
  uint32_t prepared_seq_=0, beat_=0;
  bool valid_[2]{}, imu_ok_ = false;
};
} // namespace SysId
