#pragma once
#include <cstdint>

namespace SysId {
// Calls are serialized by the host. No waits for a response from a peer task.
class AxisLeasePort {
 public:
  struct Ticket {
    uint32_t boot, session, axis, serial;
    bool operator==(const Ticket& b) const {
      return boot == b.boot && session == b.session && axis == b.axis && serial == b.serial;
    }
  };
  enum State : uint32_t { Idle, Requested, Granted, Returning, Returned, Revoked, Refused };
  bool Request(Ticket t) {
    if (state_ == Requested || state_ == Granted) return t == ticket_;
    if (state_ != Idle || !t.boot || !t.session || !t.serial || t.axis > 1) return false;
    if (ticket_.boot && (t.boot != ticket_.boot || t.session <= ticket_.session ||
                         t.serial <= ticket_.serial)) return false;
    ticket_ = t;
    state_ = Requested;
    return true;
  }
  bool Grant(Ticket t, bool allowed) {
    if (!(t == ticket_) || state_ != Requested) return false;
    state_ = allowed ? Granted : Refused;
    sys_ = allowed;
    return allowed;
  }
  bool Return(Ticket t) {
    if (!(t == ticket_) || state_ != Granted) return false;
    // Owner stays SysID until the original owner consumes this boundary.
    state_ = Returning;
    return true;
  }
  bool Take(Ticket t) {
    if (!(t == ticket_) || state_ != Returning || !sys_) return false;
    sys_ = false;
    return true;
  }
  bool Confirm(Ticket t) {
    if (!(t == ticket_) || state_ != Returning || sys_) return false;
    state_ = Returned;
    return true;
  }
  void Revoke() { state_ = Revoked; }
  void Stopped() { sys_ = false; }
  bool ResetStopped() {
    if (sys_ || (state_ != Returned && state_ != Revoked)) return false;
    state_ = Idle;
    return true;
  }
  bool SysOwns(uint32_t axis) const { return sys_ && axis == ticket_.axis; }
  State Status() const { return state_; }
 private:
  Ticket ticket_{};
  State state_ = Idle;
  bool sys_ = false;
};
}  // namespace SysId
