#pragma once
#include "ZeroProtocol.hpp"
#include <algorithm>
#include <cmath>

namespace SysId {
struct Remote {
  uint64_t us;
  uint32_t seq, left, right, channels[5];
  bool intervention;
  bool Centered() const {
    if (intervention || right != 1) return false;
    for (auto v : channels) if (v < 991 || v > 1057) return false;
    return true;
  }
};
struct MotorSample {
  uint64_t us;
  float raw, angle, omega, feedback_nm, temp;
  bool ok;
};
struct Pose {
  uint64_t gyro_us, euler_us;
  float x, y, z, roll, pitch, yaw;
};
inline bool Fresh(uint64_t now, uint64_t stamp, uint32_t age = 50000) {
  return stamp && stamp <= now && now - stamp <= age;
}
struct Projection {
  Pose p{};
  float pit_rate = 0, yaw_rate = 0, pit_area = 0, yaw_area = 0;
  bool Update(Pose q) {
    if (!std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z) ||
        !std::isfinite(q.roll) || !std::isfinite(q.pitch) || !std::isfinite(q.yaw) ||
        !q.euler_us || !q.gyro_us || q.gyro_us < p.gyro_us || q.euler_us < p.euler_us ||
        std::max(q.gyro_us,q.euler_us)-std::min(q.gyro_us,q.euler_us) > 10000) return false;
    if (q.gyro_us == p.gyro_us) return true;
    const float c = std::cos(q.roll), s = std::sin(q.roll);
    const float a = q.y*c - q.z*s;
    const float b = (q.y*s + q.z*c) / std::max(.2f, std::cos(q.pitch));
    if (p.gyro_us && q.gyro_us - p.gyro_us <= 20000) {
      const float dt = (q.gyro_us-p.gyro_us)*.5e-6f;
      pit_area += (a+pit_rate)*dt;
      yaw_area += (b+yaw_rate)*dt;
    }
    p = q;
    pit_rate = a;
    yaw_rate = b;
    return std::isfinite(a) && std::isfinite(b);
  }
};
struct AxisGuard {
  MotorSample fb{};
  float continuous = 0, target = 0, last_rate = 0;
  uint64_t moving_since = 0;
  int32_t code = 0;
  bool Update(MotorSample m, uint64_t now) {
    if (!m.ok || !Fresh(now,m.us) || m.us < fb.us || !std::isfinite(m.raw) ||
        !std::isfinite(m.angle) || !std::isfinite(m.omega) || !std::isfinite(m.temp) ||
        !std::isfinite(m.feedback_nm) || m.temp > 75) return false;
    if (fb.us && m.us - fb.us > 50000) { fb = {}; return false; }
    if (m.us != fb.us)
      continuous = fb.us ? continuous + std::remainder(m.angle - fb.angle, 6.283185307f)
                         : m.angle;
    fb = m;
    return true;
  }
  Fault Check(uint64_t now, float rate) {
    if (!Fresh(now,fb.us)) return Feedback;
    if (std::abs(continuous-target) > .05f) return Drift;
    if (std::abs(fb.omega) >= .5f && rate == last_rate) {
      if (!moving_since) moving_since = now;
      if (now-moving_since >= 50000) return FrozenGyro;
    } else moving_since = 0;
    last_rate = rate;
    return Ok;
  }
};
} // namespace SysId
