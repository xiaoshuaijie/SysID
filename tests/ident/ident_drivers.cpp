#include <cassert>
#include <cmath>
#include <cstdio>
#include "RMMotor.hpp"
#include "VanguardDMMotor.hpp"
#include "CanCommandObserver.hpp"
#include "FeedbackTime.hpp"

using Observer = SysId::CanCommandObserver;
using LibXR::ErrorCode;
static uint64_t now_us = 1000;
LibXR::MicrosecondTimestamp LibXR::Timebase::GetMicroseconds() { return now_us; }
LibXR::MillisecondTimestamp LibXR::Timebase::GetMilliseconds() { return now_us/1000; }

struct Bus : LibXR::CAN {
  using CAN::OnMessage;
  ClassicPack last{};
  ErrorCode result = ErrorCode::OK;
  unsigned count = 0;
  ErrorCode SetConfig(const Configuration&) override { return ErrorCode::OK; }
  uint32_t GetClockFreq() const override { return 0; }
  ErrorCode AddMessage(const ClassicPack& p) override { last=p; ++count; return result; }
};
int main() {
  static_assert(SysId::HasRx<Motor::Feedback>::value);
  Bus p,y,d,shared;
  auto& pit=Observer::Bus(p);
  auto& yaw=Observer::Bus(y);
  auto& mit=Observer::Bus(d);
  auto& group=Observer::Bus(shared);
  constexpr auto gm=RMMotor::Model::MOTOR_GM6020;
  assert(pit.Configure({0x1fe,2,Observer::Encoding::SIGNED16,-.741f*3/16384,0}));
  assert(yaw.Configure({0x2fe,0,Observer::Encoding::SIGNED16,.741f*3/16384,0}));
  assert(!pit.Configure({0x1fe,0}));
  assert(mit.Configure({6,6,Observer::Encoding::UNSIGNED12,-20.f/4095,10}));
  assert(group.Configure({0x1fe,0}));
  RMMotor a(pit,{.model=gm,.reverse=true,.feedback_id=0x206});
  RMMotor b(yaw,{.model=gm,.reverse=false,.feedback_id=0x209});
  for (float u:{-.741f,0.f,.741f}) {
    a.Control({.mode=Motor::MODE_TORQUE,.torque=u});
    b.Control({.mode=Motor::MODE_TORQUE,.torque=u});
    assert(p.last.id==0x1fe && y.last.id==0x2fe && p.last.data[0]==0);
    assert(pit.Code()==-yaw.Code() && std::abs(pit.Torque()-u)<.0002f);
    assert(std::abs(yaw.Torque()-u)<.0002f && yaw.Queued() && pit.Queued());
  }
  Bus::ClassicPack pack{.id=0x206,.type=Bus::Type::STANDARD,.dlc=8,
                        .data={0x10,0,0,10,0x10,0,25,0}};
  p.OnMessage(pack,true);
  assert(a.Update()==ErrorCode::OK && a.GetFeedback().torque>0 && a.GetFeedback().omega<0);
  now_us+=60000;
  assert(a.Update()==ErrorCode::OK && !SysId::FeedbackTime(a.GetFeedback(),now_us).Fresh(now_us,50000));
  pack.dlc=7; p.OnMessage(pack,true);
  assert(a.Update()==ErrorCode::NO_RESPONSE && !a.GetFeedback().rx_us);
  p.result=ErrorCode::FAILED;
  a.Relax();
  assert(pit.Code()==0 && !pit.Queued());
  p.result=ErrorCode::OK;
  pit.RequireZeroGroup();
  auto n=p.count;
  a.Control({.mode=Motor::MODE_TORQUE,.torque=.1f});
  assert(pit.Blocked()==1 && p.count==n);
  a.Relax();
  assert(p.count==n+1 && pit.Queued() && !pit.Code());
  RMMotor c(group,{.model=gm,.reverse=false,.feedback_id=0x205});
  RMMotor e(group,{.model=gm,.reverse=false,.feedback_id=0x206});
  c.Relax(); assert(group.Count()==0);
  e.Relax(); assert(group.Count()==1 && group.Queued());
  VanguardDMMotor dm(mit,{.can_id=6,.feedback_id=0x16,.reverse=true});
  dm.Enable(); dm.ClearError(); dm.Relax(); dm.SaveZeroPoint();
  assert(d.count==4 && !mit.Count() && d.last.data[7]==0xfe);
  pack.id=0x16; pack.dlc=8;
  d.OnMessage(pack,true);
  assert(dm.Update()==ErrorCode::OK && dm.GetFeedback().torque>0);
  auto stamp=dm.GetFeedback().rx_us;
  pack.dlc=4; now_us+=1000; d.OnMessage(pack,true);
  dm.Update();
  assert(dm.GetFeedback().rx_us==stamp);
  for(float u:{-2.f,0.f,2.f}) {
    dm.Control({.mode=Motor::MODE_TORQUE,.torque=u});
    assert(mit.Queued() && std::abs(mit.Torque()-u)<.006f);
  }
  d.result=ErrorCode::FAILED;
  dm.Control({.mode=Motor::MODE_TORQUE,.torque=1});
  assert(!mit.Queued() && mit.Count()==4);
  std::puts("PASS real FHU GM6020 and VanguardDMMotor on simulated LibXR CAN");
}
