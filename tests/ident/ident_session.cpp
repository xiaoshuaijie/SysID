// The simulator uses the firmware mailbox, session, lease and capture code.
#include "interfaces/AxisLeasePort.hpp"
#include "GimbalSession.hpp"
#include "FeedbackTime.hpp"
#include <cassert>
#include <cstdio>
#include <string>
#include <iostream>

using namespace SysId;
using Port = AxisLeasePort;
constexpr uint32_t Data = 0x10000, SimBoard = 0x53494D30;
alignas(32) static Frame frames[CaptureManager::Capacity];
static unsigned cleans;
void clean(void* p, uint32_t n) { assert(!(uintptr_t(p)&31) && n==128); ++cleans; }

struct Sim {
  uint64_t us=1000;
  Mailbox box{{Magic,Version,sizeof(Mailbox),123,456,{1,2,3},1,Data,
               CaptureManager::Bytes,sizeof(Frame),2000,128,SimBoard,0},{},0,0,0,0,{}};
  GimbalSession<Port,Sim> engine{box,frames,clean,*this};
  unsigned seq=0, rc=0, stops=0, writes=0, reads[2]{}, session=77;
  bool sys=false, stale=false, fail=false, intervention=false;
  float pitch=1.9f;
  uint64_t Now() const { return us; }
  bool InRange(unsigned i,float p) const { return i || (p>1.65f && p<2.25f); }
  bool AllowRetry() const { return true; }
  MotorSample Read(unsigned i) {
    assert(engine.port.SysOwns(i)==sys);
    ++reads[i];
    return {stale && i==0 ? 0 : us, -4.38f,i ? .1f : pitch,0,0,27,true};
  }
  bool Zero(unsigned i,bool stop,int32_t& code) {
    assert(engine.port.SysOwns(i)==sys);
    if (stop) ++stops;
    ++writes;
    code=0;
    return !fail;
  }
  void remote(unsigned left,bool moved=false) {
    engine.RemoteFrame({us,++rc,left,1,{1024,1024,1024,1024,1024},moved});
  }
  void tick(bool who) { sys=who; engine.Tick(sys); }
  void step(bool radio=true) {
    us+=1000;
    if (radio) remote(engine.s.phase>=WaitManualStop || engine.s.phase==Idle ? 1 : 3,intervention);
    engine.Imu({us,us,.2f,.1f,-.3f,.15f,.2f,0});
    tick(false);
    if (!(us%2000)) tick(true);
  }
  void cmd(Op op,unsigned seg=0,unsigned attempt=0,unsigned number=0,unsigned n=0) {
    box.cmd={Version,sizeof(Command),box.id.boot,session,0,seg,attempt,op,number,n,0,++seq};
    box.cmd.crc=box.cmd.Check();
    tick(true);
  }
  void prepare() {
    step();
    box.heartbeat_session=session;
    box.beat=1;
    cmd(Prepare);
    assert(engine.s.phase==WaitConfirm && !engine.s.sys_pit && !writes);
  }
  void acquire() {
    prepare(); step(); step();
    assert(engine.s.phase==HoldReady && engine.s.grants==1);
  }
  void finish_recording() {
    acquire();
    for (unsigned i=1;i<=3;++i) {
      cmd(Start,i,1,0,2); step(); step();
      if (i!=3) cmd(Release,i,1,i);
    }
    assert(engine.s.phase==Returning && engine.s.capture==3 && engine.s.owner);
  }
};

void test() {
  Port p;
  Port::Ticket t{1,2,0,3};
  assert(p.Request(t) && p.Request(t) && !p.Grant({1,2,0,2},true));
  assert(p.Grant(t,true) && p.SysOwns(0) && !p.SysOwns(1));
  assert(!p.Return({1,3,0,3}) && !p.Return({1,2,1,3}));
  assert(p.Return(t) && !p.Confirm(t) && p.Take(t) && !p.Take(t) && p.Confirm(t));
  assert(!p.SysOwns(0) && !p.Grant(t,true) && p.ResetStopped() && !p.Grant(t,true));
  assert(!p.Request(t) && !p.Request({1,3,0,2}) && p.Request({1,3,0,4}));
  CaptureManager cap(frames,clean);
  CaptureId key{1,1,1,1,1};
  assert(!cap.Begin(key,2049) && cap.Begin(key,2048));
  Frame f{};
  for (unsigned i=0;i<2048;++i) { f.time=i*2000; assert(cap.Append(f)); }
  assert(!cap.Append(f) && cap.Freeze() && !cap.Freeze(true) && cleans==2048);
  const auto crc=cap.crc;
  assert(!cap.Release({1,1,1,1,2}) && !cap.Begin(key,10) && !cap.Append(f));
  assert(crc==Crc32(frames,sizeof frames) && cap.Release(key));
  assert(cap.Begin({1,1,1,2,2},2) && cap.Append(f) && cap.Freeze(true));
  assert(cap.crc!=crc && cap.crc==Crc32(frames,sizeof(Frame)));
  struct New { uint64_t rx_us; };
  assert(!FeedbackTime(New{0},99).Fresh(100,5));
  assert(!FeedbackTime(New{101},99).Fresh(100,5));
  assert(!FeedbackTime(New{90},99).Fresh(100,5));
  assert(FeedbackTime(0,99).Fresh(100,5));

  Sim a;
  a.prepare(); a.us+=1000; a.remote(3); a.remote(3,true); a.remote(3);
  a.step(); a.step();
  assert(a.engine.s.fault==Intervention && !a.engine.s.sys_pit && a.engine.s.stopped==3);
  Sim b; b.acquire(); b.cmd(Start,1,1,0,3);
  for (int i=0;i<10;++i) b.step();
  assert(b.engine.s.phase==HoldRead && b.engine.s.capture==3);
  auto hash=Crc32(frames,384);
  b.cmd(Release,1,1,100);
  assert(b.engine.s.result==Denied && b.engine.s.capture==3);
  b.box.stop=77;
  for (int i=0;i<10;++i) b.step();
  assert(b.engine.s.fault==Cancelled && b.engine.s.stopped==3 &&
         b.stops==2 && !b.engine.s.owner && hash==Crc32(frames,384));
  b.cmd(ClearSession);
  assert(b.engine.s.result==Denied && b.engine.s.capture==3 && hash==Crc32(frames,384));
  b.session=78;
  b.cmd(Release,1,1,1);
  assert(b.engine.s.result==Stale && b.engine.s.capture==3);
  b.session=77;
  b.cmd(Release,1,1,1);
  assert(b.engine.s.result==Accepted && b.engine.s.capture==0);
  b.remote(3); b.cmd(ClearSession);
  assert(b.engine.s.result==Denied && b.engine.s.phase==FaultLatched);
  b.remote(1); b.cmd(ClearSession);
  const auto idle_writes=b.writes;
  assert(b.engine.s.phase==Idle && !b.engine.s.owner && !b.engine.s.fault && !b.engine.s.number);
  b.step();
  b.box.stop=0;
  b.cmd(Prepare);
  assert(b.engine.s.result==Denied);  // Old session, even with a fresh command sequence.
  b.session=78;
  b.cmd(Prepare);
  assert(b.engine.s.result==Denied);  // Old heartbeat.
  b.box.heartbeat_session=78;
  b.remote(3); b.cmd(Prepare);
  assert(b.engine.s.result==Denied);
  b.remote(1); b.cmd(Prepare);
  assert(b.engine.s.phase==WaitConfirm && b.writes==idle_writes);
  b.us+=1000;
  b.engine.RemoteFrame({b.us,b.rc-1,3,1,{1024,1024,1024,1024,1024},false});
  b.tick(false);
  assert(b.engine.s.phase==WaitConfirm && b.writes==idle_writes);
  b.remote(3); b.tick(false);
  assert(b.engine.s.phase==HoldReady && b.engine.s.grants==1 && b.engine.s.serial==2);
  Sim c; c.acquire(); c.stale=true; c.step(); c.step();
  assert(c.engine.s.fault==Feedback);
  Sim d; d.acquire();
  for (int i=0;i<210;++i) d.step();
  assert(d.engine.s.fault==Heartbeat && d.engine.s.stopped==3 && d.engine.s.max_heartbeat>200000);
  Sim e; e.acquire(); e.fail=true; e.step(); e.step();
  assert(e.engine.s.fault==TxFailed && !e.engine.s.stopped);
  e.cmd(ClearSession);
  assert(e.engine.s.result==Denied && e.engine.s.phase==FaultLatched);
  e.fail=false; e.step(); e.step(); assert(e.engine.s.stopped==3);
  Sim g; g.acquire(); g.us+=30000; g.step();
  assert(g.engine.s.fault==Period);
  Sim h; h.acquire(); h.pitch+=.1f; h.step(); h.step(); assert(h.engine.s.fault==Drift);
  Sim j; j.acquire(); for(int n=0;n<110;++n) j.step(false);
  assert(j.engine.s.fault==RemoteLost);
  Sim k; k.prepare(); k.tick(true); assert(k.engine.s.accepted==1);
  k.box.cmd.op=Start; k.box.cmd.crc=k.box.cmd.Check(); k.tick(true);
  assert(k.engine.s.result==Changed && k.engine.s.accepted==1);
  ++k.box.cmd.seq; k.tick(true); assert(k.engine.s.ack==1);
  Sim m; m.prepare(); m.us+=1000; m.remote(3); m.box.stop=77; m.tick(false);
  assert(m.engine.s.grants==0 && m.engine.s.fault==Cancelled);
  Sim slow; slow.acquire(); slow.cmd(Start,1,1,0,2);
  for(unsigned i=0;i<15010;++i) {
    if (i%40==0) ++slow.box.beat;
    slow.step();
  }
  assert(slow.engine.s.fault==Timeout && slow.engine.s.stopped==3 &&
         slow.engine.s.capture==3 && slow.engine.s.max_heartbeat<=40000);
  Sim r; r.acquire();
  for(unsigned i=1;i<=2;++i) {
    r.cmd(Start,i,1,0,2); r.step(); r.step();
    r.cmd(Release,i,1,i);
    assert(r.engine.s.result==Accepted);
  }
  r.box.stop=r.session; r.cmd(Retry,2,2,0,2);
  assert(r.engine.s.fault==Cancelled && !r.engine.s.retries && !r.engine.s.capture);
  Sim returning; returning.finish_recording();
  returning.box.stop=returning.session;
  returning.tick(false); returning.tick(true);
  assert(returning.engine.s.fault==Cancelled && !returning.engine.s.returns &&
         returning.engine.s.stopped==3 && !returning.engine.s.owner);
  Sim returned; returned.finish_recording();
  returned.pitch+=.01f;
  returned.step();
  auto& end=returned.engine.s;
  const auto returned_crc=end.crc;
  assert(end.phase==WaitManualStop && !end.owner && end.returns==1 &&
         returned.engine.axis[0].target==returned.pitch);
  const auto accesses=end.sys_pit;
  returned.step();
  assert(end.phase==Closed && end.stopped==3 && end.sys_pit==accesses && end.capture==3 &&
         Crc32(frames,end.bytes)==returned_crc);
  Sim after; after.finish_recording(); after.step();
  after.remote(1); after.remote(1,true); after.tick(false);
  assert(after.engine.s.fault==Intervention && after.engine.s.stopped==3);
  Sim jitter; jitter.acquire();
  const auto held_pit=jitter.engine.s.auto_pit;
  for (unsigned i=0;i<50;++i) {
    jitter.us+=i%2 ? 1100 : 900;
    jitter.remote(3);
    jitter.engine.Imu({jitter.us,jitter.us,.2f,.1f,-.3f,.15f,.2f,0});
    if (i%4==0) jitter.tick(true);
    jitter.tick(false);
    if (i%4==2 && i!=10) jitter.tick(true);
  }
  assert(jitter.engine.s.phase==HoldReady && jitter.engine.s.auto_pit==held_pit &&
         jitter.engine.s.sys_missed==1 && jitter.engine.s.sys_period==4000);
  AxisGuard guard;
  assert(guard.Update({100,0,3.13f,1,0,30,true},100));
  assert(guard.Update({200,0,-3.13f,1,0,30,true},200) && guard.continuous>3.14f);
  guard.target=guard.continuous;
  assert(guard.Check(200,0)==Ok);
  guard.fb.us=50200; assert(guard.Check(50200,0)==FrozenGyro);
  assert(!guard.Update({50300,0,NAN,1,0,20,true},50300));
  std::cout<<"PASS: lease, full capture, timestamps, authorization, stop, CRC, faults\n";
}

// Tiny local line protocol. No network or device APIs are linked.
int main(int argc,char**) {
  if (argc==1) { test(); return 0; }
  Sim s;
  s.step();
  std::string op;
  unsigned addr,n;
  while (std::cin>>op>>addr>>n) {
    auto ptr=reinterpret_cast<unsigned char*>(&s.box);
    if (op=="tick") {
      for (unsigned j=0;j<n;++j) s.step();
    } else if (op=="read") {
      if (addr>=Data && addr-Data<=sizeof frames && n<=sizeof frames-(addr-Data))
        ptr=reinterpret_cast<unsigned char*>(frames)+(addr-Data);
      else if (addr<=sizeof s.box && n<=sizeof s.box-addr) ptr+=addr;
      else return 2;
      for (unsigned j=0;j<n;++j) std::printf("%02x",ptr[j]);
    } else if (op=="write" && addr>=64 && addr<128 && n<=128-addr) {
      std::string bytes; std::cin>>bytes;
      if (bytes.size()!=2*n) return 3;
      for (unsigned i=0;i<n;++i) ptr[addr+i]=uint8_t(std::stoul(bytes.substr(i*2,2),nullptr,16));
    } else return 4;
    std::cout<<std::endl;
  }
}
