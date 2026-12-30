#ifdef HELM_IDENT_ZERO_ONLY
#include "main.h"
#include "libxr.hpp"
#include "IdentBus.hpp"
#include "IdentBuild.hpp"
#include "AutoGimbalControlPort.hpp"
#include "DR16.hpp"
#include "Motor.hpp"
#include "CanCommandObserver.hpp"
#include "GimbalSession.hpp"
#include "FeedbackTime.hpp"
#include "queue/spsc_queue.hpp"
#include "transform.hpp"
#include "FreeRTOS.h"
#include "task.h"

using namespace SysId;
// Terminal-only diagnostic snapshot. Keep the scan and its scratch space
// outside the control loop's live phase and outside the FreeRTOS heap.
struct TaskWatermark {
  uint32_t id, free_bytes;
  char name[16];
};
struct TaskReport {
  uint32_t magic, boot, session, count, largest_start, min_heap, free_heap, crc;
  TaskWatermark tasks[64];
};
static_assert(configMAX_TASK_NAME_LEN == 16 && sizeof(TaskReport) == 1568);
extern "C" {
alignas(32) Mailbox g_sysid_mailbox{};
alignas(32) Frame g_sysid_frames[CaptureManager::Capacity]
    __attribute__((section(".axi_ram.sysid")));
alignas(32) TaskReport g_sysid_tasks __attribute__((section(".axi_ram.sysid_tasks")));
extern const uint32_t g_sysid_build = IDENT_BUILD_ID;
}

namespace {
using Observer = CanCommandObserver;
Observer* observed[2]{};
LibXR::CAN& Bind(LibXR::CAN& physical, unsigned axis) {
  auto& observer = Observer::Bus(physical);
  observer.RequireZeroGroup();
  if (observer.Configure({axis ? 0x2feu : 0x1feu, axis ? 0u : 2u,
      Observer::Encoding::SIGNED16, (axis ? 1.f : -1.f)*.741f*3/16384,0}))
    observed[axis] = &observer;
  return observer;
}

struct Board {
  Motor* motors[2];
  float low, high;
  uint64_t Now() const { return LibXR::Timebase::GetMicroseconds(); }
  bool AllowRetry() const { return false; }
  bool InRange(unsigned i, float pos) const { return i || (low < pos && pos < high); }
  MotorSample Read(unsigned i) {
    auto& m = *motors[i];
    const bool ok = m.Update() == LibXR::ErrorCode::OK;
    const auto& f = m.GetFeedback();
    static_assert(HasRx<Motor::Feedback>::value);
    return {f.rx_us, f.position, float(f.abs_angle), f.omega,
            i ? f.torque : -f.torque, f.temp, ok && f.state == 1};
  }
  bool Zero(unsigned i, bool stop, int32_t& code) {
    auto& bus = *observed[i];
    auto count = bus.Count();
    if (stop) motors[i]->Relax();
    else motors[i]->Control({.mode=Motor::MODE_TORQUE, .torque=0});
    code = bus.Code();
    return !bus.Blocked() && bus.Count() == count+1 && bus.Queued();
  }
};
using Session = GimbalSession<AutoGimbalControlPort,Board>;
Session* session = nullptr;
LibXR::Mutex& Lock() { static LibXR::Mutex lock; return lock; }

uint32_t Boot() {
  // Fresh boot nonce. A failed hardware entropy source disables preparation.
  __HAL_RCC_HSI48_ENABLE();
  for (unsigned i=0; !(RCC->CR & RCC_CR_HSI48RDY); ++i) if (i==1000000) return 0;
  __HAL_RCC_RNG_CONFIG(RCC_RNGCLKSOURCE_HSI48);
  __HAL_RCC_RNG_CLK_ENABLE();
  RNG->CR = RNG_CR_RNGEN;
  for (unsigned i=0; i<1000000; ++i) {
    const auto status = RNG->SR;
    if (status & (RNG_SR_CECS|RNG_SR_SECS|RNG_SR_CEIS|RNG_SR_SEIS)) break;
    if (status & RNG_SR_DRDY) return RNG->DR;
  }
  return 0;
}
void Clean(void* p, uint32_t bytes) {
  SCB_CleanDCache_by_Addr(static_cast<uint32_t*>(p),bytes);
  __DSB();
}

void RecordTasks(const Status& s) {
  auto& report = g_sysid_tasks;
  if (s.stopped != 3 || s.owner || (s.phase != Closed && s.phase != FaultLatched) ||
      report.session == s.session) return;
  alignas(32) static TaskStatus_t tasks[64] __attribute__((section(".axi_ram.sysid_scratch")));
  report.session = s.session;
  report.boot = s.boot;
  report.magic = 0x314d5748;  // HWM1
  vTaskSuspendAll();
  report.count = uxTaskGetSystemState(tasks, 64, nullptr);
  for (uint32_t i=0; i<report.count; ++i) {
    auto& row = report.tasks[i];
    row.id = tasks[i].xTaskNumber;
    row.free_bytes = tasks[i].usStackHighWaterMark * sizeof(StackType_t);
    std::memcpy(row.name, tasks[i].pcTaskName, sizeof(row.name));
  }
  report.min_heap = xPortGetMinimumEverFreeHeapSize();
  report.free_heap = xPortGetFreeHeapSize();
  xTaskResumeAll();
  const auto bytes = report.count*sizeof(TaskWatermark);
  report.crc = Crc32(report.tasks, bytes, Crc32(&report, offsetof(TaskReport,crc)));
  Clean(report.tasks,sizeof(report.tasks));
  Clean(&report,32);
}

void Cycle(Board& board, bool sys, uint64_t start) {
  session->Tick(sys);
  auto& s = session->s;
  auto& peak = sys ? s.sys_cost : s.auto_cost;
  auto& stack = sys ? s.sys_stack : s.auto_stack;
  stack = uxTaskGetStackHighWaterMark(nullptr)*sizeof(StackType_t);
  s.heap_min = xPortGetMinimumEverFreeHeapSize();
  peak = std::max(peak, uint32_t(board.Now()-start));
  RecordTasks(s);
}

void SysLoop(Board* b) {
  auto wake = LibXR::Timebase::GetMilliseconds();
  while (true) {
    {
      auto start = b->Now();
      LibXR::Mutex::LockGuard lock(Lock());
      Cycle(*b,true,start);
    }
    LibXR::Thread::SleepUntil(wake,2);
  }
}
} // namespace

LibXR::CAN& IdentPitchBus(LibXR::CAN& can) { return Bind(can,0); }
LibXR::CAN& IdentYawBus(LibXR::CAN& can) { return Bind(can,1); }

void IdentRemote(const DR16::Data& d) {
  static uint32_t seq = 0;
  const uint64_t us = LibXR::Timebase::GetMicroseconds();
  LibXR::Mutex::LockGuard lock(Lock());
  if (session) session->RemoteFrame({us,++seq,d.sw_l,d.sw_r,
      {d.ch_r_x,d.ch_r_y,d.ch_l_x,d.ch_l_y,d.res},
      bool(d.x || d.y || d.z || d.press_l || d.press_r || d.key)});
}

void IdentAutoLoop(Motor& pit, Motor& yaw, const char* gyro, const char* euler,
                   float low, float high) {
  static Board board{{&pit,&yaw},low,high};
  HeapStats_t heap{};
  vPortGetHeapStats(&heap);
  std::memset(&g_sysid_tasks,0,sizeof(g_sysid_tasks)); // NOLOAD, invalidate previous boot
  g_sysid_tasks.largest_start = heap.xSizeOfLargestFreeBlockInBytes;
  Clean(&g_sysid_tasks,sizeof(g_sysid_tasks));
  using Gyro = LibXR::Topic::Message<Eigen::Matrix<float,3,1>>;
  static LibXR::SPSCQueue<Gyro> queue(32);
  static LibXR::Topic::QueuedSubscriber gyro_sub(gyro,queue);
  static LibXR::Topic::ASyncSubscriber<LibXR::EulerAngle<float>> attitude(euler);
  attitude.StartWaiting();
  auto& id = g_sysid_mailbox.id;
  const auto* uid = reinterpret_cast<const volatile uint32_t*>(UID_BASE);
  id = {Magic,Version,sizeof(Mailbox),IDENT_BUILD_ID,Boot(),{uid[0],uid[1],uid[2]},
        3,uint32_t(uintptr_t(g_sysid_frames)),CaptureManager::Bytes,sizeof(Frame),
        2000,offsetof(Mailbox,status),0x723,uint32_t(uintptr_t(&g_sysid_tasks))};
  static Session instance(g_sysid_mailbox,g_sysid_frames,Clean,board);
  if (!observed[0] || !observed[1] || observed[0]==observed[1]) id.boot = 0;
  vPortGetHeapStats(&heap);
  instance.s.largest_before = heap.xSizeOfLargestFreeBlockInBytes;
  if (!id.boot || instance.s.largest_before < 4096) {
    id.boot = 0;
    for (;;) LibXR::Thread::Sleep(1000);
  }
  {
    LibXR::Mutex::LockGuard lock(Lock());
    session = &instance;
  }
  static LibXR::Thread thread;
  thread.Create(&board,SysLoop,"sysid_zero",3072,LibXR::Thread::Priority::HIGH);
  auto wake = LibXR::Timebase::GetMilliseconds();
  Pose p{};
  while (true) {
    {
      auto start = board.Now();
      LibXR::Mutex::LockGuard lock(Lock());
      if (attitude.Available()) {
        p.euler_us = attitude.GetTimestamp();
        auto a = attitude.GetData();
        p.roll = a.Roll(); p.pitch = a.Pitch(); p.yaw = a.Yaw();
        attitude.StartWaiting();
      }
      Gyro g;
      for (unsigned n=0; n<32 && queue.Pop(g)==LibXR::ErrorCode::OK; ++n) {
        p.gyro_us = g.timestamp;
        p.x = g.data(0); p.y = g.data(1); p.z = g.data(2);
        instance.Imu(p);
      }
      Cycle(board,false,start);
    }
    LibXR::Thread::SleepUntil(wake,1);
  }
}
#endif
