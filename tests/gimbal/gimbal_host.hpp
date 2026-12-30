// Host-only transport and scheduler doubles. Use the production Motor, timestamps,
// EulerAngle, CycleValue and PID types. No thread starts during construction.
#pragma once

#include <algorithm>
#include <functional>
#include <map>

#include "Motor.hpp"
#include "libxr_time.hpp"

#define XR_LOG_ERROR(...) ((void)0)
#define XR_LOG_WARN(...) ((void)0)

namespace LibXR
{
struct Timebase
{
  static inline uint64_t now = 0;
  static MicrosecondTimestamp GetMicroseconds() { return now; }
  static MillisecondTimestamp GetMilliseconds() { return now / 1000; }
};

struct Thread
{
  enum class Priority
  {
    MEDIUM,
    HIGH
  };
  template <typename... Args>
  void Create(Args...)
  {
  }
  static void SleepUntil(MillisecondTimestamp&, int) {}
};

struct Topic
{
  template <typename T>
  static Topic CreateTopic(const char*)
  {
    return {};
  }
  void Publish(float) {}

  template <typename T>
  struct ASyncSubscriber
  {
    explicit ASyncSubscriber(const char*) {}
    void StartWaiting() {}
    bool Available() const { return false; }
    T GetData() const { return {}; }
    uint64_t GetTimestamp() const { return 0; }
  };
};

struct Event
{
  std::map<uint32_t, Callback<uint32_t>> handlers;
  void Register(uint32_t id, Callback<uint32_t> f) { handlers[id] = f; }
  void Active(uint32_t id) { handlers.at(id).Run(false, id); }
};
}  // namespace LibXR

struct CMD
{
  enum class Mode
  {
    CMD_OP_CTRL,
    AI
  };
  enum
  {
    CMD_EVENT_START_CTRL,
    CMD_EVENT_LOST_CTRL
  };
  struct GimbalCMD
  {
    float yaw, pit, rol, yaw_dot, yaw_ddot, pit_dot, pit_ddot, rol_dot, rol_ddot;
  };
  LibXR::Event event;
  Mode mode = Mode::CMD_OP_CTRL;
  bool ai = false;
  LibXR::Event& GetEvent() { return event; }
  Mode GetCtrlMode() const { return mode; }
  bool GetAIGimbalStatus() const { return ai; }
  bool Online() const { return true; }
};
struct Referee
{
};

struct TestMotor : Motor
{
  Feedback fb{};
  int commands = 0;
  float requested_torque = 0;
  float torque = 0;
  std::function<void()> on_control;
  TestMotor() { fb.state = 1; }
  void Enable() override { fb.state = 1; }
  void Disable() override { torque = 0; }
  void Relax() override { torque = 0; }
  void ClearError() override {}
  void SaveZeroPoint() override {}
  LibXR::ErrorCode Update() override { return LibXR::ErrorCode::OK; }
  const Feedback& GetFeedback() override { return fb; }
  void Control(const MotorCmd& cmd) override
  {
    // Record the controller request separately from the simulated Helm GM6020 output.
    requested_torque = cmd.torque;
    torque = fb.temp > 75.0f ? 0.0f : std::clamp(cmd.torque, -2.223f, 2.223f);
    ++commands;
    if (on_control) on_control();
  }
};
