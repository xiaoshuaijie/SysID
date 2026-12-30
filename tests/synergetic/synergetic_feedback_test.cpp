#include <cassert>
#include <cmath>
#include <cstdio>

#include "RMMotor.hpp"
#include "RMMotorAncient.hpp"
#include "VanguardDMMotor.hpp"

// 只替换时钟和物理总线，使用真实的 CAN 分发、快照和驱动解码。
// Use the real CAN dispatcher, snapshots and decoders with a simulated bus and clock.
static uint64_t now_us = 100000;

LibXR::MicrosecondTimestamp LibXR::Timebase::GetMicroseconds() { return now_us; }
LibXR::MillisecondTimestamp LibXR::Timebase::GetMilliseconds()
{
  return static_cast<uint32_t>(now_us / 1000);
}

class TestCAN : public LibXR::CAN
{
 public:
  using CAN::OnMessage;
  LibXR::ErrorCode SetConfig(const Configuration&) override
  {
    return LibXR::ErrorCode::OK;
  }
  uint32_t GetClockFreq() const override { return 0; }
  ClassicPack last_tx{};
  unsigned tx_count = 0;
  LibXR::ErrorCode AddMessage(const ClassicPack& pack) override
  {
    last_tx = pack;
    ++tx_count;
    return LibXR::ErrorCode::OK;
  }
};

static void CheckSmallFeedback(TestCAN& bus, Motor& small)
{
  using LibXR::ErrorCode;
  now_us = 100000;
  assert(small.GetFeedback().rx_us == 0);

  LibXR::CAN::ClassicPack gm{.id = 0x205,
                             .type = LibXR::CAN::Type::STANDARD,
                             .dlc = 8,
                             .data = {0x08, 0, 0, 0, 0, 0, 35, 0}};
  bus.OnMessage(gm, true);
  now_us = 101000;
  gm.data[0] = 0x10;
  gm.data[6] = 42;
  bus.OnMessage(gm, true);
  now_us = 102000;
  assert(small.Update() == ErrorCode::OK);
  assert(small.GetFeedback().rx_us == 101000 && small.GetFeedback().temp == 42);
  assert(std::abs(small.GetFeedback().position - LibXR::PI) < 1e-5);
  assert(small.Update() == ErrorCode::OK && small.GetFeedback().rx_us == 101000);

  // 短帧覆盖尚未读取的有效帧。 / A short frame supersedes an unread valid frame.
  gm.data[6] = 65;
  bus.OnMessage(gm, true);
  gm.dlc = 2;
  bus.OnMessage(gm, true);
  assert(small.Update() == ErrorCode::NO_RESPONSE);
  assert(small.GetFeedback().rx_us == 0 && small.GetFeedback().temp == 42);
  assert(small.Update() == ErrorCode::NO_RESPONSE);
  now_us = 103000;
  gm.dlc = 8;
  bus.OnMessage(gm, true);
  assert(small.Update() == ErrorCode::OK);
  assert(small.GetFeedback().rx_us == 103000 && small.GetFeedback().temp == 65);

  for (int i = 0; i < 255; ++i)
  {
    assert(small.Update() == ErrorCode::OK);
  }
  assert(small.Update() == ErrorCode::NO_RESPONSE);
  assert(small.GetFeedback().rx_us == 103000);
  now_us = 104000;
  bus.OnMessage(gm, false);
  assert(small.Update() == ErrorCode::OK && small.GetFeedback().rx_us == 104000);
}

int main()
{
  using LibXR::ErrorCode;
  TestCAN legacy_bus;
  RMMotorAncient legacy(legacy_bus, {.model = RMMotorAncient::Model::MOTOR_GM6020,
                                     .reverse = false,
                                     .feedback_id = 0x205});
  CheckSmallFeedback(legacy_bus, legacy);

  TestCAN bus;
  RMMotor small(bus, {.model = RMMotor::Model::MOTOR_GM6020,
                      .reverse = false,
                      .feedback_id = 0x205});
  CheckSmallFeedback(bus, small);
  // GM6020 ID 1 uses the first two bytes of the 0x1FE current frame.
  small.Control({.mode = Motor::MODE_CURRENT, .velocity = 0.5f});
  assert(bus.tx_count == 1 && bus.last_tx.id == 0x1FE && bus.last_tx.dlc == 8);
  assert(bus.last_tx.type == LibXR::CAN::Type::STANDARD);
  assert(bus.last_tx.data[0] == 0x20 && bus.last_tx.data[1] == 0);
  for (int i = 2; i < 8; ++i) assert(bus.last_tx.data[i] == 0);
  // SynergeticGimbal requests torque. 0.741 N·m corresponds to 1 A (16384 / 3).
  small.Control({.mode = Motor::MODE_TORQUE, .torque = 0.741f});
  assert(bus.tx_count == 2 && bus.last_tx.id == 0x1FE);
  assert(bus.last_tx.data[0] == 0x15 && bus.last_tx.data[1] == 0x55);
  small.Relax();
  assert(bus.tx_count == 3 && bus.last_tx.id == 0x1FE);
  for (auto byte : bus.last_tx.data) assert(byte == 0);

  VanguardDMMotor dm(bus, {.can_id = 0x10, .feedback_id = 0x20, .timeout_ms = 50});
  assert(dm.GetFeedback().rx_us == 0);
  now_us = 103000;
  LibXR::CAN::ClassicPack reply{
      .id = 0x20, .type = LibXR::CAN::Type::STANDARD, .dlc = 8, .data = {0x10}};
  bus.OnMessage(reply, true);
  now_us = 104000;
  assert(dm.Update() == ErrorCode::OK);
  assert(dm.GetFeedback().state == 1 && dm.GetFeedback().rx_us == 103000);
  dm.Relax();
  now_us = 105000;
  assert(dm.Update() == ErrorCode::OK && dm.GetFeedback().rx_us == 103000);
  reply.data[0] = 0;
  bus.OnMessage(reply, true);
  assert(dm.Update() == ErrorCode::OK);
  assert(dm.GetFeedback().state == 0 && dm.GetFeedback().rx_us == 105000);
  std::puts("SynergeticGimbal: CAN timestamps, DLC, cache, timeout and GM6020 0x1FE passed");
}
