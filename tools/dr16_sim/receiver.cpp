// One process per replay. Only the transport, clock and scheduler are simulated.
#include <array>
#include <iostream>
#include <string>
#include "DR16.hpp"

int main()
{
  LibXR::UART uart;
  CMD cmd;
  DR16 radio(uart, cmd);
  uint64_t ms;
  bool vt13;
  std::string hex;
  while (std::cin >> ms >> vt13 >> hex)
  {
    if (ms <= LibXR::Timebase::now) return 2;
    LibXR::Timebase::now = ms;
    CMD::Data backup{};
    backup.chassis_online = backup.gimbal_online = vt13;
    cmd.FeedRC(CMD::RCInputSource::RC_INPUT_VT13, backup);

    // Drive the same frame-level calls as ThreadDr16. No UART byte resynchronization.
    bool accepted = false;
    if (hex != "-")
    {
      std::array<uint8_t, 18> frame{};
      if (hex.size() != 2 * frame.size() ||
          hex.find_first_not_of("0123456789abcdef") != std::string::npos) return 2;
      for (size_t i = 0; i < frame.size(); ++i)
        frame[i] = static_cast<uint8_t>(std::stoul(hex.substr(2*i, 2), nullptr, 16));
      CMD::Data data{};
      accepted = radio.ParseRC(frame.data(), data) == LibXR::ErrorCode::OK;
      if (accepted)
      {
        radio.last_time_ = LibXR::Timebase::GetMilliseconds();
        cmd.FeedRC(CMD::RCInputSource::RC_INPUT_DR16, data);
      }
    }
    radio.CheckoutOffline();
    const auto& rc = radio.last_data_;
    const auto& source = cmd.rc_input_data_[static_cast<size_t>(CMD::RCInputSource::RC_INPUT_DR16)];
    std::cout << accepted << ' ' << source.chassis_online << ' ' << cmd.Online()
              << ' ' << unsigned(rc.sw_l) << ' ' << unsigned(rc.sw_r)
              << ' ' << rc.ch_r_x << ' ' << rc.ch_r_y << ' ' << rc.ch_l_x
              << ' ' << rc.ch_l_y << ' ' << rc.res
              << ' ' << !!(rc.x || rc.y || rc.z || rc.key || rc.press_l || rc.press_r)
              << '\n';
  }
  return std::cin.eof() ? 0 : 2;
}
