#pragma once
#include <cstdint>
#include <type_traits>
#include <utility>

namespace SysId {
template<class T, class = void> struct HasRx : std::false_type {};
template<class T> struct HasRx<T, std::void_t<decltype(std::declval<T>().rx_us)>>
    : std::true_type {};

struct FeedbackStamp {
  uint64_t us;
  bool decoded;
  bool Fresh(uint64_t now, uint32_t limit) const {
    if (!us) return false;
    if (decoded) return now >= us && now - us <= limit;
    return static_cast<uint32_t>(now - us) <= limit;
  }
};

template<class T> FeedbackStamp FeedbackTime(const T &feedback, uint32_t callback) {
  if constexpr (HasRx<T>::value) return {feedback.rx_us, true};
  return {callback, false};  // Older standalone QDU only. Callback clock is 32-bit.
}
} // namespace SysId
