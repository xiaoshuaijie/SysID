// PC-only LibXR doubles for the real DR16 and CMD headers. No worker or IO starts.
#pragma once

#if defined(__arm__) || defined(__thumb__) || defined(__ARM_ARCH)
#error "The DR16 simulator must not be linked into target firmware"
#endif

#include <cstddef>
#include <cstdint>
#include <cstring>

#define UNUSED(x) static_cast<void>(x)

namespace LibXR
{
enum class ErrorCode { OK, CHECK_ERR, PTR_NULL, TIMEOUT };
struct MillisecondTimestamp
{
  uint64_t ms{};
  MillisecondTimestamp operator-(MillisecondTimestamp other) const { return {ms - other.ms}; }
  uint64_t ToMillisecond() const { return ms; }
};
struct Timebase
{
  static inline uint64_t now{};
  static MillisecondTimestamp GetMilliseconds() { return {now}; }
};
struct Thread
{
  enum class Priority { HIGH };
  template <class... T> void Create(T...) {}
};
struct Semaphore { explicit Semaphore(int) {} };
struct ReadOperation { ReadOperation(Semaphore&, int) {} };
struct RawData { uint8_t* bytes; size_t size; };
struct Memory
{
  static void FastSet(void* p, int v, size_t n) { std::memset(p, v, n); }
};
struct UART
{
  enum class Parity { EVEN };
  struct Config { int baud; Parity parity; int bits, stop; };
  void SetConfig(Config) {}
  ErrorCode Read(RawData, ReadOperation&) { return ErrorCode::TIMEOUT; }
};
struct Mutex { struct LockGuard { explicit LockGuard(Mutex&) {} }; };
template <class T> struct Callback
{
  template <class F, class U> static Callback Create(F, U*) { return {}; }
};
struct Event
{
  void Register(uint32_t, Callback<uint32_t>) {}
  void Active(uint32_t) {}
};
struct Topic
{
  template <class T> static Topic CreateTopic(const char*, std::nullptr_t, bool) { return {}; }
  template <class T> void Publish(const T&) {}
};
}  // namespace LibXR
