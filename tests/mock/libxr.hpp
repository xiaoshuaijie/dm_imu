#pragma once
#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstdint>
#include <cstring>
#include <functional>
#include <optional>
#include <stdexcept>

#define LIBXR_DEFAULT_SCALAR float
#define REQUIRE(x)                             \
  do                                           \
  {                                            \
    if (!(x)) throw std::invalid_argument(#x); \
  } while (0)
#define XR_LOG_WARN(...) ::LibXR::IgnoreLog(__VA_ARGS__)
#include "transform.hpp"
namespace LibXR
{
template <typename... Args>
void IgnoreLog(const char*, Args...)
{
}
using MicrosecondTimestamp = uint64_t;
enum class ErrorCode
{
  ARG_ERR,
  BUSY,
  CHECK_ERR,
  EMPTY,
  FAILED,
  OK,
  PENDING,
  STATE_ERR,
  TIMEOUT
};
struct Timebase
{
  static inline uint64_t us;
  static inline std::function<void()> on_delay;
  static uint64_t GetMicroseconds() { return us; }
  static uint32_t GetMilliseconds() { return us / 1000; }
  static void DelayMicroseconds(uint32_t d)
  {
    if (on_delay) on_delay();
    us += d;
  }
};
struct Mutex
{
  bool locked = false;
  std::function<void()> after_unlock;
  void Lock()
  {
    assert(!locked);
    locked = true;
  }
  void Unlock()
  {
    assert(locked);
    locked = false;
    if (after_unlock) after_unlock();
  }
  struct LockGuard
  {
    Mutex& mutex;
    LockGuard(Mutex& m) : mutex(m) { mutex.Lock(); }
    ~LockGuard() { mutex.Unlock(); }
  };
};
struct Topic
{
  const char* name;
  static inline std::function<void(const char*, uint64_t)> on_publish;
  template <class T>
  static Topic CreateTopic(const char* name)
  {
    assert(name && *name);
    return {name};
  }
  template <class T>
  void Publish(const T&, uint64_t time)
  {
    if (on_publish) on_publish(name, time);
  }
};
struct Thread
{
  enum class Priority
  {
    HIGH
  };
  template <class... A>
  void Create(A...)
  {
  }
  static void Sleep(int) {}
};
struct Semaphore
{
  unsigned count = 0;
  std::function<void(uint32_t)> on_wait;
  void Post() { ++count; }
  void PostFromCallback(bool) { Post(); }
  ErrorCode Wait(uint32_t timeout = UINT32_MAX)
  {
    if (!count && on_wait) on_wait(timeout);
    if (!count)
    {
      assert(timeout != UINT32_MAX);
      Timebase::us += 1000ULL * timeout;
      return ErrorCode::TIMEOUT;
    }
    --count;
    return ErrorCode::OK;
  }
};

struct ReadOperation
{
  struct Callback
  {
    std::function<void(bool, ErrorCode)> run;
    template <class F, class T>
    static Callback Create(F f, T arg)
    {
      return {[=](bool isr, ErrorCode rc) { f(isr, arg, rc); }};
    }
  };
  Callback* callback = nullptr;
  ReadOperation() = default;
  ReadOperation(Callback& cb) : callback(&cb) {}
  ReadOperation(Semaphore&, uint32_t) {}
};
using WriteOperation = ReadOperation;
}  // namespace LibXR
