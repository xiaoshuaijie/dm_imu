#pragma once
#include <algorithm>
#include <array>
#include <bit>
#include <cassert>
#include <cstdint>
#include <cstring>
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
  static uint64_t GetMicroseconds() { return us; }
  static uint32_t GetMilliseconds() { return us / 1000; }
  static void DelayMicroseconds(uint32_t d) { us += d; }
};
struct Mutex
{
  struct LockGuard
  {
    LockGuard(Mutex&) {}
  };
};
struct Topic
{
  template <class T>
  static Topic CreateTopic(const char*)
  {
    return {};
  }
  template <class T>
  void Publish(const T&, uint64_t)
  {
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
  void Post() {}
  void PostFromCallback(bool) {}
  ErrorCode Wait(uint32_t = 0) { return ErrorCode::OK; }
};

struct ReadOperation
{
  struct Callback
  {
    template <class... A>
    static Callback Create(A...)
    {
      return {};
    }
  };
  template <class... A>
  ReadOperation(A...)
  {
  }
};
using WriteOperation = ReadOperation;
}  // namespace LibXR
