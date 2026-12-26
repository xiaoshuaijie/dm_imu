#pragma once
#include <deque>

#include "libxr.hpp"
namespace LibXR
{
struct UART
{
  enum class Parity
  {
    NO_PARITY
  };
  struct Config
  {
    uint32_t baud;
    Parity parity;
    int a, b;
  };
  ErrorCode SetConfig(Config) { return ErrorCode::OK; }
  struct Port
  {
    std::deque<uint8_t> queued;
    bool Readable() { return true; }
    bool Writable() { return true; }
    size_t Size() { return queued.size(); }
    size_t Capacity() { return 512; }
    ErrorCode ClearQueuedData()
    {
      queued.clear();
      return ErrorCode::OK;
    }
  } port;
  Port *read_port_ = &port, *write_port_ = &port;
  std::array<uint8_t, 24> frame{};
  int writes = 0;
  struct Data
  {
    const uint8_t* p;
    size_t n;
  };
  ErrorCode Write(Data d, WriteOperation&)
  {
    assert(d.n == 24);
    memcpy(frame.data(), d.p, 24);
    ++writes;
    return ErrorCode::OK;
  }
  struct Buffer
  {
    uint8_t* p;
    size_t n;
  };
  ErrorCode Read(Buffer buf, ReadOperation&)
  {
    assert(buf.n && buf.n <= port.Size());
    for (size_t i = 0; i < buf.n; ++i)
    {
      buf.p[i] = port.queued.front();
      port.queued.pop_front();
    }
    return ErrorCode::OK;
  }
};
}  // namespace LibXR
