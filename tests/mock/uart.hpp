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
  std::function<ErrorCode(WriteOperation&)> on_write;
  ErrorCode Write(Data d, WriteOperation& op)
  {
    assert(d.n == 24);
    memcpy(frame.data(), d.p, 24);
    ++writes;
    if (on_write) return on_write(op);
    return ErrorCode::OK;
  }
  struct Buffer
  {
    uint8_t* p;
    size_t n;
  };
  struct Idle
  {
  };
  ErrorCode Read(Buffer buf, ReadOperation& op)
  {
    if (!buf.n)
    {
      if (!port.Size()) throw Idle{};
      op.callback->run(false, ErrorCode::OK);
      return ErrorCode::OK;
    }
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
