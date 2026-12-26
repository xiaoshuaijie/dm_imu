#pragma once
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
    bool Readable() { return true; }
    bool Writable() { return true; }
    size_t Size() { return 0; }
    size_t Capacity() { return 128; }
    ErrorCode ClearQueuedData() { return ErrorCode::OK; }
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
  ErrorCode Read(Data, ReadOperation&) { return ErrorCode::FAILED; }
};
}  // namespace LibXR
