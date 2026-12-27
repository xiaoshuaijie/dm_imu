#pragma once
#include "libxr.hpp"

namespace LibXR
{
struct GPIO
{
  bool high = false;
  uint64_t changed_us = 0;
  void Write(bool value)
  {
    high = value;
    changed_us = Timebase::us;
  }
};
}  // namespace LibXR
